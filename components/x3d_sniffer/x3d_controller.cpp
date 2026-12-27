// Controller mode: pairs RF receivers in a network of our own and reads / writes their registers, the way
// a Tydom Home does it. Only compiled when "controller:" is configured.
//
// Safety rules enforced here (not configurable beyond the validated YAML limits):
//  - nothing is ever transmitted while the "transmit allowed" switch is off (its restore mode decides the state
//    at boot: RESTORE_DEFAULT_OFF by default);
//  - output power capped (PA1+PA2, +13 dBm maximum, +9 dBm by default), never the high-power mode;
//  - transmit time limited per rolling hour (3 s by default, i.e. 0.083 % duty cycle);
//  - listen before talk: no transmission within 400 ms of a received frame;
//  - one operation at a time, 5 copies per message (as the Tydom does), no relaying of other devices.
// The receiver role (answers to a thermostat paired with us) is in x3d_receiver.cpp.

#include "x3d_sniffer.h"

#ifdef USE_X3D_CONTROLLER

#include "x3d_frame.h"
#include "esphome/core/log.h"
#include <cstdarg>
#include <cstring>

namespace esphome {
namespace x3d_sniffer {

static const char *const TAG = "x3d.ctrl";

static const uint8_t REG_FIFO = 0x00, REG_OPMODE = 0x01, REG_PALEVEL = 0x11, REG_IRQFLAGS1 = 0x27,
                     REG_IRQFLAGS2 = 0x28;
static const uint8_t MODE_STANDBY = 0x04, MODE_TX = 0x0C, MODE_RX = 0x10;
static const uint32_t COPY_INTERVAL_MS = 20;   // copies every ~18-20 ms, as the Tydom
static const uint32_t QUIET_BEFORE_TX_MS = 400;
static const uint32_t MAX_WAIT_FOR_AIR_MS = 10000;
static const uint32_t BACKUP_INTERVAL_MS = 3600000;
static const uint32_t RESTORE_MARGIN = 1000;   // messages possibly sent since the backup (a poll every 10 min: 144 a day)

void TransmitSwitch::write_state(bool state) {
  if (this->parent_ != nullptr)
    this->parent_->set_transmit_allowed(state);
  this->publish_state(state);
}

void X3DSniffer::set_transmit_allowed(bool allowed) {
  this->tx_allowed_ = allowed;
  ESP_LOGW(TAG, "transmit %s", allowed ? "ALLOWED" : "disabled");
  if (!allowed) {
    this->queue_.clear();
    if (this->op_ != Op::NONE && !this->op_sent_) {
      this->op_ = Op::NONE;
      this->result_("cancelled: transmit disabled");
    }
  }
}

void X3DSniffer::result_(const char *fmt, ...) {
  char text[200];
  va_list args;
  va_start(args, fmt);
  vsnprintf(text, sizeof(text), fmt, args);
  va_end(args);
  ESP_LOGI(TAG, "%s", text);
  if (this->result_sensor_ != nullptr)
    this->result_sensor_->publish_state(text);
}

void X3DSniffer::save_state_() {
  this->pref_.save(&this->state_);
  global_preferences->sync();  // the anti-replay counter must survive a reboot
}

// Backup text: pairings (hexadecimal mask) and anti-replay counter, e.g. "007f-12345". Published at boot, when the
// pairings change, then every hour (the counter moves with every message).
void X3DSniffer::publish_backup_() {
  uint32_t now = millis();
  if (this->backup_sensor_ == nullptr ||
      (this->backup_paired_ == this->state_.paired && now - this->last_backup_ms_ < BACKUP_INTERVAL_MS))
    return;
  this->backup_paired_ = this->state_.paired;
  this->last_backup_ms_ = now;
  char text[128];
  int n = snprintf(text, sizeof(text), "%04x-%u", this->state_.paired, (unsigned) this->state_.magic);
  for (auto &th : this->thermostats_)  // thermostats paired with us: ",a1b2c3:0"
    if (th.remote != nullptr && th.remote_slot >= 0 && n < (int) sizeof(text) - 12)
      n += snprintf(&text[n], sizeof(text) - n, ",%06x:%d", (unsigned) th.radio_id, th.remote_slot);
  this->backup_sensor_->publish_state(text);
}

uint32_t X3DSniffer::airtime_last_hour_() {
  uint32_t minute = millis() / 60000, total = 0;
  for (int i = 0; i < 60; i++)
    if (minute - this->airtime_minute_[i] < 60)
      total += this->airtime_ms_[i];
  return total;
}

// --- actions --------------------------------------------------------------------------------------------

static uint16_t slot_mask(int slot) { return (slot >= 0 && slot <= 15) ? (1 << slot) : 0; }

void X3DSniffer::pair() { this->enqueue_(Op::PAIR_OPEN, 0, 0, 0); }

void X3DSniffer::unpair(int slot) { this->enqueue_(Op::UNPAIR, slot_mask(slot), 0xe000, 0); }

void X3DSniffer::read_register(int slot, uint16_t reg) { this->enqueue_(Op::READ, slot_mask(slot), reg, 0); }

void X3DSniffer::write_register(int slot, uint16_t reg, uint16_t value) {
  this->enqueue_(Op::WRITE, slot_mask(slot), reg, value);
}

void X3DSniffer::set_zone_on(int slot, bool on) {
  this->enqueue_(Op::WRITE, slot_mask(slot), 0x1631, on ? 0x00ff : 0x01ff);
}

// Same as "association mode" in the Tydom app: the paired receiver waits for another controller or thermostat, as
// after 3 s on its button.
void X3DSniffer::association_mode(int slot) { this->enqueue_(Op::WRITE, slot_mask(slot), 0x1401, 0x0000); }

void X3DSniffer::poll() {
  if (!this->tx_allowed_) {
    this->result_("refused: transmit not allowed (switch off)");
    return;
  }
  uint16_t target = 0;
  for (auto &th : this->thermostats_)
    if (th.controller_slot >= 0)
      target |= 1 << th.controller_slot;
  target &= this->state_.paired;
  if (target == 0) {
    this->result_("poll: no paired zone");
    return;
  }
  this->enqueue_(Op::READ, target, 0x1611, 0);
}

void X3DSniffer::enqueue_(Op op, uint16_t target, uint16_t reg, uint16_t value) {
  if (!this->tx_allowed_) {
    this->result_("refused: transmit not allowed (switch off)");
    return;
  }
  if (this->queue_.size() >= 8) {
    this->result_("refused: too many pending operations");
    return;
  }
  this->queue_.push_back({op, target, reg, value});
}

void X3DSniffer::write_setpoint(int slot, float temperature) {
  int value2 = (int) (temperature * 2.0f + 0.5f);
  if (value2 < 10 || value2 > 60) {  // 5-30 degC
    this->result_("refused: setpoint %.1f out of range 5-30", temperature);
    return;
  }
  // Same value as the Tydom: setpoint x 2, then 0x07 (meaning unknown, always 07 when the Tydom writes).
  this->enqueue_(Op::WRITE, slot_mask(slot), 0x1631, 0x0700 | value2);
}

void X3DSniffer::forget(int slot) {
  if (slot < 0 || slot > 15)
    return;
  this->state_.paired &= ~(1 << slot);
  this->save_state_();
  this->result_("slot %d forgotten locally (paired mask %04x)", slot, this->state_.paired);
}

// Replacement board (same radio_id and network): takes over the pairings without pairing again. The counter restarts
// RESTORE_MARGIN ahead of the backup. On a board that already has pairings, it is only ever moved forward.
void X3DSniffer::restore(const char *backup) {
  unsigned paired = 0, counter = 0;
  int used = 0;
  if (sscanf(backup, "%4x-%5u%n", &paired, &counter, &used) != 2 || (backup[used] != 0 && backup[used] != ',') || paired == 0 || counter == 0 || counter > 0xffff) {
    this->result_("refused: backup not understood (expected e.g. 007f-12345)");
    return;
  }
  if (this->op_ != Op::NONE || !this->queue_.empty()) {
    this->result_("refused: another operation is running");
    return;
  }
  uint16_t next = (counter - 1 + RESTORE_MARGIN) % 0xffff + 1;  // the counter runs from 1 to 65535
  uint16_t ahead = next - this->state_.magic;
  if (this->state_.paired != 0 && (ahead == 0 || ahead >= 0x8000)) {
    this->result_("refused: the counter would go back (now %u, backup %u)", (unsigned) this->state_.magic, counter);
    return;
  }
  this->state_.paired = paired;
  this->state_.magic = next;
  this->save_state_();
  unsigned id = 0, slot = 0;
  for (const char *s = &backup[used]; sscanf(s, ",%6x:%2u", &id, &slot) == 2; s = strchr(s + 1, ',')) {
    for (auto &th : this->thermostats_) {
      if (th.remote == nullptr || th.radio_id != id || slot > 15)
        continue;
      th.remote_slot = slot;
      this->save_remote_(th);
    }
    if (strchr(s + 1, ',') == nullptr)
      break;
  }
  this->backup_paired_ = -1;  // publish the new backup now
  this->last_poll_ms_ = 0;    // and check the receivers with a poll (if transmitting is allowed)
  this->result_("restored: paired mask %04x, counter %u", paired, (unsigned) next);
}

bool X3DSniffer::start_(Op op, uint16_t target, uint16_t reg, uint16_t value) {
  uint8_t slot = target ? __builtin_ctz(target) : 0;
  if (!this->tx_allowed_) {
    this->result_("refused: transmit not allowed (switch off)");
    return false;
  }
  if (!this->radio_ok_) {
    this->result_("refused: radio not ready");
    return false;
  }
  if (this->op_ != Op::NONE) {
    this->result_("refused: another operation is running");
    return false;
  }
  if (op != Op::PAIR_OPEN && op != Op::PAIR_CONFIRM) {
    if (target == 0 || (target & this->state_.paired) != target) {
      this->result_("refused: target %04x is not paired (paired mask %04x)", target, this->state_.paired);
      return false;
    }
  }
  if (op == Op::PAIR_OPEN) {
    if (this->state_.paired == 0xffff) {
      this->result_("refused: network full");
      return false;
    }
    slot = __builtin_ctz(~(uint32_t) this->state_.paired);  // first free slot
  }
  if (op == Op::PAIR_CONFIRM)
    slot = target;  // for the confirmation, "target" carries the slot number

  uint8_t payload[48];
  uint8_t n;
  uint16_t transfer = this->state_.paired;
  switch (op) {
    case Op::PAIR_OPEN:
      n = frame::pair_payload(payload, transfer, slot, 0, frame::PAIR_OPEN);
      break;
    case Op::PAIR_CONFIRM:
      n = frame::pair_payload(payload, transfer, slot, value, frame::PAIR_CONFIRM);
      break;
    case Op::READ:
      n = frame::register_payload(payload, transfer, target, frame::ACTION_READ, reg, 0);
      break;
    case Op::WRITE:
      n = frame::register_payload(payload, transfer, target, frame::ACTION_WRITE, reg, value);
      break;
    case Op::UNPAIR:
      n = frame::register_payload(payload, transfer, target, frame::ACTION_RESET, reg, 0);
      break;
    default:
      return false;
  }

  bool pairing = op == Op::PAIR_OPEN || op == Op::PAIR_CONFIRM;
  this->state_.msg_no = this->state_.msg_no == 255 ? 1 : this->state_.msg_no + 1;
  this->state_.magic = this->state_.magic == 0xffff ? 1 : this->state_.magic + 1;
  uint8_t len = frame::build(this->frame_, this->ctrl_id_, this->ctrl_network_, this->state_.msg_no,
                             this->state_.magic, pairing ? frame::MSG_TYPE_PAIR : frame::MSG_TYPE_DATA,
                             pairing ? frame::STATUS_PAIR : frame::STATUS_DATA, payload, n);
  if (len == 0) {
    this->result_("refused: frame too long");
    return false;
  }
  // Duty cycle: 5 copies of (preamble 4 + sync 4 + length + frame + 1 pad byte) at 40 kbit/s = 0.2 ms/byte.
  uint32_t estimate = (9 + len) + 5;
  uint32_t used = this->airtime_last_hour_();
  if (used + estimate > this->max_airtime_ms_) {
    this->result_("refused: transmit time limit (%u ms used in the last hour, limit %u ms)", (unsigned) used,
                  (unsigned) this->max_airtime_ms_);
    return false;
  }
  this->save_state_();  // counter saved before it is used on air

  memcpy(this->answer_, this->frame_, len);
  this->op_ = op;
  this->op_sent_ = false;
  this->op_slot_ = slot;
  this->op_target_ = (op == Op::PAIR_OPEN || op == Op::PAIR_CONFIRM) ? (1 << slot) : target;
  this->op_reg_ = reg;
  this->op_value_ = value;
  this->op_queued_ms_ = millis();
  return true;
}

void X3DSniffer::controller_setup_() {
  this->pref_ = global_preferences->make_preference<SavedState>(fnv1_hash("x3d_controller") ^ this->ctrl_id_);
  if (!this->pref_.load(&this->state_))
    this->state_ = {0, 0, 0};
  // "Transmit allowed" follows the switch restore mode (RESTORE_DEFAULT_OFF unless configured otherwise).
  this->tx_allowed_ = false;
  if (this->tx_switch_ != nullptr)
    this->tx_switch_->restore(false);
  ESP_LOGI(TAG, "controller %06x, network %d, anti-replay counter %u, paired mask %04x", (unsigned) this->ctrl_id_,
           this->ctrl_network_, this->state_.magic, this->state_.paired);
  this->receiver_setup_();
}

void X3DSniffer::controller_loop_() {
  this->publish_backup_();
  // Automatic poll: first one 15 s after boot (the climate state is unknown until then), then every poll_interval (only when transmitting is allowed and
  // some zone with a controller slot is paired).
  if (this->poll_interval_ms_ > 0 && this->tx_allowed_ && this->queue_.empty() && this->op_ == Op::NONE) {
    uint32_t now = millis();
    bool due = this->last_poll_ms_ == 0 ? now > 15000 : now - this->last_poll_ms_ >= this->poll_interval_ms_;
    if (due) {
      this->last_poll_ms_ = now;
      uint16_t target = 0;
      for (auto &th : this->thermostats_)
        if (th.controller_slot >= 0)
          target |= 1 << th.controller_slot;
      if (target & this->state_.paired)
        this->enqueue_(Op::READ, target & this->state_.paired, 0x1611, 0);
    }
  }
  if (this->op_ == Op::NONE && !this->queue_.empty()) {
    Request r = this->queue_.front();
    this->queue_.erase(this->queue_.begin());
    if (!this->start_(r.op, r.target, r.reg, r.value))
      for (auto &th : this->thermostats_)  // show the unchanged state again
        if (th.climate != nullptr)
          th.climate->publish_state();
  }
  if (this->op_ == Op::NONE)
    return;
  uint32_t now = millis();
  if (!this->op_sent_) {
    if (!this->tx_allowed_) {
      this->op_ = Op::NONE;
      this->queue_.clear();
      this->result_("cancelled: transmit disabled");
    } else if (now - this->last_rx_ms_ > QUIET_BEFORE_TX_MS && !this->irq_pin_->digital_read()) {
      this->transmit_copies_();
      this->op_sent_ = true;
      uint32_t window = this->op_ == Op::PAIR_OPEN ? 6000 : this->op_ == Op::PAIR_CONFIRM ? 3000 : 2000;
      this->op_deadline_ = millis() + window;
    } else if (now - this->op_queued_ms_ > MAX_WAIT_FOR_AIR_MS) {
      this->op_ = Op::NONE;
      this->result_("failed: the air was never free");
    }
  } else if ((int32_t) (now - this->op_deadline_) > 0) {
    this->finish_();
  }
}

// --- radio ----------------------------------------------------------------------------------------------

bool X3DSniffer::send_packet_(const uint8_t *frame, uint8_t len) {
  this->write_reg_(REG_OPMODE, MODE_STANDBY);
  uint32_t start = millis();
  while ((this->read_reg_(REG_IRQFLAGS1) & 0x80) == 0 && millis() - start < 20) {
  }
  this->write_reg_(REG_IRQFLAGS2, 0x10);  // clear the FIFO
  // PA1 + PA2, Pout = -14 + OutputPower (RFM69HW). Never the +20 dBm mode (RegTestPa1/2 stay at default).
  int8_t dbm = this->ctrl_power_dbm_ > 13 ? 13 : this->ctrl_power_dbm_;
  this->write_reg_(REG_PALEVEL, 0x60 | ((dbm + 14) & 0x1f));
  // X3D quirk: the length byte counts itself, so the chip sends one byte more than the frame: pad it.
  this->enable();
  this->write_byte(REG_FIFO | 0x80);
  this->write_array(frame, len);
  this->write_byte(0x00);
  this->disable();
  uint32_t t0 = micros();
  this->write_reg_(REG_OPMODE, MODE_TX);
  bool sent = false;
  while (micros() - t0 < 40000) {
    if (this->read_reg_(REG_IRQFLAGS2) & 0x08) {  // PacketSent
      sent = true;
      break;
    }
  }
  uint32_t elapsed_ms = (micros() - t0 + 999) / 1000;
  this->write_reg_(REG_OPMODE, MODE_STANDBY);
  uint32_t minute = millis() / 60000;
  int b = minute % 60;
  if (this->airtime_minute_[b] != minute) {
    this->airtime_minute_[b] = minute;
    this->airtime_ms_[b] = 0;
  }
  this->airtime_ms_[b] += elapsed_ms;
  return sent;
}

bool X3DSniffer::transmit_copies_() {
  uint8_t len = this->frame_[0];
  uint32_t last = 0;
  bool ok = true;
  for (int pass = 4; pass >= 0; pass--) {
    frame::set_pass(this->frame_, pass);
    while (last != 0 && millis() - last < COPY_INTERVAL_MS) {
    }
    last = millis();
    ok &= this->send_packet_(this->frame_, len);
  }
  this->write_reg_(REG_OPMODE, MODE_RX);
  char hex[129];
  frame::set_pass(this->frame_, 4);
  for (int i = 0; i < len; i++)
    snprintf(&hex[2 * i], 3, "%02x", this->frame_[i]);
  ESP_LOGI(TAG, "sent x5 %s (%s, airtime last hour %u ms)", hex, ok ? "ok" : "TIMEOUT",
           (unsigned) this->airtime_last_hour_());
  return ok;
}

// Answers: devices send our frame back with their pass number (high nibble) and their data or'ed in.
void X3DSniffer::merge_answer_(const uint8_t *buf) {
  uint8_t len = this->frame_[0];
  if (buf[0] != len || memcmp(buf, this->frame_, frame::IDX_PAYLOAD) != 0)
    return;
  uint8_t p = frame::IDX_PAYLOAD;
  ESP_LOGD(TAG, "answer pass %02x", buf[p]);
  // Only answers from a later pass than the best one so far (as ng-x3d-ctrl): avoids mixing the tokens of
  // two receivers that would both be in pairing mode.
  if (buf[p] <= this->answer_[p])
    return;
  this->answer_[p] = buf[p];
  for (int i = p + 1; i < len - 2; i++)
    this->answer_[i] |= buf[i];
}

void X3DSniffer::finish_() {
  const uint8_t *a = &this->answer_[frame::IDX_PAYLOAD];
  uint16_t transfer_ack = frame::get_le16(&a[frame::P_TRANSFER_ACK]);
  uint16_t target_ack = frame::get_le16(&a[frame::P_TARGET_ACK]);
  uint16_t bit = 1 << this->op_slot_;
  Op op = this->op_;
  this->op_ = Op::NONE;

  switch (op) {
    case Op::PAIR_OPEN: {
      uint16_t token = frame::get_le16(&a[frame::P_PAIR_TOKEN]);
      if ((transfer_ack & bit) && token != 0) {
        ESP_LOGI(TAG, "pairing: receiver answered in slot %d, token %04x, confirming", this->op_slot_, token);
        if (!this->start_(Op::PAIR_CONFIRM, this->op_slot_, 0, token))  // target = slot number here
          this->result_("pairing failed: could not send the confirmation");
      } else {
        this->result_("pairing failed: no receiver in pairing mode answered (press its button 3 s first)");
      }
      break;
    }
    case Op::PAIR_CONFIRM: {
      uint16_t token = frame::get_le16(&a[frame::P_PAIR_TOKEN]);
      if ((transfer_ack & bit) && token == this->op_value_) {
        this->state_.paired |= bit;
        this->save_state_();
        this->result_("paired: slot %d in network %d (paired mask %04x)", this->op_slot_, this->ctrl_network_,
                      this->state_.paired);
      } else {
        this->result_("pairing failed: no confirmation from slot %d", this->op_slot_);
      }
      break;
    }
    case Op::UNPAIR:
      this->state_.paired &= ~bit;
      this->save_state_();
      this->result_("unpair slot %d: %s (paired mask %04x)", this->op_slot_,
                    (transfer_ack & bit) ? "acknowledged" : "NO answer, removed locally anyway", this->state_.paired);
      break;
    case Op::READ:
    case Op::WRITE: {
      int slots = (a[frame::P_ACTION] >> 4) + 1;
      char text[160];
      int n = 0;
      for (int slot = 0; slot < slots && slot < 16; slot++) {
        uint16_t b = 1 << slot;
        if (!(this->op_target_ & b))
          continue;
        uint16_t value = frame::get_le16(&a[frame::P_DATA + 2 * slot]);
        bool answered = (target_ack & b) || (transfer_ack & b);
        if (op == Op::READ)
          n += snprintf(&text[n], sizeof(text) - n, " slot %d: %s %02x %02x;", slot, answered ? "" : "NO answer",
                        value & 0xff, value >> 8);
        else
          n += snprintf(&text[n], sizeof(text) - n, " slot %d %s;", slot, answered ? "acknowledged" : "NO answer");
        if (n >= (int) sizeof(text))
          n = sizeof(text) - 1;
        if (!answered)
          continue;
        for (auto &th : this->thermostats_) {
          if (th.controller_slot != slot)
            continue;
          if (op == Op::READ && this->op_reg_ == 0x1611)
            this->apply_read_1611_(th, value & 0xff, value >> 8, "our read");
          else if (op == Op::WRITE && this->op_reg_ == 0x1631)
            this->apply_write_1631_(th, this->op_value_ & 0xff, this->op_value_ >> 8, "our write");
        }
      }
      if (op == Op::READ)
        this->result_("read %04x:%s", this->op_reg_, text);
      else
        this->result_("write %04x = %02x %02x:%s", this->op_reg_, this->op_value_ & 0xff, this->op_value_ >> 8, text);
      break;
    }
    default:
      break;
  }
}

}  // namespace x3d_sniffer
}  // namespace esphome

#endif  // USE_X3D_CONTROLLER
