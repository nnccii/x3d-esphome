// Receiver role: answers a thermostat (Tybox) the way its RF 4890 does, so that its buttons control something else
// in Home Assistant. Only for the thermostats with a "remote_climate", and only once paired with us.
//
// The answers leave in the time slots of the protocol (no listen before talk, as the real receivers), 3 frames of
// ~8 ms per message, counted in the same transmit time limit. Nothing is sent while "transmit allowed" is off.

#include "x3d_sniffer.h"

#ifdef USE_X3D_CONTROLLER

#include "x3d_frame.h"
#include "esphome/core/log.h"
#include <cinttypes>

namespace esphome {
namespace x3d_sniffer {

static const char *const TAG = "x3d.recv";

static const uint32_t SLOT_US = 18100;          // interval between copies, then between answers
static const uint32_t PAIR_ANSWER_US = 386000;  // delay of the token after the last copy (slot 0)
static const uint32_t PAIR_ANSWER_SLOT_US = 63000;
static const uint32_t TX_SETUP_US = 700;        // standby, FIFO, transmitter start
static const uint32_t PAIRING_WINDOW_MS = 120000;
static const uint8_t MODE_RX = 0x10, REG_OPMODE = 0x01;

static uint32_t raw_id(const uint8_t *buf) { return (uint32_t) buf[5] << 16 | (uint32_t) buf[6] << 8 | buf[7]; }

// --- state ----------------------------------------------------------------------------------------------

void X3DSniffer::add_remote(uint32_t radio_id, X3DRemoteClimate *climate) {
  for (size_t i = 0; i < this->thermostats_.size(); i++) {
    if (this->thermostats_[i].radio_id != radio_id)
      continue;
    this->thermostats_[i].remote = climate;
    climate->set_parent(this, i);
  }
}

void X3DSniffer::receiver_setup_() {
  for (auto &th : this->thermostats_) {
    if (th.remote == nullptr)
      continue;
    th.remote_pref = global_preferences->make_preference<RemoteState>(fnv1_hash("x3d_remote") ^ th.radio_id);
    RemoteState saved{};
    if (th.remote_pref.load(&saved) && saved.slot >= -1 && saved.slot < 16 && saved.setpoint2 >= 10 &&
        saved.setpoint2 <= 60) {
      th.remote_slot = saved.slot;
      th.remote_on = saved.on != 0;
      th.remote_setpoint2 = saved.setpoint2;
    }
    ESP_LOGI(TAG, "thermostat %06x: %s, slot %d", (unsigned) th.radio_id,
             th.remote_slot >= 0 ? "paired with us" : "not paired with us", th.remote_slot);
    this->publish_remote_(th);
  }
}

void X3DSniffer::save_remote_(Thermostat &th) {
  RemoteState state{(int8_t) th.remote_slot, th.remote_on, th.remote_setpoint2};
  th.remote_pref.save(&state);
  global_preferences->sync();
}

void X3DSniffer::publish_remote_(Thermostat &th) {
  th.remote->mode = th.remote_on ? climate::CLIMATE_MODE_HEAT : climate::CLIMATE_MODE_OFF;
  th.remote->target_temperature = th.remote_setpoint2 / 2.0f;
  th.remote->publish_state();
}

climate::ClimateTraits X3DRemoteClimate::traits() {
  climate::ClimateTraits traits;
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);
  traits.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT});
  traits.set_visual_min_temperature(5.0f);
  traits.set_visual_max_temperature(30.0f);
  traits.set_visual_target_temperature_step(0.5f);
  traits.set_visual_current_temperature_step(0.01f);
  return traits;
}

void X3DRemoteClimate::control(const climate::ClimateCall &call) {
  if (this->parent_ != nullptr)
    this->parent_->remote_control(this->index_, call);
}

// Change from Home Assistant: stored only, the thermostat reads it (16 11) the next time it wakes up.
void X3DSniffer::remote_control(size_t index, const climate::ClimateCall &call) {
  if (index >= this->thermostats_.size() || this->thermostats_[index].remote == nullptr)
    return;
  Thermostat &th = this->thermostats_[index];
  bool on = th.remote_on;
  uint8_t setpoint2 = th.remote_setpoint2;
  if (call.get_mode().has_value())
    on = *call.get_mode() != climate::CLIMATE_MODE_OFF;
  if (call.get_target_temperature().has_value()) {
    int value2 = (int) (*call.get_target_temperature() * 2.0f + 0.5f);
    if (value2 >= 10 && value2 <= 60)
      setpoint2 = value2;
  }
  if (on != th.remote_on || setpoint2 != th.remote_setpoint2) {
    th.remote_on = on;
    th.remote_setpoint2 = setpoint2;
    this->save_remote_(th);
  }
  this->publish_remote_(th);
}

// Change made on the thermostat (write acknowledged by us).
void X3DSniffer::receiver_write_(Thermostat &th, uint16_t reg, uint8_t b0, uint8_t b1) {
  if (reg != 0x1631)
    return;  // 16 41 (before on / off) and 16 61 (timer): acknowledged, nothing to do
  bool on = th.remote_on;
  uint8_t setpoint2 = th.remote_setpoint2;
  if (b0 == 0xff) {  // ff 01 = off, ff 00 = back on with the setpoint kept by the receiver
    on = b1 != 0x01;
  } else if (!on && b0 == 0x28 && b1 == 0x00) {
    on = true;  // some Tybox 5101 turn on by writing their default setpoint (20): keep ours
  } else if (b0 >= 10 && b0 <= 60) {
    on = true;
    setpoint2 = b0;
  }
  if (on == th.remote_on && setpoint2 == th.remote_setpoint2)
    return;
  th.remote_on = on;
  th.remote_setpoint2 = setpoint2;
  this->save_remote_(th);
  ESP_LOGI(TAG, "%06x: %s, setpoint %.1f (buttons)", (unsigned) th.radio_id, on ? "heat" : "off", setpoint2 / 2.0f);
  this->publish_remote_(th);
}

// --- pairing --------------------------------------------------------------------------------------------

void X3DSniffer::remote_pair() {
  if (!this->tx_allowed_) {
    this->result_("refused: transmit not allowed (switch off)");
    return;
  }
  this->remote_pairing_until_ = (millis() + PAIRING_WINDOW_MS) | 1;
  this->result_("waiting for a thermostat in association mode (2 minutes)");
}

void X3DSniffer::remote_forget(const char *radio_id) {
  uint32_t id = strtoul(radio_id, nullptr, 16);
  for (auto &th : this->thermostats_) {
    if (th.remote == nullptr || th.radio_id != id)
      continue;
    th.remote_slot = -1;
    this->save_remote_(th);
    this->backup_paired_ = -1;
    this->result_("thermostat %06x forgotten", (unsigned) id);
    return;
  }
  this->result_("refused: unknown thermostat %s", radio_id);
}

// --- radio ----------------------------------------------------------------------------------------------

// Listens until base + offset. The other copies of the message refine the time base (the earliest wins: a late
// reading only adds delay) and the answers of the other receivers are merged, as every receiver does.
void X3DSniffer::receiver_wait_(uint8_t *message, uint32_t *base_us, uint32_t offset_us) {
  while ((int32_t) (micros() - (*base_us + offset_us)) < 0) {
    if (!this->irq_pin_->digital_read())
      continue;
    uint32_t now = micros();
    uint8_t buf[66];
    int rssi10;
    uint8_t read_len;
    if (!this->read_packet_(buf, &rssi10, &read_len) || buf[0] != message[0] ||
        memcmp(buf, message, frame::payload_index(message)) != 0)
      continue;
    const uint8_t *p = &buf[frame::payload_index(buf)];
    if ((p[frame::P_PASS] & 0xf8) == 0) {
      uint32_t base = now + (p[frame::P_PASS] & 0x07) * SLOT_US;
      if ((int32_t) (base - *base_us) < 0)
        *base_us = base;
    } else {
      for (int i = frame::payload_index(message) + 1; i < message[0] - 2; i++)
        message[i] |= buf[i];
    }
  }
}

bool X3DSniffer::receiver_send_(const uint8_t *answer) {
  bool sent = this->send_packet_(answer, answer[0]);
  this->write_reg_(REG_OPMODE, MODE_RX);
  return sent;
}

// First copy received of a message. Answers it if it is for us; blocks until the last answer (~130 ms, 0.5 s when
// pairing) because the answers must leave in their time slots.
void X3DSniffer::receiver_message_(const uint8_t *buf, uint32_t rx_us) {
  if (!this->tx_allowed_ || buf[0] < 16)
    return;
  Thermostat *found = nullptr;
  for (auto &th : this->thermostats_)
    if (th.remote != nullptr && th.radio_id == raw_id(buf))
      found = &th;
  if (found == nullptr)
    return;
  Thermostat &th = *found;
  uint8_t index = frame::payload_index(buf);
  if (index + frame::P_DATA + 2 > buf[0])
    return;  // shorter than any message we answer
  const uint8_t *p = &buf[index];
  if (p[frame::P_PASS] & 0xf8)
    return;  // answer of another receiver
  if (buf[frame::IDX_MSG_NO] == th.remote_msg_no && millis() - th.remote_msg_ms < 2000)
    return;  // already answered
  th.remote_msg_no = buf[frame::IDX_MSG_NO];
  th.remote_msg_ms = millis();
  if (this->airtime_last_hour_() + 40 > this->max_airtime_ms_) {
    ESP_LOGW(TAG, "%06x: not answered, transmit time limit reached", (unsigned) th.radio_id);
    return;
  }

  uint8_t message[66];
  memcpy(message, buf, buf[0]);
  uint32_t base_us = rx_us + (p[frame::P_PASS] & 0x07) * SLOT_US;
  uint32_t lead_us = (9 + buf[0]) * 200 + TX_SETUP_US;  // start of our frame before the end of its slot
  uint16_t transfer = frame::get_le16(&p[frame::P_TRANSFER]);
  bool pairing_message = buf[frame::IDX_MSG_TYPE] == frame::MSG_TYPE_PAIR;

  if (pairing_message && this->remote_pairing_until_ != 0 && p[8] == 0) {
    if ((int32_t) (millis() - this->remote_pairing_until_) > 0) {
      this->remote_pairing_until_ = 0;
    } else {
      uint8_t slot = p[frame::P_PAIR_SLOT];
      uint16_t token = frame::get_le16(&p[frame::P_PAIR_TOKEN]);
      if (slot < 16 && !(transfer & (1 << slot))) {
        if (p[frame::P_PAIR_STATE] == frame::PAIR_OPEN) {
          th.remote_token = (random_uint32() & 0x7f7f) | 0x0101;  // any non-zero token
          this->receiver_wait_(message, &base_us, PAIR_ANSWER_US + slot * PAIR_ANSWER_SLOT_US - lead_us);
          frame::make_pair_answer(message, slot, th.remote_token);
          bool sent = this->receiver_send_(message);
          ESP_LOGI(TAG, "%06x: pairing opened for slot %d, token %04x %s", (unsigned) th.radio_id, slot,
                   th.remote_token, sent ? "sent" : "NOT sent");
          return;
        }
        if (p[frame::P_PAIR_STATE] == frame::PAIR_CONFIRM && token != 0 && token == th.remote_token) {
          this->receiver_wait_(message, &base_us, SLOT_US - lead_us);
          frame::make_pair_answer(message, slot, token);
          this->receiver_send_(message);
          th.remote_slot = slot;
          th.remote_token = 0;
          this->remote_pairing_until_ = 0;
          this->save_remote_(th);
          this->backup_paired_ = -1;  // publish the new backup
          this->result_("thermostat %06x paired with us (slot %d)", (unsigned) th.radio_id, slot);
          return;
        }
      }
    }
  }

  if (th.remote_slot < 0 || !(transfer & (1 << th.remote_slot)))
    return;
  uint8_t slot = th.remote_slot;
  uint8_t devices = frame::highest_bit(transfer) + 1;
  bool targeted = !pairing_message && (frame::get_le16(&p[frame::P_TARGET]) & (1 << slot));
  uint8_t action = p[frame::P_ACTION] & 0x0f;
  uint16_t reg = p[frame::P_REGISTER] << 8 | p[frame::P_REGISTER + 1];
  uint8_t data[2] = {0, 0};
  bool read = targeted && action == frame::ACTION_READ;
  bool processed = read ? frame::receiver_register(reg, th.remote_on, th.remote_setpoint2, data)
                        : targeted && frame::receiver_accepts(action, reg);

  int sent = 0, rounds = pairing_message ? 1 : 3;
  for (int round = 1; round <= rounds; round++) {
    this->receiver_wait_(message, &base_us,
                         (frame::answer_position(round, slot, devices) + 1) * SLOT_US - lead_us);
    uint8_t answer[66];
    memcpy(answer, message, message[0]);
    frame::make_answer(answer, round, slot, processed, read ? data : nullptr);
    sent += this->receiver_send_(answer);
  }
  ESP_LOGI(TAG, "%06x: action %02x register %04x answered %d/%d%s", (unsigned) th.radio_id, action, reg, sent, rounds,
           processed ? "" : " (passed on only)");

  if (!targeted)
    return;
  uint8_t offset = frame::P_DATA + 2 * slot;
  if (action == frame::ACTION_WRITE && processed && index + offset + 2 <= buf[0] - 2) {
    this->receiver_write_(th, reg, p[offset], p[offset + 1]);
  } else if (action == frame::ACTION_RESET && reg == 0xe000) {
    th.remote_slot = -1;
    this->save_remote_(th);
    this->backup_paired_ = -1;
    this->result_("thermostat %06x removed its association with us", (unsigned) th.radio_id);
  }
}

}  // namespace x3d_sniffer
}  // namespace esphome

#endif  // USE_X3D_CONTROLLER
