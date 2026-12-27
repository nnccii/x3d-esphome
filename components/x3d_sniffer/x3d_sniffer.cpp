#include "x3d_sniffer.h"
#include "esphome/core/log.h"

// Receiver. Without "controller:" in the configuration this file is listen-only: only 0x04 (standby) and
// 0x10 (receive) are ever written to RegOpMode. Transmission lives in x3d_controller.cpp and x3d_receiver.cpp
// (USE_X3D_CONTROLLER).

namespace esphome {
namespace x3d_sniffer {

static const char *const TAG = "x3d";

// SX1231 registers
static const uint8_t REG_FIFO = 0x00, REG_OPMODE = 0x01, REG_DATAMODUL = 0x02, REG_BITRATE_MSB = 0x03,
                     REG_FDEV_MSB = 0x05, REG_FRF_MSB = 0x07, REG_VERSION = 0x10, REG_OCP = 0x13, REG_RXBW = 0x19,
                     REG_AFCBW = 0x1A, REG_AFCFEI = 0x1E, REG_RSSIVALUE = 0x24, REG_DIOMAPPING1 = 0x25,
                     REG_DIOMAPPING2 = 0x26, REG_IRQFLAGS1 = 0x27, REG_IRQFLAGS2 = 0x28, REG_RSSITHRESH = 0x29,
                     REG_PREAMBLE_MSB = 0x2C, REG_SYNCCONFIG = 0x2E, REG_SYNCVALUE1 = 0x2F, REG_PACKETCONFIG1 = 0x37,
                     REG_PAYLOADLENGTH = 0x38, REG_FIFOTHRESH = 0x3C, REG_PACKETCONFIG2 = 0x3D, REG_TESTLNA = 0x58,
                     REG_TESTDAGC = 0x6F;
static const uint8_t MODE_STANDBY = 0x04, MODE_RX = 0x10;

static const uint32_t X3D_FREQ_HZ = 868950000UL;
static const uint8_t X3D_SYNC[4] = {0x81, 0x69, 0x96, 0x7E};

static uint32_t device_id(const uint8_t *buf) { return (uint32_t) buf[5] << 16 | (uint32_t) buf[6] << 8 | buf[7]; }

uint8_t X3DSniffer::read_reg_(uint8_t reg) {
  this->enable();
  this->write_byte(reg & 0x7F);
  uint8_t value = this->read_byte();
  this->disable();
  return value;
}

void X3DSniffer::write_reg_(uint8_t reg, uint8_t value) {
  this->enable();
  this->write_byte(reg | 0x80);
  this->write_byte(value);
  this->disable();
}

static uint16_t crc16_xmodem(const uint8_t *data, size_t len) {
  uint16_t crc = 0x0000;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t) data[i] << 8;
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

bool X3DSniffer::init_radio_() {
  this->version_ = this->read_reg_(REG_VERSION);
  // Write / read-back test, as in the reference code
  this->write_reg_(REG_SYNCVALUE1, 0xAA);
  bool w1 = this->read_reg_(REG_SYNCVALUE1) == 0xAA;
  this->write_reg_(REG_SYNCVALUE1, 0x55);
  bool w2 = this->read_reg_(REG_SYNCVALUE1) == 0x55;
  if (this->version_ != 0x24 || !w1 || !w2) {
    ESP_LOGE(TAG, "RFM69 not found: RegVersion=0x%02X (expected 0x24), write/read-back %s", this->version_,
             (w1 && w2) ? "OK" : "failed");
    if (this->chip_sensor_ != nullptr) {
      char text[48];
      snprintf(text, sizeof(text), "error: version 0x%02X, SPI %s", this->version_, (w1 && w2) ? "OK" : "failed");
      this->chip_sensor_->publish_state(text);
    }
    return false;
  }

  this->write_reg_(REG_OCP, 0x0F);
  this->write_reg_(REG_OPMODE, MODE_STANDBY);
  uint32_t start = millis();
  while ((this->read_reg_(REG_IRQFLAGS1) & 0x80) == 0 && millis() - start < 50) {
  }

  this->write_reg_(REG_DATAMODUL, 0x00);  // packet mode, FSK, no shaping
  const uint16_t bitrate = 800;           // 32 MHz / 40000 baud
  this->write_reg_(REG_BITRATE_MSB, bitrate >> 8);
  this->write_reg_(REG_BITRATE_MSB + 1, bitrate & 0xFF);
  const uint16_t fdev = 1311;  // 80 kHz / 61.035 Hz
  this->write_reg_(REG_FDEV_MSB, fdev >> 8);
  this->write_reg_(REG_FDEV_MSB + 1, fdev & 0xFF);
  const uint32_t frf = (uint32_t) (((uint64_t) X3D_FREQ_HZ * 524288ULL + 16000000ULL) / 32000000ULL);
  this->write_reg_(REG_FRF_MSB, (frf >> 16) & 0xFF);
  this->write_reg_(REG_FRF_MSB + 1, (frf >> 8) & 0xFF);
  this->write_reg_(REG_FRF_MSB + 2, frf & 0xFF);
  this->write_reg_(REG_RXBW, 0x42);         // DCC 4 %, 125 kHz
  this->write_reg_(REG_AFCBW, 0x93);        // DCC 1 %, 41.7 kHz
  this->write_reg_(REG_AFCFEI, 0x00);       // value effectively written by the reference code
  this->write_reg_(REG_DIOMAPPING1, 0x40);  // DIO0 = PayloadReady in RX
  this->write_reg_(REG_DIOMAPPING2, 0x07);  // clock output off
  this->write_reg_(REG_RSSITHRESH, 228);    // -114 dBm
  this->write_reg_(REG_PREAMBLE_MSB, 0x00);
  this->write_reg_(REG_PREAMBLE_MSB + 1, 0x04);
  this->write_reg_(REG_SYNCCONFIG, 0x98);  // sync on, 4 bytes, no tolerance
  for (int i = 0; i < 4; i++)
    this->write_reg_(REG_SYNCVALUE1 + i, X3D_SYNC[i]);
  this->write_reg_(REG_PACKETCONFIG1, 0xC0);  // variable length, whitening, hardware CRC off
  this->write_reg_(REG_PAYLOADLENGTH, 64);
  this->write_reg_(REG_PACKETCONFIG2, 0x52);  // inter-packet RX delay, auto RX restart
  this->write_reg_(REG_FIFOTHRESH, 0x8F);
  this->write_reg_(REG_TESTLNA, 0x2D);   // high sensitivity
  this->write_reg_(REG_TESTDAGC, 0x30);  // improved DAGC
#ifdef USE_X3D_CONTROLLER
  this->write_reg_(REG_OCP, 0x1A);   // over-current protection on (95 mA)
  this->write_reg_(0x5A, 0x55);      // RegTestPa1: normal mode (no +20 dBm boost)
  this->write_reg_(0x5C, 0x70);      // RegTestPa2: normal mode
#endif
  this->write_reg_(REG_OPMODE, MODE_RX);

  ESP_LOGI(TAG, "RFM69 OK (RegVersion 0x24), listening on 868.95 MHz (FRF 0x%06X)", (unsigned) frf);
  if (this->chip_sensor_ != nullptr)
    this->chip_sensor_->publish_state("OK: RFM69 0x24, listening on 868.95 MHz");
  return true;
}

void X3DSniffer::setup() {
  this->irq_pin_->setup();
  this->spi_setup();
  delay(10);
  this->radio_ok_ = this->init_radio_();
  // Mesh replies follow each other every ~18 ms and the FIFO holds a single packet: poll DIO0 continuously.
  this->high_freq_.start();
  this->last_check_ = millis();
#ifdef USE_X3D_CONTROLLER
  this->controller_setup_();
#endif
}

// Reads the packet waiting in the FIFO (66-byte buffer) and restarts the reception. *read_len = 0: nothing to read.
// Returns true if the CRC is right.
bool X3DSniffer::read_packet_(uint8_t *buf, int *rssi10, uint8_t *read_len) {
  *read_len = 0;
  if ((this->read_reg_(REG_IRQFLAGS2) & 0x04) == 0)  // PayloadReady
    return false;
  *rssi10 = -(int) this->read_reg_(REG_RSSIVALUE) * 5;  // tenths of dBm
  this->write_reg_(REG_OPMODE, MODE_STANDBY);

  this->enable();
  this->write_byte(REG_FIFO);
  buf[0] = this->read_byte();
  uint8_t len = buf[0] > 64 ? 64 : buf[0];
  if (len > 0)
    this->read_array(&buf[1], len);
  this->disable();
  this->write_reg_(REG_OPMODE, MODE_RX);

  // The first byte is the total frame length, including itself and the 2-byte CRC.
  bool valid = false;
  if (buf[0] >= 3 && buf[0] <= 64) {
    uint16_t crc = crc16_xmodem(buf, buf[0] - 2);
    valid = crc == ((uint16_t) buf[buf[0] - 2] << 8 | buf[buf[0] - 1]);
  }
  *read_len = (buf[0] >= 3 && buf[0] <= 64) ? buf[0] : (uint8_t) (len + 1);
  this->last_rx_ms_ = millis();
  if (valid) {
    this->frames_ok_++;
  } else {
    this->frames_bad_++;
  }
  return valid;
}

void X3DSniffer::read_frame_() {
  uint32_t rx_us = micros();
  uint8_t buf[66];
  int rssi10 = 0;
  uint8_t shown = 0;
  bool valid = this->read_packet_(buf, &rssi10, &shown);
  if (shown == 0)
    return;
#ifdef USE_X3D_CONTROLLER
  if (valid)
    this->receiver_message_(buf, rx_us);  // first: the answers must leave in their time slots
#endif
  char hex[64 * 2 + 1];
  for (uint8_t i = 0; i < shown; i++)
    snprintf(&hex[i * 2], 3, "%02x", buf[i]);
  hex[shown * 2] = 0;

  if (!valid) {
    ESP_LOGD(TAG, "bad CRC rssi=%d.%d %s", rssi10 / 10, abs(rssi10 % 10), hex);
    return;
  }
  uint32_t dev = device_id(buf);

  // X3D mesh: the initiator sends 5 copies (counter 04 -> 00), then every addressed device answers by
  // filling its data slot. For the controller, every copy may carry new answers: decode them all
  // (sensors are only published on change).
  if (dev == this->box_id_)
    this->decode_controller_(buf);
#ifdef USE_X3D_CONTROLLER
  if (dev == this->ctrl_id_ && this->op_ != Op::NONE && this->op_sent_)
    this->merge_answer_(buf);
#endif

  // For logging and thermostat messages, only the first copy matters.
  uint32_t now = millis();
  bool repeat = false, known = false;
  for (auto &last : this->last_msgs_) {
    if (last.dev != dev)
      continue;
    known = true;
    repeat = last.msg_no == buf[2] && now - last.ms < 5000;
    last.msg_no = buf[2];
    last.ms = now;
    break;
  }
  if (!known) {
    if (this->last_msgs_.size() >= 32)
      this->last_msgs_.erase(this->last_msgs_.begin());
    this->last_msgs_.push_back({dev, buf[2], now});
  }
  if (repeat) {
    ESP_LOGV(TAG, "repeat rssi=%d.%d %s", rssi10 / 10, abs(rssi10 % 10), hex);
    return;
  }

  bool ignored = false;
  for (uint32_t id : this->raw_ignore_)
    if (id == dev)
      ignored = true;
  // Controller frames stay out of the text sensor only for its routine polls (reads of 16 11, 16 41 and
  // 15 11): anything else it sends (writes, other registers, pairing...) is worth seeing.
  if (ignored && dev == this->box_id_) {
    bool routine = buf[0] >= 28 && buf[4] == 0x0c && (buf[23] & 0x0F) == 0x01 &&
                   ((buf[24] == 0x16 && (buf[25] == 0x11 || buf[25] == 0x41)) || (buf[24] == 0x15 && buf[25] == 0x11));
    ignored = routine;
  }
  if (ignored) {
    ESP_LOGD(TAG, "frame %06x rssi=%d.%d %s", (unsigned) dev, rssi10 / 10, abs(rssi10 % 10), hex);
  } else {
    ESP_LOGI(TAG, "frame %06x rssi=%d.%d %s", (unsigned) dev, rssi10 / 10, abs(rssi10 % 10), hex);
    if (this->frame_sensor_ != nullptr) {
      char out[200];
      snprintf(out, sizeof(out), "%u|%d.%d|%s", (unsigned) this->frames_ok_, rssi10 / 10, abs(rssi10 % 10), hex);
      this->frame_sensor_->publish_state(out);
    }
  }
  if (dev != this->box_id_)
    this->decode_thermostat_(buf);
}

// Messages sent by a thermostat (observed on a Tydom installation):
//  - room temperature, every 5 minutes: 15-byte header (byte 4 = 0x0f), header payload "x5 98 08 00"
//    followed by the temperature in 1/100 degC, little endian (bytes 13-14);
//  - header flags (byte 9): 0x10 = battery low ("15 98" instead of "05 98");
//  - setpoint change with the buttons: write of register 16 31 (bytes 23-25 = "09 16 31"),
//    setpoint x 2 in byte 28.
void X3DSniffer::decode_thermostat_(const uint8_t *buf) {
  uint32_t dev = device_id(buf);
  for (auto &th : this->thermostats_) {
    if (th.radio_id != dev)
      continue;
    int battery_low = (buf[9] & 0x10) ? 1 : 0;
    if (battery_low != th.last_battery_low) {
      th.last_battery_low = battery_low;
      ESP_LOGI(TAG, "%06x: battery %s (header 0x%02x)", (unsigned) dev, battery_low ? "LOW" : "ok", buf[9]);
      if (th.battery_low != nullptr)
        th.battery_low->publish_state(battery_low);
    }
    if (buf[0] >= 17 && buf[4] == 0x0f && buf[11] == 0x08 && buf[12] == 0x00) {
      float temperature = (int16_t) (buf[13] | buf[14] << 8) / 100.0f;
      ESP_LOGI(TAG, "%06x: temperature %.2f degC", (unsigned) dev, temperature);
      if (temperature > -30 && temperature < 60) {
        if (th.temperature != nullptr)
          th.temperature->publish_state(temperature);
        if (th.climate != nullptr) {
          th.climate->current_temperature = temperature;
          th.climate->publish_state();
        }
#ifdef USE_X3D_CONTROLLER
        if (th.remote != nullptr) {
          th.remote->current_temperature = temperature;
          th.remote->publish_state();
        }
#endif
      }
    } else if (buf[0] >= 32 && buf[4] == 0x0c && buf[23] == 0x09 && buf[24] == 0x16 && buf[25] == 0x31) {
      ESP_LOGI(TAG, "%06x: writes 16 31 = %02x %02x", (unsigned) dev, buf[28], buf[29]);
#ifdef USE_X3D_CONTROLLER
      // Paired with us only: its receiver does not get this setpoint any more.
      if (th.remote_slot >= 0 && ((buf[17] | buf[18] << 8) & ~(1 << th.remote_slot)) == 0)
        return;
#endif
      this->apply_write_1631_(th, buf[28], buf[29], "thermostat");
    }
    return;
  }
}

void X3DSniffer::publish_setpoint_(Thermostat &th, uint8_t value2, const char *source) {
  if (value2 < 10 || value2 > 70 || value2 == th.last_setpoint2)
    return;
  th.last_setpoint2 = value2;
  ESP_LOGI(TAG, "zone %d: setpoint %.1f degC (%s)", th.zone, value2 / 2.0f, source);
  if (th.setpoint != nullptr)
    th.setpoint->publish_state(value2 / 2.0f);
}

void X3DSniffer::apply_read_1611_(Thermostat &th, uint8_t b0, uint8_t b1, const char *source) {
  if (b0 == 0 && b1 == 0)
    return;  // acknowledged but no data (seen once, every zone at the same time): would show an off zone as heating
  if (b1 != th.last_flags) {
    th.last_flags = b1;
    ESP_LOGI(TAG, "zone %d: status 0x%02x (%s)", th.zone, b1, source);
  }
  bool off = (b1 & 0x20) != 0;  // 0x20 = disabled (receiver off), the setpoint then reads 0xf5
  if (!off)
    this->publish_setpoint_(th, b0, source);
  this->publish_climate_(th, off ? 1 : 0, off ? -1 : b0, source);
}

void X3DSniffer::apply_write_1631_(Thermostat &th, uint8_t b0, uint8_t b1, const char *source) {
  if (b0 == 0xff) {  // ff 01 = off, ff 00 = back on (the receiver restores its setpoint)
    if (b1 == 0x01 || b1 == 0x00)
      this->publish_climate_(th, b1 == 0x01 ? 1 : 0, -1, source);
    return;
  }
  this->publish_setpoint_(th, b0, source);
  this->publish_climate_(th, -1, b0, source);
}

void X3DSniffer::publish_climate_(Thermostat &th, int off, int setpoint2, const char *source) {
  if (th.climate == nullptr)
    return;
  bool changed = false;
  if (off >= 0) {
    auto mode = off ? climate::CLIMATE_MODE_OFF : climate::CLIMATE_MODE_HEAT;
    if (th.climate->mode != mode) {
      th.climate->mode = mode;
      changed = true;
    }
  }
  if (setpoint2 >= 10 && setpoint2 <= 70 && th.climate->target_temperature != setpoint2 / 2.0f) {
    th.climate->target_temperature = setpoint2 / 2.0f;
    changed = true;
  }
  if (changed) {
    ESP_LOGI(TAG, "zone %d: %s, setpoint %.1f (%s)", th.zone,
             th.climate->mode == climate::CLIMATE_MODE_OFF ? "off" : "heat", th.climate->target_temperature, source);
    th.climate->publish_state();
  }
}

climate::ClimateTraits X3DClimate::traits() {
  climate::ClimateTraits traits;
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);
  traits.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT});
  traits.set_visual_min_temperature(5.0f);
  traits.set_visual_max_temperature(30.0f);
  traits.set_visual_target_temperature_step(0.5f);
  traits.set_visual_current_temperature_step(0.01f);
  return traits;
}

void X3DClimate::control(const climate::ClimateCall &call) {
  if (this->parent_ != nullptr)
    this->parent_->climate_control(this->index_, call);
}

void X3DSniffer::climate_control(size_t index, const climate::ClimateCall &call) {
  if (index >= this->thermostats_.size())
    return;
  Thermostat &th = this->thermostats_[index];
#ifdef USE_X3D_CONTROLLER
  int slot = th.controller_slot;
  if (slot >= 0 && this->tx_allowed_ && (this->state_.paired & (1 << slot))) {
    // Nothing is shown before the receiver acknowledges: the state is updated from the answers.
    bool turning_on = false;
    if (call.get_mode().has_value()) {
      bool on = *call.get_mode() != climate::CLIMATE_MODE_OFF;
      turning_on = on;
      this->enqueue_(Op::WRITE, 1 << slot, 0x1631, on ? 0x00ff : 0x01ff);
    }
    if (call.get_target_temperature().has_value() &&
        (turning_on || (th.climate->mode != climate::CLIMATE_MODE_OFF && !call.get_mode().has_value()))) {
      int value2 = (int) (*call.get_target_temperature() * 2.0f + 0.5f);
      if (value2 >= 10 && value2 <= 60)
        this->enqueue_(Op::WRITE, 1 << slot, 0x1631, 0x0700 | value2);
    }
  } else {
    this->result_("refused for zone %d: %s", th.zone,
                  slot < 0 ? "no controller slot" : !this->tx_allowed_ ? "transmit not allowed (switch off)"
                                                                       : "slot not paired");
  }
#else
  ESP_LOGW(TAG, "zone %d: no controller configured, change ignored", th.zone);
#endif
  th.climate->publish_state();  // show the current (unchanged) state again
}

// Controller (Tydom) messages, layout from mr-sven's X3D-Protocol.md: after the 12-byte header
// (bytes 4-15) the payload is
//   <counter> <transfer 16b> <transferred 16b> <target 16b> <action> <register 2B> <ack 16b> <2 data bytes per slot>
// action: low nibble 1 = read, 9 = write; high nibble = number of additional data slots.
// The Tydom reads 16 11 (setpoint + status) and 16 41 of all zones every ~10 s and writes 16 31
// when a setpoint is changed from the app.
void X3DSniffer::decode_controller_(const uint8_t *buf) {
  if (buf[4] != 0x0c || buf[0] < 16 + 12 + 2 + 2)
    return;
  const uint8_t *p = &buf[16];
  int payload_len = buf[0] - 2 - 16;
  uint16_t target = p[5] | p[6] << 8;
  uint8_t action = p[7];
  uint16_t reg = p[8] << 8 | p[9];
  uint16_t ack = p[10] | p[11] << 8;
  int slots = (action >> 4) + 1;
  if (12 + 2 * slots > payload_len)
    return;

  // Debug: full content of a read, once per message, when every addressed device has answered.
  if ((action & 0x0F) == 0x01 && ack == target && buf[2] != this->last_dump_msg_) {
    this->last_dump_msg_ = buf[2];
    char line[5 * 16 + 1];
    int n = 0;
    for (int i = 0; i < slots && i < 16; i++)
      n += snprintf(&line[n], sizeof(line) - n, "%02x%02x ", p[12 + 2 * i], p[13 + 2 * i]);
    bool routine = reg == 0x1611 || reg == 0x1641 || reg == 0x1511;
    if (routine) {
      ESP_LOGD(TAG, "controller: read %04x, answers per slot: %s", reg, line);
    } else {
      // Unusual read (e.g. triggered from the app): keep the complete answers in the text sensor too.
      ESP_LOGI(TAG, "controller: read %04x, target %04x, answers per slot: %s", reg, target, line);
      if (this->frame_sensor_ != nullptr) {
        char out[200];
        snprintf(out, sizeof(out), "answers|read %04x|target %04x|%s", reg, target, line);
        this->frame_sensor_->publish_state(out);
      }
    }
  }

  for (auto &th : this->thermostats_) {
    int z = th.zone;
    if (z < 0 || z >= slots || !(target & (1 << z)))
      continue;
    uint8_t value = p[12 + 2 * z], flags = p[13 + 2 * z];
    if ((action & 0x0F) == 0x09 && reg == 0x1631) {
      this->apply_write_1631_(th, value, flags, "Tydom write");
    } else if ((action & 0x0F) == 0x01 && reg == 0x1611 && (ack & (1 << z))) {
      // Read: the slot was filled by the device that answered (its ack bit is set).
      this->apply_read_1611_(th, value, flags, "Tydom read");
    }
  }
}

void X3DSniffer::publish_counters_() {
  if (this->ok_sensor_ != nullptr)
    this->ok_sensor_->publish_state(this->frames_ok_);
  if (this->bad_sensor_ != nullptr)
    this->bad_sensor_->publish_state(this->frames_bad_);
}

void X3DSniffer::loop() {
  uint32_t now = millis();
  if (!this->radio_ok_) {
    if (now - this->last_check_ > 5000) {
      this->last_check_ = now;
      this->radio_ok_ = this->init_radio_();
    }
    return;
  }
  if (this->irq_pin_->digital_read())
    this->read_frame_();
#ifdef USE_X3D_CONTROLLER
  this->controller_loop_();
#endif

  if (now - this->last_check_ > 60000) {
    this->last_check_ = now;
    // Did the radio lose its settings (brown-out, reset)? The sync word must still be there.
    if (this->read_reg_(REG_SYNCVALUE1) != X3D_SYNC[0] || (this->read_reg_(REG_OPMODE) & 0x1C) != MODE_RX) {
      ESP_LOGW(TAG, "radio settings lost, re-initialising");
      this->radio_ok_ = this->init_radio_();
    }
    ESP_LOGD(TAG, "alive: valid frames %u, bad CRC %u", (unsigned) this->frames_ok_, (unsigned) this->frames_bad_);
  }
  if (now - this->last_counters_ > 300000) {  // counters every 5 minutes
    this->last_counters_ = now;
    this->publish_counters_();
  }
}

void X3DSniffer::dump_config() {
#ifdef USE_X3D_CONTROLLER
  ESP_LOGCONFIG(TAG, "X3D sniffer (RFM69) + controller %06x, network %d, max %d dBm, max %u ms/h on air",
                (unsigned) this->ctrl_id_, this->ctrl_network_, this->ctrl_power_dbm_, (unsigned) this->max_airtime_ms_);
#else
  ESP_LOGCONFIG(TAG, "X3D sniffer (RFM69, listen only)");
#endif
  LOG_PIN("  CS: ", this->cs_);
  LOG_PIN("  IRQ (DIO0): ", this->irq_pin_);
  ESP_LOGCONFIG(TAG, "  RegVersion: 0x%02X, radio %s", this->version_, this->radio_ok_ ? "OK" : "not found");
  ESP_LOGCONFIG(TAG, "  Thermostats: %u", (unsigned) this->thermostats_.size());
}

}  // namespace x3d_sniffer
}  // namespace esphome
