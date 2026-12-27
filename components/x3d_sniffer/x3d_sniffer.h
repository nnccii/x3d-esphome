#pragma once

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/components/spi/spi.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/climate/climate.h"
#include "esphome/core/defines.h"
#ifdef USE_X3D_CONTROLLER
#include "esphome/components/switch/switch.h"
#include "esphome/core/preferences.h"
#endif
#include <vector>

namespace esphome {
namespace x3d_sniffer {

class X3DSniffer;

// One heating zone as a Home Assistant thermostat: state from the receiver (setpoint, on / off) and the
// thermostat (room temperature). Changes from Home Assistant are written to the receiver by our controller
// and shown only once acknowledged.
class X3DClimate : public climate::Climate {
 public:
  void set_parent(X3DSniffer *parent, size_t index) {
    this->parent_ = parent;
    this->index_ = index;
  }
  climate::ClimateTraits traits() override;

 protected:
  void control(const climate::ClimateCall &call) override;
  X3DSniffer *parent_{nullptr};
  size_t index_{0};
};

#ifdef USE_X3D_CONTROLLER
// A thermostat paired with us instead of (or next to) its receiver: setpoint and on / off chosen on its buttons.
// Changes from Home Assistant are only stored: the thermostat reads them when it wakes up.
class X3DRemoteClimate : public climate::Climate {
 public:
  void set_parent(X3DSniffer *parent, size_t index) {
    this->parent_ = parent;
    this->index_ = index;
  }
  climate::ClimateTraits traits() override;

 protected:
  void control(const climate::ClimateCall &call) override;
  X3DSniffer *parent_{nullptr};
  size_t index_{0};
};

// "Transmit allowed" switch: the controller never transmits while it is off. State at boot: restore mode.
class TransmitSwitch : public switch_::Switch {
 public:
  void set_parent(X3DSniffer *parent) { this->parent_ = parent; }

 protected:
  void write_state(bool state) override;
  X3DSniffer *parent_{nullptr};
};
#endif

class X3DSniffer : public Component,
                   public spi::SPIDevice<spi::BIT_ORDER_MSB_FIRST, spi::CLOCK_POLARITY_LOW, spi::CLOCK_PHASE_LEADING,
                                         spi::DATA_RATE_1MHZ> {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_irq_pin(GPIOPin *pin) { this->irq_pin_ = pin; }
  void set_frame_sensor(text_sensor::TextSensor *s) { this->frame_sensor_ = s; }
  void set_chip_sensor(text_sensor::TextSensor *s) { this->chip_sensor_ = s; }
  void set_ok_sensor(sensor::Sensor *s) { this->ok_sensor_ = s; }
  void set_bad_sensor(sensor::Sensor *s) { this->bad_sensor_ = s; }
  void set_box_id(uint32_t id) { this->box_id_ = id; }
  void add_raw_ignore(uint32_t radio_id) { this->raw_ignore_.push_back(radio_id); }
  void add_thermostat(uint32_t radio_id, int zone, int controller_slot, sensor::Sensor *temperature,
                      sensor::Sensor *setpoint, binary_sensor::BinarySensor *battery_low, X3DClimate *climate) {
    Thermostat th;
    th.radio_id = radio_id;
    th.zone = zone;
    th.controller_slot = controller_slot;
    th.temperature = temperature;
    th.setpoint = setpoint;
    th.battery_low = battery_low;
    th.climate = climate;
    if (climate != nullptr)
      climate->set_parent(this, this->thermostats_.size());
    this->thermostats_.push_back(th);
  }
  // Called by X3DClimate::control().
  void climate_control(size_t index, const climate::ClimateCall &call);

#ifdef USE_X3D_CONTROLLER
  // Controller mode (transmits). Everything below is only compiled when "controller:" is configured.
  void set_controller(uint32_t radio_id, uint8_t network, int8_t power_dbm, uint32_t max_airtime_ms_per_hour) {
    this->ctrl_id_ = radio_id;
    this->ctrl_network_ = network;
    this->ctrl_power_dbm_ = power_dbm;
    this->max_airtime_ms_ = max_airtime_ms_per_hour;
  }
  void set_transmit_switch(TransmitSwitch *s) { this->tx_switch_ = s; }
  void set_poll_interval(uint32_t ms) { this->poll_interval_ms_ = ms; }
  void set_result_sensor(text_sensor::TextSensor *s) { this->result_sensor_ = s; }
  void set_backup_sensor(text_sensor::TextSensor *s) { this->backup_sensor_ = s; }
  void set_transmit_allowed(bool allowed);

  // Actions (called from Home Assistant through api actions). slot = device number in our network (0-15).
  void pair();                                         // pair the receiver waiting in pairing mode (button)
  void unpair(int slot);                               // remove a receiver from our network
  void read_register(int slot, uint16_t reg);          // e.g. 0x1611 (setpoint + status)
  void write_register(int slot, uint16_t reg, uint16_t value);
  void write_setpoint(int slot, float temperature);   // register 16 31, as the Tydom writes it
  void set_zone_on(int slot, bool on);                 // 16 31 = ff 00 (on) / ff 01 (off), as the Tydom
  void association_mode(int slot);                     // 14 01 = 00 00: puts the receiver in pairing mode
  void poll();                                         // one read of 16 11 for every zone with a slot
  void forget(int slot);                               // drop a slot locally, without transmitting
  void restore(const char *backup);                    // pairings + counter from the backup text sensor

  // Receiver role (x3d_receiver.cpp), for the thermostats with a "remote_climate".
  void add_remote(uint32_t radio_id, X3DRemoteClimate *climate);
  void remote_pair();                        // for 2 minutes, answer a known thermostat in association mode
  void remote_forget(const char *radio_id);  // stop answering this thermostat
  void remote_control(size_t index, const climate::ClimateCall &call);
#endif

 protected:
  struct Thermostat {
    uint32_t radio_id;
    int zone;                 // slot in the Tydom network (decoding of its reads / writes)
    int controller_slot{-1};  // slot in our own network (controller)
    sensor::Sensor *temperature{nullptr};
    sensor::Sensor *setpoint{nullptr};
    binary_sensor::BinarySensor *battery_low{nullptr};
    X3DClimate *climate{nullptr};
    int last_setpoint2{-1};    // last published setpoint x 2
    int last_flags{-1};        // last status byte of register 16 11
    int last_battery_low{-1};  // last published battery state
#ifdef USE_X3D_CONTROLLER
    X3DRemoteClimate *remote{nullptr};  // receiver role for this thermostat
    int remote_slot{-1};                // our slot in the network of the thermostat, -1 = not paired
    bool remote_on{true};
    uint8_t remote_setpoint2{42};
    uint16_t remote_token{0};  // pairing in progress
    uint8_t remote_msg_no{0};
    uint32_t remote_msg_ms{0};
    ESPPreferenceObject remote_pref;
#endif
  };
  struct LastMsg {
    uint32_t dev;
    uint8_t msg_no;
    uint32_t ms;
  };

  uint8_t read_reg_(uint8_t reg);
  void write_reg_(uint8_t reg, uint8_t value);
  bool init_radio_();
  void read_frame_();
  bool read_packet_(uint8_t *buf, int *rssi10, uint8_t *read_len);
  void decode_thermostat_(const uint8_t *buf);
  void decode_controller_(const uint8_t *buf);
  void publish_setpoint_(Thermostat &th, uint8_t value2, const char *source);
  // Receiver state seen in a read of 16 11 (setpoint x 2 or 0xf5, status flags) or a write of 16 31
  // (setpoint x 2 + 07, ff 01 = off, ff 00 = on).
  void apply_read_1611_(Thermostat &th, uint8_t b0, uint8_t b1, const char *source);
  void apply_write_1631_(Thermostat &th, uint8_t b0, uint8_t b1, const char *source);
  void publish_climate_(Thermostat &th, int off, int setpoint2, const char *source);
  void publish_counters_();

  GPIOPin *irq_pin_{nullptr};
  text_sensor::TextSensor *frame_sensor_{nullptr};
  text_sensor::TextSensor *chip_sensor_{nullptr};
  sensor::Sensor *ok_sensor_{nullptr};
  sensor::Sensor *bad_sensor_{nullptr};
  HighFrequencyLoopRequester high_freq_;

  std::vector<Thermostat> thermostats_;
  std::vector<uint32_t> raw_ignore_;
  std::vector<LastMsg> last_msgs_;  // last message number seen per device (repeat filter)
  uint32_t box_id_{0xFFFFFFFF};
  uint8_t last_dump_msg_{0};

  bool radio_ok_{false};
  uint8_t version_{0};
  uint32_t frames_ok_{0};
  uint32_t frames_bad_{0};
  uint32_t last_check_{0};
  uint32_t last_counters_{0};
  uint32_t last_rx_ms_{0};

#ifdef USE_X3D_CONTROLLER
  enum class Op : uint8_t { NONE, PAIR_OPEN, PAIR_CONFIRM, READ, WRITE, UNPAIR };
  struct SavedState {
    uint16_t magic;      // anti-replay counter, must never go back
    uint8_t msg_no;      // rolling message number
    uint16_t paired;     // bit mask of the receivers paired in our network
  } __attribute__((packed));

  void controller_setup_();
  void controller_loop_();
  struct Request {
    Op op;
    uint16_t target;
    uint16_t reg;
    uint16_t value;
  };
  bool start_(Op op, uint16_t target, uint16_t reg, uint16_t value);
  void enqueue_(Op op, uint16_t target, uint16_t reg, uint16_t value);
  std::vector<Request> queue_;
  uint8_t build_frame_(uint8_t *frame, uint8_t msg_type, uint8_t status0, const uint8_t *payload, uint8_t len);
  bool transmit_copies_();
  bool send_packet_(const uint8_t *frame, uint8_t len);
  uint32_t airtime_last_hour_();
  void merge_answer_(const uint8_t *buf);
  void finish_();
  void result_(const char *fmt, ...);
  void save_state_();
  void publish_backup_();
  struct RemoteState {
    int8_t slot;
    uint8_t on;
    uint8_t setpoint2;
  } __attribute__((packed));
  void receiver_setup_();
  void receiver_message_(const uint8_t *buf, uint32_t rx_us);
  void receiver_wait_(uint8_t *message, uint32_t *base_us, uint32_t offset_us);
  bool receiver_send_(const uint8_t *answer);
  void receiver_write_(Thermostat &th, uint16_t reg, uint8_t b0, uint8_t b1);
  void save_remote_(Thermostat &th);
  void publish_remote_(Thermostat &th);
  uint32_t remote_pairing_until_{0};  // millis(), 0 = closed

  uint32_t ctrl_id_{0};
  uint8_t ctrl_network_{4};
  int8_t ctrl_power_dbm_{9};
  uint32_t max_airtime_ms_{3000};
  uint32_t poll_interval_ms_{0};   // automatic grouped read of 16 11 (0 = off)
  uint32_t last_poll_ms_{0};
  TransmitSwitch *tx_switch_{nullptr};
  text_sensor::TextSensor *result_sensor_{nullptr};
  text_sensor::TextSensor *backup_sensor_{nullptr};
  int32_t backup_paired_{-1};      // pairings in the last published backup (-1 = never published)
  uint32_t last_backup_ms_{0};
  bool tx_allowed_{false};
  ESPPreferenceObject pref_;
  SavedState state_{0, 0, 0};

  Op op_{Op::NONE};
  bool op_sent_{false};
  uint8_t op_slot_{0};       // pairing / single target slot
  uint16_t op_target_{0};    // target mask
  uint16_t op_reg_{0};
  uint16_t op_value_{0};
  uint32_t op_queued_ms_{0};
  uint32_t op_deadline_{0};
  uint8_t frame_[64];
  uint8_t answer_[64];

  uint16_t airtime_ms_[60]{};      // transmit time per minute, last hour
  uint32_t airtime_minute_[60]{};  // minute number of each bucket
#endif
};

}  // namespace x3d_sniffer
}  // namespace esphome
