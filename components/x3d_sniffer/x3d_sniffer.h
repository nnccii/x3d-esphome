#pragma once

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/components/spi/spi.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include <vector>

namespace esphome {
namespace x3d_sniffer {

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
  void add_thermostat(uint32_t radio_id, int zone, sensor::Sensor *temperature, sensor::Sensor *setpoint,
                      binary_sensor::BinarySensor *battery_low) {
    this->thermostats_.push_back({radio_id, zone, temperature, setpoint, battery_low});
  }

 protected:
  struct Thermostat {
    uint32_t radio_id;
    int zone;
    sensor::Sensor *temperature;
    sensor::Sensor *setpoint;
    binary_sensor::BinarySensor *battery_low;
    int last_setpoint2{-1};    // last published setpoint x 2
    int last_flags{-1};        // last status byte of register 16 11
    int last_battery_low{-1};  // last published battery state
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
  void decode_thermostat_(const uint8_t *buf);
  void decode_controller_(const uint8_t *buf);
  void publish_setpoint_(Thermostat &th, uint8_t value2, const char *source);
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
};

}  // namespace x3d_sniffer
}  // namespace esphome
