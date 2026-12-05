#pragma once

#include "esphome/components/granwin/granwin.h"
#include "esphome/components/sensor/sensor.h"

namespace esphome::granwin {

class GranwinSensor final : public sensor::Sensor {
 public:
  // Called from generated code before setup, after the datapoint setters
  void register_listeners();
  // Called from the hub's dump_config()
  void dump_child_config();
  void set_sensor_id(uint8_t sensor_id) { this->sensor_id_ = sensor_id; }
  void set_signed(bool is_signed) { this->signed_ = is_signed; }

  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }

 protected:
  Granwin *parent_;
  uint8_t sensor_id_{0};
  bool signed_{false};
};

}  // namespace esphome::granwin
