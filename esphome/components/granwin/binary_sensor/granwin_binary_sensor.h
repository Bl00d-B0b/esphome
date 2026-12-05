#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/granwin/granwin.h"

namespace esphome::granwin {

class GranwinBinarySensor final : public binary_sensor::BinarySensor {
 public:
  // Called from generated code before setup, after the datapoint setters
  void register_listeners();
  // Called from the hub's dump_config()
  void dump_child_config();
  void set_sensor_id(uint8_t sensor_id) { this->sensor_id_ = sensor_id; }
  void set_bitmask(uint32_t bitmask) { this->bitmask_ = bitmask; }

  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }

 protected:
  Granwin *parent_;
  // On while any of these bits is set; all of them: on while the value is not 0
  uint32_t bitmask_{0xFFFFFFFF};
  uint8_t sensor_id_{0};
};

}  // namespace esphome::granwin
