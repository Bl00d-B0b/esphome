#pragma once

#include "esphome/components/granwin/granwin.h"
#include "esphome/components/text_sensor/text_sensor.h"

namespace esphome::granwin {

class GranwinTextSensor final : public text_sensor::TextSensor {
 public:
  // Called from generated code before setup, after the datapoint setters
  void register_listeners();
  // Called from the hub's dump_config()
  void dump_child_config();
  void set_sensor_id(uint8_t sensor_id) { this->sensor_id_ = sensor_id; }

  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }

 protected:
  Granwin *parent_;
  uint8_t sensor_id_{0};
};

}  // namespace esphome::granwin
