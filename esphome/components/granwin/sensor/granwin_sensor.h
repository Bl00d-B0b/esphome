#pragma once

#include "esphome/components/granwin/granwin.h"
#include "esphome/components/sensor/sensor.h"

namespace esphome::granwin {

class GranwinSensor final : public sensor::Sensor {
 public:
  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }
  void set_datapoint_id(uint8_t datapoint_id) { this->datapoint_id_ = datapoint_id; }
  void register_listeners() {
    this->parent_->register_listener(
        this->datapoint_id_, [this](const GranwinDatapoint &datapoint) { this->publish_state(datapoint.value); });
  }

 protected:
  Granwin *parent_{nullptr};
  uint8_t datapoint_id_{0};
};

}  // namespace esphome::granwin
