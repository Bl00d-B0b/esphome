#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/granwin/granwin.h"

namespace esphome::granwin {

/// On when any bit of the bitmask is set in the datapoint value (default: any bit).
class GranwinBinarySensor final : public binary_sensor::BinarySensor {
 public:
  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }
  void set_datapoint_id(uint8_t datapoint_id) { this->datapoint_id_ = datapoint_id; }
  void set_bitmask(uint32_t bitmask) { this->bitmask_ = bitmask; }
  void register_listeners() {
    this->parent_->register_listener(this->datapoint_id_, [this](const GranwinDatapoint &datapoint) {
      this->publish_state((datapoint.value & this->bitmask_) != 0);
    });
  }

 protected:
  Granwin *parent_{nullptr};
  uint32_t bitmask_{UINT32_MAX};
  uint8_t datapoint_id_{0};
};

}  // namespace esphome::granwin
