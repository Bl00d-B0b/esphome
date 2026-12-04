#pragma once

#include "esphome/components/granwin/granwin.h"
#include "esphome/components/switch/switch.h"

namespace esphome::granwin {

/// The state follows the MCU's report, not the command.
class GranwinSwitch final : public switch_::Switch {
 public:
  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }
  void set_datapoint_id(uint8_t datapoint_id) { this->datapoint_id_ = datapoint_id; }
  void register_listeners() {
    this->parent_->register_listener(
        this->datapoint_id_, [this](const GranwinDatapoint &datapoint) { this->publish_state(datapoint.value != 0); });
  }

 protected:
  void write_state(bool state) override { this->parent_->set_datapoint_value(this->datapoint_id_, state ? 1 : 0); }

  Granwin *parent_{nullptr};
  uint8_t datapoint_id_{0};
};

}  // namespace esphome::granwin
