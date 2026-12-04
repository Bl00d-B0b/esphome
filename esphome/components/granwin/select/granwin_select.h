#pragma once

#include <vector>

#include "esphome/components/granwin/granwin.h"
#include "esphome/components/select/select.h"

namespace esphome::granwin {

/// Maps each option to a datapoint value. The state follows the MCU's report, not the command.
class GranwinSelect final : public select::Select {
 public:
  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }
  void set_datapoint_id(uint8_t datapoint_id) { this->datapoint_id_ = datapoint_id; }
  void set_select_mappings(std::vector<uint32_t> mappings) { this->mappings_ = std::move(mappings); }
  void register_listeners() {
    this->parent_->register_listener(this->datapoint_id_, [this](const GranwinDatapoint &datapoint) {
      for (size_t i = 0; i < this->mappings_.size(); i++) {
        if (this->mappings_[i] == datapoint.value) {
          this->publish_state(i);
          return;
        }
      }
    });
  }

 protected:
  void control(size_t index) override {
    if (index < this->mappings_.size())
      this->parent_->set_datapoint_value(this->datapoint_id_, this->mappings_[index]);
  }

  Granwin *parent_{nullptr};
  std::vector<uint32_t> mappings_;
  uint8_t datapoint_id_{0};
};

}  // namespace esphome::granwin
