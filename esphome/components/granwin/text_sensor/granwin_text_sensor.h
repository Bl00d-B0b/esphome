#pragma once

#include <cinttypes>
#include <cstdio>

#include "esphome/components/granwin/granwin.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/helpers.h"

namespace esphome::granwin {

/// A string datapoint as text, a raw one as hex digits, an integer one as a decimal number.
class GranwinTextSensor final : public text_sensor::TextSensor {
 public:
  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }
  void set_datapoint_id(uint8_t datapoint_id) { this->datapoint_id_ = datapoint_id; }
  void register_listeners() {
    this->parent_->register_listener(this->datapoint_id_, [this](const GranwinDatapoint &datapoint) {
      if (datapoint.is_string()) {
        this->publish_state(reinterpret_cast<const char *>(datapoint.raw.data()), datapoint.raw.size());
      } else if (datapoint.is_raw()) {
        // A frame holds at most 250 value bytes
        char hex[format_hex_size(250)];
        format_hex_to(hex, datapoint.raw.data(), datapoint.raw.size());
        this->publish_state(hex);
      } else {
        char number[11];
        snprintf(number, sizeof(number), "%" PRIu32, datapoint.value);
        this->publish_state(number);
      }
    });
  }

 protected:
  Granwin *parent_{nullptr};
  uint8_t datapoint_id_{0};
};

}  // namespace esphome::granwin
