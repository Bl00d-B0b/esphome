#include "esphome/core/log.h"
#include "granwin_number.h"
#include <cinttypes>
#include <cmath>

namespace esphome::granwin {

ESPHOME_LOG_TAG(TAG, "granwin.number");

void GranwinNumber::register_listeners() {
  this->parent_->register_listener(this->number_id_, [this](const GranwinDatapoint &datapoint) {
    if (!datapoint.is_integer()) {
      ESP_LOGW(TAG, "Reported type (0x%02X) is not a number!", datapoint.type);
      return;
    }
    ESP_LOGV(TAG, "MCU reported number %u is: %" PRIu32, datapoint.id, datapoint.value_uint);
    if (this->signed_) {
      this->publish_state(datapoint.value_signed() / this->multiply_by_);
    } else {
      this->publish_state(datapoint.value_uint / this->multiply_by_);
    }
  });
}

void GranwinNumber::control(float value) {
  ESP_LOGV(TAG, "Setting number %u: %f", this->number_id_, value);
  // a negative value goes out as two's complement in the datapoint's size
  auto raw = static_cast<int32_t>(std::lround(value * this->multiply_by_));
  this->parent_->set_integer_datapoint_value(this->number_id_, static_cast<uint32_t>(raw));
  this->publish_state(value);
}

void GranwinNumber::dump_child_config() {
  LOG_NUMBER("", "Granwin Number", this);
  ESP_LOGCONFIG(TAG, "  Number has datapoint ID %u", this->number_id_);
}

}  // namespace esphome::granwin
