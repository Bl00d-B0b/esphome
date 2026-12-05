#include "esphome/core/log.h"
#include "granwin_select.h"
#include <algorithm>
#include <cinttypes>

namespace esphome::granwin {

ESPHOME_LOG_TAG(TAG, "granwin.select");

void GranwinSelect::register_listeners() {
  this->parent_->register_listener(this->select_id_, [this](const GranwinDatapoint &datapoint) {
    if (!datapoint.is_integer()) {
      ESP_LOGW(TAG, "Select %u got a report of unexpected type 0x%02X", this->select_id_, datapoint.type);
      return;
    }
    ESP_LOGV(TAG, "MCU reported select %u value %" PRIu32, this->select_id_, datapoint.value_uint);
    const auto &mappings = this->mappings_;
    const auto *it = std::find(mappings.begin(), mappings.end(), datapoint.value_uint);
    if (it == mappings.end()) {
      ESP_LOGW(TAG, "Invalid value %" PRIu32, datapoint.value_uint);
      return;
    }
    size_t mapping_idx = std::distance(mappings.begin(), it);
    this->publish_state(mapping_idx);
  });
}

void GranwinSelect::control(size_t index) {
  if (this->optimistic_)
    this->publish_state(index);

  uint8_t mapping = this->mappings_[index];
  ESP_LOGV(TAG, "Setting %u datapoint value to %u:%s", this->select_id_, mapping, this->option_at(index));
  this->parent_->set_integer_datapoint_value(this->select_id_, mapping);
}

void GranwinSelect::dump_child_config() {
  LOG_SELECT("", "Granwin Select", this);
  ESP_LOGCONFIG(TAG,
                "  Select has datapoint ID %u\n"
                "  Options are:",
                this->select_id_);
  const auto &options = this->traits.get_options();
  for (size_t i = 0; i < options.size(); i++) {
    ESP_LOGCONFIG(TAG, "    %i: %s", this->mappings_[i], options.at(i));
  }
}

}  // namespace esphome::granwin
