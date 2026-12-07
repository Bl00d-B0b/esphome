#include "esphome/core/log.h"
#include "granwin_switch.h"

namespace esphome::granwin {

ESPHOME_LOG_TAG(TAG, "granwin.switch");

void GranwinSwitch::register_listeners() {
  this->parent_->register_listener(this->switch_id_, [this](const GranwinDatapoint &datapoint) {
    ESP_LOGV(TAG, "MCU reported switch %u is: %s", this->switch_id_, ONOFF(datapoint.value_uint != 0));
    this->publish_state(datapoint.value_uint != 0);
  });
}

void GranwinSwitch::write_state(bool state) {
  ESP_LOGV(TAG, "Setting switch %u: %s", this->switch_id_, ONOFF(state));
  this->parent_->set_integer_datapoint_value(this->switch_id_, state);
  this->publish_state(state);
}

void GranwinSwitch::dump_child_config() {
  LOG_SWITCH("", "Granwin Switch", this);
  ESP_LOGCONFIG(TAG, "  Switch has datapoint ID %u", this->switch_id_);
}

}  // namespace esphome::granwin
