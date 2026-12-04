#include "esphome/core/log.h"
#include "granwin_binary_sensor.h"
#include <cinttypes>

namespace esphome::granwin {

ESPHOME_LOG_TAG(TAG, "granwin.binary_sensor");

void GranwinBinarySensor::register_listeners() {
  this->parent_->register_listener(this->sensor_id_, [this](const GranwinDatapoint &datapoint) {
    const bool state = (datapoint.value_uint & this->bitmask_) != 0;
    ESP_LOGV(TAG, "MCU reported binary sensor %u is: %s", datapoint.id, ONOFF(state));
    this->publish_state(state);
  });
}

void GranwinBinarySensor::dump_child_config() {
  ESP_LOGCONFIG(TAG,
                "Granwin Binary Sensor:\n"
                "  Binary Sensor has datapoint ID %u\n"
                "  Bitmask: 0x%" PRIX32,
                this->sensor_id_, this->bitmask_);
}

}  // namespace esphome::granwin
