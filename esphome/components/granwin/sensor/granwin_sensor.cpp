#include "esphome/core/log.h"
#include "granwin_sensor.h"
#include <cinttypes>

namespace esphome::granwin {

ESPHOME_LOG_TAG(TAG, "granwin.sensor");

void GranwinSensor::register_listeners() {
  this->parent_->register_listener(this->sensor_id_, [this](const GranwinDatapoint &datapoint) {
    if (!datapoint.is_integer()) {
      ESP_LOGW(TAG, "Reported type (0x%02X) is not a number!", datapoint.type);
      return;
    }
    ESP_LOGV(TAG, "MCU reported sensor %u is: %" PRIu32, datapoint.id, datapoint.value_uint);
    if (this->signed_) {
      this->publish_state(datapoint.value_signed());
    } else {
      this->publish_state(datapoint.value_uint);
    }
  });
}

void GranwinSensor::dump_child_config() {
  LOG_SENSOR("", "Granwin Sensor", this);
  ESP_LOGCONFIG(TAG, "  Sensor has datapoint ID %u", this->sensor_id_);
}

}  // namespace esphome::granwin
