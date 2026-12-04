#include "esphome/core/entity_base.h"
#include "esphome/core/log.h"
#include "granwin_text_sensor.h"
#include <cinttypes>

namespace esphome::granwin {

ESPHOME_LOG_TAG(TAG, "granwin.text_sensor");

void GranwinTextSensor::register_listeners() {
  this->parent_->register_listener(this->sensor_id_, [this](const GranwinDatapoint &datapoint) {
    switch (datapoint.type) {
      case DATAPOINT_TYPE_STRING:
        ESP_LOGD(TAG, "MCU reported text sensor %u is: %s", datapoint.id, datapoint.value_string.c_str());
        this->publish_state(datapoint.value_string);
        break;
      case DATAPOINT_TYPE_RAW: {
        char hex_buf[MAX_STATE_LEN + 1];
        const char *formatted =
            format_hex_pretty_to(hex_buf, sizeof(hex_buf), datapoint.value_raw.data(), datapoint.value_raw.size());
        ESP_LOGD(TAG, "MCU reported text sensor %u is: %s", datapoint.id, formatted);
        this->publish_state(formatted);
        break;
      }
      default: {
        char buf[11];  // uint32_t max is 10 digits + null
        buf_append_printf(buf, sizeof(buf), 0, "%" PRIu32, datapoint.value_uint);
        ESP_LOGD(TAG, "MCU reported text sensor %u is: %s", datapoint.id, buf);
        this->publish_state(buf);
        break;
      }
    }
  });
}

void GranwinTextSensor::dump_child_config() {
  ESP_LOGCONFIG(TAG,
                "Granwin Text Sensor:\n"
                "  Text Sensor has datapoint ID %u",
                this->sensor_id_);
}

}  // namespace esphome::granwin
