#include "granwin.h"
#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/util.h"
#include <cstdlib>
#include <cstring>

#ifdef USE_NETWORK
#include "esphome/components/network/util.h"
#endif

#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif

#ifdef USE_CAPTIVE_PORTAL
#include "esphome/components/captive_portal/captive_portal.h"
#endif

namespace esphome::granwin {

ESPHOME_LOG_TAG(TAG, "granwin");

static constexpr uint32_t PRODUCT_QUERY_INTERVAL_ID = 0;
static constexpr uint32_t WIFI_STATUS_INTERVAL_ID = 1;
// The module's stock firmware asks every 200 ms without limit; this stops after a minute
static constexpr uint32_t PRODUCT_QUERY_INTERVAL = 200;
static constexpr uint16_t MAX_PRODUCT_QUERIES = 300;
static constexpr uint32_t RECEIVE_TIMEOUT = 300;
static constexpr uint8_t FRAME_END = 0xFE;

static bool network_is_connected() {
#ifdef USE_NETWORK
  return network::is_connected();
#else
  return false;
#endif
}

// Size in bytes of an integer datapoint type, 0 for any other type
static size_t integer_size(uint8_t type) {
  const size_t size = type & 0x0F;
  const bool known = type <= 0x18 || (type >= 0x21 && type <= 0x28) || (type >= 0x41 && type <= 0x48) || type == 0x51;
  return known && size >= 1 && size <= 4 ? size : 0;
}

void Granwin::setup() {
  // As the module's stock firmware does from boot: ask for the product id until the MCU answers
  this->set_interval(PRODUCT_QUERY_INTERVAL_ID, PRODUCT_QUERY_INTERVAL, [this] {
    this->send_command_(GranwinCommandType::PRODUCT_QUERY, nullptr, 0);
    if (++this->product_queries_ == MAX_PRODUCT_QUERIES) {
      ESP_LOGW(TAG, "MCU did not answer the product query");
      this->cancel_interval(PRODUCT_QUERY_INTERVAL_ID);
    }
  });
  this->set_interval(WIFI_STATUS_INTERVAL_ID, 1000, [this] {
    this->send_wifi_status_();
#ifdef USE_GRANWIN_MCU_WATCHDOG
    this->check_mcu_watchdog_();
#endif
  });
}

void Granwin::loop() {
  auto handler = [this](const uint8_t *frame, size_t len) { return this->handle_frame_(frame, len); };
  this->read_frames(this->reader_, handler, App.get_loop_component_start_time(), this->last_rx_char_timestamp_,
                    RECEIVE_TIMEOUT);
}

void Granwin::dump_config() {
  ESP_LOGCONFIG(TAG, "Granwin:");
  this->dump_datapoints_();
  if (this->product_received_) {
    ESP_LOGCONFIG(TAG, "  Product: 0x%04X", this->product_id_);
  }
#ifdef USE_GRANWIN_MCU_WATCHDOG
  ESP_LOGCONFIG(TAG, "  MCU Watchdog: reboot after %" PRIu32 " s without a frame", this->watchdog_timeout_ / 1000);
#endif
#ifdef USE_GRANWIN_DUMP_PUBLISHER
  if (this->dump_publisher_ != nullptr)
    this->dump_publisher_();
#endif
}

// Integer types: the low nibble is the value size in bytes
static const LogString *datapoint_type_name(uint8_t type) {
  if (type == 0x01)
    return LOG_STR("bool");
  switch (type >> 4) {
    case 0x0:
    case 0x1:
    case 0x2:
      return LOG_STR("int");
    case 0x4:
      return LOG_STR("bitmask");
    case 0x5:
      return LOG_STR("enum");
    default:
      return LOG_STR("unknown");
  }
}

void Granwin::dump_datapoints_() {
  for (auto &info : this->datapoints_) {
    if (info.type == DATAPOINT_TYPE_RAW) {
      char hex_buf[format_hex_pretty_size(MAX_DATAPOINT_LOG_BYTES)];
      ESP_LOGCONFIG(TAG, "  Datapoint %u: raw (value: %s)", info.id,
                    format_hex_pretty_to(hex_buf, info.value_raw.data(), info.value_raw.size()));
    } else if (info.type == DATAPOINT_TYPE_STRING) {
      ESP_LOGCONFIG(TAG, "  Datapoint %u: string value (value: %s)", info.id, info.value_string.c_str());
    } else {
      ESP_LOGCONFIG(TAG, "  Datapoint %u: %s, size %u (0x%02X) (value: %" PRIu32 ")", info.id,
                    LOG_STR_ARG(datapoint_type_name(info.type)), (unsigned) (info.type & 0x0F), info.type,
                    info.value_uint);
    }
  }
}

bool Granwin::handle_frame_(const uint8_t *frame, size_t len) {
  // Before the end byte: sum of all bytes before it, header included, modulo 256
  const uint8_t rx_checksum = frame[len - 2];
  const uint8_t calc_checksum = sum_bytes(frame, len - 2);
  if (rx_checksum != calc_checksum || frame[len - 1] != FRAME_END) {
    ESP_LOGW(TAG, "Granwin Received invalid message checksum %02X!=%02X", rx_checksum, calc_checksum);
    return false;
  }
  const uint8_t command = frame[2];
  const uint8_t *message_data = frame + GranwinLength::PAYLOAD_AT;
  const size_t length = len - GranwinLength::PAYLOAD_AT - 2;
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
  char hex_buf[format_hex_pretty_size(MAX_DATAPOINT_LOG_BYTES)];
  ESP_LOGV(TAG, "Received Granwin: CMD=0x%02X DATA=[%s]", command, format_hex_pretty_to(hex_buf, message_data, length));
#endif
#ifdef USE_GRANWIN_MCU_WATCHDOG
  this->last_frame_timestamp_ = millis();
  this->watchdog_queried_ = false;
#endif
  this->handle_command_(command, message_data, length);
  return true;
}

void Granwin::handle_command_(uint8_t command, const uint8_t *buffer, size_t len) {
  switch (static_cast<GranwinCommandType>(command)) {
    case GranwinCommandType::DATAPOINT_REPORT: {
      // Acknowledged twice, as the module's stock firmware does: received, then handled
      uint8_t ack = 0x01;
      this->send_command_(GranwinCommandType::DATAPOINT_REPORT, &ack, 1);
      ack = 0x02;
      this->send_command_(GranwinCommandType::DATAPOINT_REPORT, &ack, 1);
      this->handle_datapoints_(buffer, len);
      break;
    }
    case GranwinCommandType::DATAPOINT_QUERY:
      this->handle_datapoints_(buffer, len);
      break;
    case GranwinCommandType::DATAPOINT_DELIVER:
      // No data = accepted; the EC25 answers 01 for a set whose type differs from the reported one
      if (len > 0 && buffer[0] != 0) {
        ESP_LOGW(TAG, "MCU rejected the datapoint command (code %u)", buffer[0]);
      } else {
        ESP_LOGV(TAG, "MCU acknowledged the datapoint command");
      }
      break;
    case GranwinCommandType::WIFI_STATE:
      this->send_wifi_status_(true);
      break;
    case GranwinCommandType::LOCAL_TIME_QUERY:
      this->send_local_time_();
      break;
    case GranwinCommandType::PRODUCT_QUERY:
      if (len >= 2) {
        this->product_id_ = encode_uint16(buffer[0], buffer[1]);
        this->product_received_ = true;
        this->cancel_interval(PRODUCT_QUERY_INTERVAL_ID);
        ESP_LOGD(TAG, "Product: 0x%04X", this->product_id_);
      }
      break;
    case GranwinCommandType::MODULE_RESTART: {
      // Byte for byte the reply of the module's stock firmware: one data byte although the length is 0
      static constexpr uint8_t REPLY[] = {0xAA, 0x55, 0x04, 0x00, 0x00, 0x03, FRAME_END};
      ESP_LOGW(TAG, "MCU requested a restart, rebooting");
      this->write_array(REPLY, sizeof(REPLY));
      (void) this->flush();
      App.safe_reboot();
      break;
    }
    case GranwinCommandType::WIFI_RESET: {
      uint8_t ok = 0x01;
      ESP_LOGW(TAG, "MCU requested a network reset");
      this->send_command_(GranwinCommandType::WIFI_RESET, &ok, 1);
      this->reset_callback_.call();
      break;
    }
    default:
      ESP_LOGE(TAG, "Invalid command (0x%02X) received", command);
  }
}

void Granwin::handle_datapoints_(const uint8_t *buffer, size_t len) {
  // Datapoint count, then per datapoint: id, type, value. A raw or string value has two length bytes first
  if (len == 0)
    return;
  uint8_t count = buffer[0];
  buffer++;
  len--;
  while (count-- != 0) {
    if (len < 2)
      return;
    GranwinDatapoint datapoint{};
    datapoint.id = buffer[0];
    datapoint.type = buffer[1];
    buffer += 2;
    len -= 2;
    if (datapoint.is_integer()) {
      datapoint.len = integer_size(datapoint.type);
      if (datapoint.len == 0 || datapoint.len > len) {
        ESP_LOGW(TAG, "Datapoint %u has an invalid type 0x%02X or is cut off", datapoint.id, datapoint.type);
        return;
      }
      for (size_t i = 0; i < datapoint.len; i++)
        datapoint.value_uint = (datapoint.value_uint << 8) | buffer[i];
      ESP_LOGD(TAG, "Datapoint %u update to %" PRIu32, datapoint.id, datapoint.value_uint);
    } else {
      if (len < 2 || encode_uint16(buffer[0], buffer[1]) > len - 2) {
        ESP_LOGW(TAG, "Datapoint %u is cut off", datapoint.id);
        return;
      }
      datapoint.len = buffer[1];
      buffer += 2;
      len -= 2;
      if (datapoint.type == DATAPOINT_TYPE_STRING) {
        datapoint.value_string.assign(reinterpret_cast<const char *>(buffer), datapoint.len);
        ESP_LOGD(TAG, "Datapoint %u update to %s", datapoint.id, datapoint.value_string.c_str());
      } else {
        datapoint.value_raw.assign(buffer, buffer + datapoint.len);
        char hex_buf[format_hex_pretty_size(MAX_DATAPOINT_LOG_BYTES)];
        ESP_LOGD(TAG, "Datapoint %u update to %s", datapoint.id, format_hex_pretty_to(hex_buf, buffer, datapoint.len));
      }
    }
    buffer += datapoint.len;
    len -= datapoint.len;
    this->handle_datapoint_(datapoint);
  }
}

void Granwin::handle_datapoint_(const GranwinDatapoint &datapoint) {
  // drop update if datapoint is in ignore_mcu_datapoint_update list
  for (auto i : this->ignore_mcu_update_on_datapoints_) {
    if (datapoint.id == i) {
      ESP_LOGV(TAG, "Datapoint %u found in ignore_mcu_update_on_datapoints list, dropping MCU update", datapoint.id);
      return;
    }
  }

  // Update internal datapoints
  bool found = false;
  for (auto &other : this->datapoints_) {
    if (other.id == datapoint.id) {
      other = datapoint;
      found = true;
    }
  }
  if (!found) {
    this->datapoints_.push_back(datapoint);
  }

  // Run through listeners
  for (auto &listener : this->listeners_) {
    if (listener.datapoint_id == datapoint.id)
      listener.on_datapoint.call(datapoint);
  }
}

void Granwin::send_command_(GranwinCommandType command, const uint8_t *payload, size_t len) {
  // AA 55, command, payload length, payload, checksum, FE
  uint8_t frame[MAX_FRAME_SIZE] = {0xAA, 0x55, static_cast<uint8_t>(command), static_cast<uint8_t>(len)};
  if (len != 0)
    memcpy(frame + 4, payload, len);
  frame[len + 4] = sum_bytes(frame, len + 4);
  frame[len + 5] = FRAME_END;
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
  char hex_buf[format_hex_pretty_size(MAX_DATAPOINT_LOG_BYTES)];
  ESP_LOGV(TAG, "Sending Granwin: CMD=0x%02X DATA=[%s]", static_cast<uint8_t>(command),
           format_hex_pretty_to(hex_buf, frame + 4, len));
#endif
  this->write_array(frame, len + 6);
}

void Granwin::send_datapoint_command_(uint8_t datapoint_id, uint8_t datapoint_type, const uint8_t *data, size_t len) {
  // One datapoint: count, id, type, then for a raw or string value two length bytes
  uint8_t buffer[255] = {1, datapoint_id, datapoint_type};
  size_t pos = 3;
  if (integer_size(datapoint_type) == 0) {
    buffer[pos++] = 0;
    buffer[pos++] = len;
  }
  if (len > sizeof(buffer) - pos) {
    ESP_LOGE(TAG, "Value of datapoint %u is too long", datapoint_id);
    return;
  }
  memcpy(buffer + pos, data, len);
  this->send_command_(GranwinCommandType::DATAPOINT_DELIVER, buffer, pos + len);
}

void Granwin::send_datapoint_query_() {
  // Count, then the ids: the MCU reports only the datapoints it is asked for
  uint8_t buffer[255];
  size_t len = 1;
  for (const auto &listener : this->listeners_) {
    if (len < sizeof(buffer) && memchr(buffer + 1, listener.datapoint_id, len - 1) == nullptr)
      buffer[len++] = listener.datapoint_id;
  }
  if (len == 1)
    return;
  buffer[0] = len - 1;
  this->send_command_(GranwinCommandType::DATAPOINT_QUERY, buffer, len);
}

void Granwin::set_integer_datapoint_value(uint8_t datapoint_id, uint32_t value) {
  ESP_LOGD(TAG, "Setting datapoint %u to %" PRIu32, datapoint_id, value);
  const GranwinDatapoint *datapoint = this->get_datapoint_(datapoint_id);
  if (datapoint == nullptr) {
    // The type gives the size of the value, so the MCU has to report first
    ESP_LOGW(TAG, "Setting unknown datapoint %u", datapoint_id);
    this->send_datapoint_query_();
    return;
  }
  if (!datapoint->is_integer()) {
    ESP_LOGE(TAG, "Attempt to set datapoint %u with incorrect type", datapoint_id);
    return;
  }
  if (datapoint->value_uint == value) {
    ESP_LOGV(TAG, "Not sending unchanged value");
    return;
  }
  uint8_t data[4];
  for (size_t i = 0; i < datapoint->len; i++)
    data[i] = value >> (8 * (datapoint->len - 1 - i));
  this->send_datapoint_command_(datapoint_id, datapoint->type, data, datapoint->len);
}

void Granwin::set_raw_datapoint_value(uint8_t datapoint_id, const std::vector<uint8_t> &value) {
  char hex_buf[format_hex_pretty_size(MAX_DATAPOINT_LOG_BYTES)];
  ESP_LOGD(TAG, "Setting datapoint %u to %s", datapoint_id, format_hex_pretty_to(hex_buf, value.data(), value.size()));
  const GranwinDatapoint *datapoint = this->get_datapoint_(datapoint_id);
  if (datapoint == nullptr) {
    ESP_LOGW(TAG, "Setting unknown datapoint %u", datapoint_id);
  } else if (datapoint->type != DATAPOINT_TYPE_RAW) {
    ESP_LOGE(TAG, "Attempt to set datapoint %u with incorrect type", datapoint_id);
    return;
  } else if (datapoint->value_raw == value) {
    ESP_LOGV(TAG, "Not sending unchanged value");
    return;
  }
  this->send_datapoint_command_(datapoint_id, DATAPOINT_TYPE_RAW, value.data(), value.size());
}

void Granwin::set_string_datapoint_value(uint8_t datapoint_id, const std::string &value) {
  ESP_LOGD(TAG, "Setting datapoint %u to %s", datapoint_id, value.c_str());
  const GranwinDatapoint *datapoint = this->get_datapoint_(datapoint_id);
  if (datapoint == nullptr) {
    ESP_LOGW(TAG, "Setting unknown datapoint %u", datapoint_id);
  } else if (datapoint->type != DATAPOINT_TYPE_STRING) {
    ESP_LOGE(TAG, "Attempt to set datapoint %u with incorrect type", datapoint_id);
    return;
  } else if (datapoint->value_string == value) {
    ESP_LOGV(TAG, "Not sending unchanged value");
    return;
  }
  this->send_datapoint_command_(datapoint_id, DATAPOINT_TYPE_STRING, reinterpret_cast<const uint8_t *>(value.data()),
                                value.size());
}

void Granwin::set_string_datapoint_value(uint8_t datapoint_id, const char *value) {
  this->set_string_datapoint_value(datapoint_id, std::string(value));
}

const GranwinDatapoint *Granwin::get_datapoint_(uint8_t datapoint_id) const {
  for (const auto &datapoint : this->datapoints_) {
    if (datapoint.id == datapoint_id)
      return &datapoint;
  }
  return nullptr;
}

void Granwin::register_listener_(uint8_t datapoint_id, Callback<void(const GranwinDatapoint &)> func) {
  this->listeners_.push_back(GranwinDatapointListener{
      .datapoint_id = datapoint_id,
      .on_datapoint = func,
  });

  // Run through existing datapoints
  for (auto &datapoint : this->datapoints_) {
    if (datapoint.id == datapoint_id)
      func.call(datapoint);
  }
}

uint8_t Granwin::get_wifi_status_code_() {
  // 1: not connected, 2: connected, 3: not provisioned, 4: connected to "the cloud"
  uint8_t status = 0x01;

  if (network_is_connected()) {
    status = remote_is_connected() ? 0x04 : 0x02;
  } else {
#ifdef USE_CAPTIVE_PORTAL
    if (captive_portal::global_captive_portal != nullptr && captive_portal::global_captive_portal->is_active()) {
      status = 0x03;
    }
#endif
  };

  return status;
}

int8_t Granwin::get_wifi_rssi_() {
#ifdef USE_WIFI
  if (wifi::global_wifi_component != nullptr)
    return wifi::global_wifi_component->wifi_rssi();
#endif

  return 0;
}

void Granwin::send_wifi_status_(bool force) {
  uint8_t status = this->get_wifi_status_code_();

  if (status == this->wifi_status_ && !force) {
    return;
  }

  ESP_LOGD(TAG, "Sending WiFi Status");
  const bool was_connected = this->wifi_status_ == 0x02 || this->wifi_status_ == 0x04;
  this->wifi_status_ = status;
  // Status, 1 for a signal strength of 0 dBm or more, the strength without its sign
  const int8_t rssi = this->get_wifi_rssi_();
  const uint8_t payload[] = {status, static_cast<uint8_t>(rssi >= 0 ? 1 : 0), static_cast<uint8_t>(abs(rssi))};
  this->send_command_(GranwinCommandType::WIFI_STATE, payload, sizeof(payload));
  // The entities get the state of the MCU once the module is connected
  if (!was_connected && (status == 0x02 || status == 0x04))
    this->send_datapoint_query_();
}

void Granwin::send_local_time_() {
#ifdef USE_TIME
  if (this->time_id_ != nullptr) {
    ESPTime now = this->time_id_->now();
    if (now.is_valid()) {
      ESP_LOGD(TAG, "Sending local time");
      // Granwin days start from Sunday as 0, esphome uses Sunday as day 1
      const uint8_t payload[] = {static_cast<uint8_t>(now.year >> 8),
                                 static_cast<uint8_t>(now.year),
                                 now.month,
                                 now.day_of_month,
                                 static_cast<uint8_t>(now.day_of_week - 1),
                                 now.hour,
                                 now.minute,
                                 now.second};
      this->send_command_(GranwinCommandType::LOCAL_TIME_QUERY, payload, sizeof(payload));
      return;
    }
  }
#endif
  ESP_LOGW(TAG, "LOCAL_TIME_QUERY is not answered: no valid time, check time_id");
}

#ifdef USE_GRANWIN_MCU_WATCHDOG
void Granwin::check_mcu_watchdog_() {
  // The MCU has no heartbeat; an idle one reports about once a minute
  const uint32_t silent = millis() - this->last_frame_timestamp_;
  // halfway to the timeout: a working MCU answers a query
  if (!this->watchdog_queried_ && silent >= this->watchdog_timeout_ / 2) {
    this->watchdog_queried_ = true;
    this->send_datapoint_query_();
  }
  if (silent < this->watchdog_timeout_)
    return;
  ESP_LOGE(TAG, "MCU sent no frame for %" PRIu32 " s, rebooting", silent / 1000);
  App.safe_reboot();
}
#endif

}  // namespace esphome::granwin
