#include "granwin.h"

#include <cinttypes>
#include <cstdlib>
#include <cstring>

#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include "esphome/core/util.h"

#ifdef USE_CAPTIVE_PORTAL
#include "esphome/components/captive_portal/captive_portal.h"
#endif
#ifdef USE_NETWORK
#include "esphome/components/network/util.h"
#endif
#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif

namespace esphome::granwin {

ESPHOME_LOG_TAG(TAG, "granwin");

// Frame: HDR CMD LEN DATA[LEN] SUM FE. SUM is the 8-bit sum of all bytes before it.
static constexpr uint8_t TX_HEADER_0 = 0xAA;
static constexpr uint8_t TX_HEADER_1 = 0x55;
static constexpr uint8_t RX_HEADER_0 = 0x55;
static constexpr uint8_t RX_HEADER_1 = 0xAA;
static constexpr uint8_t FRAME_END = 0xFE;
static constexpr size_t FRAME_OVERHEAD = 6;

static constexpr uint8_t CMD_RESTORE = 0x04;
static constexpr uint8_t CMD_NETWORK_STATUS = 0x05;
static constexpr uint8_t CMD_RESET = 0x08;
static constexpr uint8_t CMD_DATE = 0x09;
static constexpr uint8_t CMD_PRODUCT_ID = 0x10;
static constexpr uint8_t CMD_PROPERTY_SET = 0x80;
static constexpr uint8_t CMD_PROPERTY_REPORT = 0x81;
static constexpr uint8_t CMD_PROPERTY_QUERY = 0x82;

// Report acknowledgement, sent twice as by the module's stock firmware: received, then handled.
static constexpr uint8_t ACK_RECEIVED = 0x01;
static constexpr uint8_t ACK_OK = 0x02;
static constexpr uint32_t ACK_GAP_MS = 20;

// Network states; 0 is the state before the first connection
static constexpr uint8_t NETWORK_LOST = 1;
static constexpr uint8_t NETWORK_CONNECTED = 2;
static constexpr uint8_t NETWORK_NOT_PROVISIONED = 3;
static constexpr uint8_t NETWORK_ONLINE = 4;
static constexpr uint32_t NETWORK_CHECK_INTERVAL_MS = 1000;

// The stock firmware asks without limit; this stops after a minute
static constexpr uint32_t PRODUCT_ID_REQUEST_INTERVAL_MS = 200;
static constexpr uint16_t PRODUCT_ID_MAX_REQUESTS = 300;

#ifdef USE_UART_TX_BREAK
// action: reset reboots the module when this many resets in a row brought no frame
static constexpr uint8_t MAX_UNANSWERED_RESETS = 3;
#endif

static constexpr uint8_t TYPE_STRING = 0xBF;
static constexpr uint8_t TYPE_RAW = 0xAF;

// Frames longer than this are logged truncated
static constexpr size_t LOG_MAX_BYTES = 64;

// Integer types; the low nibble is the value size in bytes
static bool is_integer_type(uint8_t type) {
  uint8_t size = type & 0x0F;
  return size >= 1 && size <= 4 &&
         (type <= 0x18 || (type >= 0x21 && type <= 0x28) || (type >= 0x41 && type <= 0x48) || type == 0x51);
}

void Granwin::loop() {
  uint8_t byte;
  while (this->available() && this->read_byte(&byte)) {
    if (this->rx_len_ == this->rx_buf_.size())
      this->rx_len_ = 0;
    this->rx_buf_[this->rx_len_++] = byte;
  }

  size_t start = 0;
  while (this->rx_len_ - start >= 2) {
    const uint8_t *frame = this->rx_buf_.data() + start;
    size_t avail = this->rx_len_ - start;
    if (frame[0] != RX_HEADER_0 || frame[1] != RX_HEADER_1) {
      start++;
      continue;
    }
    if (avail < 4)
      break;
    size_t len = frame[3] + FRAME_OVERHEAD;
    if (avail < len)
      break;
    uint8_t sum = 0;
    for (size_t i = 0; i < len - 2; i++)
      sum += frame[i];
    if (frame[len - 1] != FRAME_END || frame[len - 2] != sum) {
      char hex[format_hex_pretty_size(LOG_MAX_BYTES)];
      ESP_LOGW(TAG, "Invalid frame: %s", format_hex_pretty_to(hex, frame, len, ' '));
      start++;
      continue;
    }
    this->handle_frame_(frame, len);
    start += len;
    this->last_frame_ = App.get_loop_component_start_time();
    this->mcu_watchdog_queried_ = false;
    this->mcu_resets_ = 0;
    if (this->mcu_silent_) {
      this->mcu_silent_ = false;
      this->status_clear_warning();
      ESP_LOGI(TAG, "MCU is responding again");
    }
  }
  if (start > 0) {
    this->rx_len_ -= start;
    std::memmove(this->rx_buf_.data(), this->rx_buf_.data() + start, this->rx_len_);
  }

  uint32_t now = App.get_loop_component_start_time();
#ifdef USE_UART_TX_BREAK
  if (this->tx_break_active_) {
    if (now - this->tx_break_start_ < this->mcu_watchdog_reset_time_)
      return;
    this->tx_break_active_ = false;
    this->parent_->set_tx_break(false);
    // Start over as after boot
    this->product_id_requests_ = 0;
    this->network_state_ = 0;
  }
#endif
  // As the stock firmware does from boot: ask for the product id until the MCU answers
  if (this->product_id_requests_ < PRODUCT_ID_MAX_REQUESTS &&
      now - this->last_product_id_request_ >= PRODUCT_ID_REQUEST_INTERVAL_MS) {
    this->last_product_id_request_ = now;
    this->product_id_requests_++;
    uint8_t none = 0;
    this->send_frame_(CMD_PRODUCT_ID, &none, 0);
    if (this->product_id_requests_ == PRODUCT_ID_MAX_REQUESTS) {
      ESP_LOGW(TAG, "MCU did not answer the product id request");
    }
  }
  if (now - this->last_network_check_ < NETWORK_CHECK_INTERVAL_MS)
    return;
  this->last_network_check_ = now;
  this->check_mcu_watchdog_(now);
  uint8_t state = this->get_network_state_();
  if (state == this->network_state_)
    return;
  bool was_up = this->network_state_ == NETWORK_CONNECTED || this->network_state_ == NETWORK_ONLINE;
  this->network_state_ = state;
  this->send_network_status_();
  if (!was_up && (state == NETWORK_CONNECTED || state == NETWORK_ONLINE))
    this->query_datapoints();
}

uint8_t Granwin::get_network_state_() const {
#ifdef USE_CAPTIVE_PORTAL
  if (captive_portal::global_captive_portal != nullptr && captive_portal::global_captive_portal->is_active())
    return NETWORK_NOT_PROVISIONED;
#endif
#ifdef USE_NETWORK
  if (!network::is_connected())
    return this->network_state_ == 0 ? 0 : NETWORK_LOST;
#endif
#if defined(USE_API) || defined(USE_MQTT)
  if (!remote_is_connected())
    return NETWORK_CONNECTED;
#endif
  return NETWORK_ONLINE;
}

void Granwin::check_mcu_watchdog_(uint32_t now) {
  if (this->mcu_watchdog_timeout_ == 0)
    return;
  uint32_t silent = now - this->last_frame_;
  // Halfway to the timeout, ask once: a healthy MCU answers a query
  if (!this->mcu_watchdog_queried_ && silent >= this->mcu_watchdog_timeout_ / 2) {
    this->mcu_watchdog_queried_ = true;
    ESP_LOGD(TAG, "No frame from the MCU for %" PRIu32 " s, querying", silent / 1000);
    this->query_datapoints();
  }
  if (silent < this->mcu_watchdog_timeout_)
    return;
  if (!this->mcu_silent_) {
    this->mcu_silent_ = true;
    ESP_LOGE(TAG, "No frame from the MCU for %" PRIu32 " s", silent / 1000);
    this->status_set_warning(LOG_STR("MCU not responding"));
  }
#ifdef USE_UART_TX_BREAK
  if (this->mcu_watchdog_reset_time_ != 0) {
    // Hold TX low to restart the MCU's UART, then wait a full timeout for a frame
    if (this->mcu_resets_ < MAX_UNANSWERED_RESETS && this->parent_->set_tx_break(true)) {
      this->mcu_resets_++;
      this->tx_break_active_ = true;
      this->tx_break_start_ = now;
      this->last_frame_ = now;
      this->mcu_watchdog_queried_ = false;
      ESP_LOGW(TAG, "Resetting the MCU link (%u of %u)", this->mcu_resets_, MAX_UNANSWERED_RESETS);
      return;
    }
    ESP_LOGE(TAG, "Resets did not help, rebooting");
    App.safe_reboot();
    return;
  }
#endif
  if (this->mcu_watchdog_reboot_) {
    this->mcu_watchdog_reboot_ = false;
    ESP_LOGE(TAG, "Rebooting");
    App.safe_reboot();
  }
}

void Granwin::dump_config() {
  ESP_LOGCONFIG(TAG, "Granwin:");
  if (this->product_id_ != 0) {
    ESP_LOGCONFIG(TAG, "  Product id: 0x%04X", this->product_id_);
  }
  if (this->mcu_watchdog_timeout_ != 0) {
    const LogString *action = this->mcu_watchdog_reboot_ ? LOG_STR("reboot") : LOG_STR("warning");
#ifdef USE_UART_TX_BREAK
    if (this->mcu_watchdog_reset_time_ != 0)
      action = LOG_STR("reset");
#endif
    ESP_LOGCONFIG(TAG, "  MCU watchdog: %s after %" PRIu32 " s without a frame", LOG_STR_ARG(action),
                  this->mcu_watchdog_timeout_ / 1000);
  }
#ifdef USE_UART_TX_BREAK
  if (this->mcu_watchdog_reset_time_ != 0) {
    ESP_LOGCONFIG(TAG, "  Reset time: %" PRIu32 " ms", this->mcu_watchdog_reset_time_);
  }
#endif
  for (const auto &datapoint : this->datapoints_) {
    if (datapoint.is_string() || datapoint.is_raw()) {
      ESP_LOGCONFIG(TAG, "  Datapoint %u: type 0x%02X, %u bytes", datapoint.id, datapoint.type,
                    (unsigned) datapoint.raw.size());
    } else {
      ESP_LOGCONFIG(TAG, "  Datapoint %u: type 0x%02X, value %" PRIu32, datapoint.id, datapoint.type, datapoint.value);
    }
  }
}

void Granwin::register_listener_(uint8_t datapoint_id, Callback<void(const GranwinDatapoint &)> func) {
  this->listeners_.push_back(GranwinDatapointListener{
      .datapoint_id = datapoint_id,
      .on_datapoint = func,
  });
  const GranwinDatapoint *datapoint = this->get_datapoint_(datapoint_id);
  if (datapoint != nullptr)
    func.call(*datapoint);
}

const GranwinDatapoint *Granwin::get_datapoint_(uint8_t datapoint_id) const {
  for (const auto &datapoint : this->datapoints_) {
    if (datapoint.id == datapoint_id)
      return &datapoint;
  }
  return nullptr;
}

void Granwin::handle_frame_(const uint8_t *frame, size_t len) {
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
  char hex[format_hex_pretty_size(LOG_MAX_BYTES)];
  ESP_LOGV(TAG, "<<< %s", format_hex_pretty_to(hex, frame, len, ' '));
#endif
  uint8_t cmd = frame[2];
  const uint8_t *data = frame + 4;
  size_t data_len = frame[3];
  switch (cmd) {
    case CMD_PROPERTY_REPORT: {
      uint8_t ack = ACK_RECEIVED;
      this->send_frame_(CMD_PROPERTY_REPORT, &ack, 1);
      // The stock firmware sends the second ack after the first one in a separate burst
      this->set_timeout("report_ack", ACK_GAP_MS, [this]() {
        uint8_t ok = ACK_OK;
        this->send_frame_(CMD_PROPERTY_REPORT, &ok, 1);
      });
      this->handle_datapoints_(data, data_len);
      break;
    }
    case CMD_PROPERTY_QUERY:
      this->handle_datapoints_(data, data_len);
      break;
    case CMD_PROPERTY_SET:
      ESP_LOGV(TAG, "Set acknowledged");
      break;
    case CMD_NETWORK_STATUS:
      this->send_network_status_();
      break;
    case CMD_DATE:
      this->send_date_();
      break;
    case CMD_PRODUCT_ID:
      if (data_len >= 2) {
        this->product_id_ = encode_uint16(data[0], data[1]);
        this->product_id_requests_ = PRODUCT_ID_MAX_REQUESTS;
        ESP_LOGD(TAG, "Product id 0x%04X", this->product_id_);
      }
      break;
    case CMD_RESTORE: {
      // Reply byte for byte as the stock firmware: one data byte although LEN is 0
      static constexpr uint8_t REPLY[] = {TX_HEADER_0, TX_HEADER_1, CMD_RESTORE, 0x00, 0x00, 0x03, FRAME_END};
      ESP_LOGW(TAG, "MCU asked for a restart");
      this->write_array(REPLY, sizeof(REPLY));
      (void) this->flush();
      App.safe_reboot();
      break;
    }
    case CMD_RESET: {
      uint8_t ok = 1;
      ESP_LOGW(TAG, "MCU asked for a network reset");
      this->send_frame_(CMD_RESET, &ok, 1);
      this->reset_callbacks_.call();
      break;
    }
    default:
      ESP_LOGD(TAG, "Unhandled command 0x%02X, %u bytes", cmd, (unsigned) data_len);
      break;
  }
}

void Granwin::handle_datapoints_(const uint8_t *data, size_t len) {
  if (len == 0)
    return;
  size_t pos = 1;
  for (uint8_t i = 0; i < data[0]; i++) {
    if (pos + 2 > len)
      break;
    GranwinDatapoint datapoint{.id = data[pos], .type = data[pos + 1], .value = 0, .raw = {}};
    pos += 2;
    if (datapoint.type == TYPE_STRING || datapoint.type == TYPE_RAW) {
      // Two length bytes; a frame holds less than 256, so the first is 0
      if (pos + 2 > len || pos + 2 + encode_uint16(data[pos], data[pos + 1]) > len) {
        ESP_LOGW(TAG, "Datapoint %u: truncated", datapoint.id);
        break;
      }
      size_t size = data[pos + 1];
      pos += 2;
      datapoint.raw.assign(data + pos, data + pos + size);
      pos += size;
      ESP_LOGV(TAG, "Datapoint %u update, %u bytes", datapoint.id, (unsigned) size);
    } else {
      size_t size = datapoint.type & 0x0F;
      if (!is_integer_type(datapoint.type) || pos + size > len) {
        ESP_LOGW(TAG, "Datapoint %u: invalid type 0x%02X", datapoint.id, datapoint.type);
        break;
      }
      for (size_t b = 0; b < size; b++)
        datapoint.value = (datapoint.value << 8) | data[pos + b];
      pos += size;
      ESP_LOGV(TAG, "Datapoint %u update to %" PRIu32, datapoint.id, datapoint.value);
    }

    bool found = false;
    for (auto &other : this->datapoints_) {
      if (other.id == datapoint.id) {
        other = datapoint;
        found = true;
        break;
      }
    }
    if (!found)
      this->datapoints_.push_back(datapoint);

    for (auto &listener : this->listeners_) {
      if (listener.datapoint_id == datapoint.id)
        listener.on_datapoint.call(datapoint);
    }
  }
}

void Granwin::set_datapoint_value(uint8_t datapoint_id, uint32_t value) {
  const GranwinDatapoint *datapoint = this->get_datapoint_(datapoint_id);
  if (datapoint == nullptr) {
    ESP_LOGW(TAG, "Datapoint %u: not reported yet, cannot set", datapoint_id);
    this->query_datapoints();
    return;
  }
  this->set_datapoint_value(datapoint_id, datapoint->type, value);
}

void Granwin::set_datapoint_value(uint8_t datapoint_id, uint8_t type, uint32_t value) {
  if (!is_integer_type(type)) {
    ESP_LOGW(TAG, "Datapoint %u: cannot set type 0x%02X", datapoint_id, type);
    return;
  }
  uint8_t data[7] = {1, datapoint_id, type};
  size_t size = type & 0x0F;
  for (size_t b = 0; b < size; b++)
    data[3 + b] = value >> (8 * (size - 1 - b));
  ESP_LOGD(TAG, "Setting datapoint %u to %" PRIu32, datapoint_id, value);
  this->send_frame_(CMD_PROPERTY_SET, data, 3 + size);
}

void Granwin::set_datapoint_string(uint8_t datapoint_id, const std::string &value) {
  ESP_LOGD(TAG, "Setting datapoint %u to '%s'", datapoint_id, value.c_str());
  this->send_datapoint_bytes_(datapoint_id, TYPE_STRING, reinterpret_cast<const uint8_t *>(value.data()), value.size());
}

void Granwin::set_datapoint_raw(uint8_t datapoint_id, const std::vector<uint8_t> &value) {
  ESP_LOGD(TAG, "Setting datapoint %u, %u raw bytes", datapoint_id, (unsigned) value.size());
  this->send_datapoint_bytes_(datapoint_id, TYPE_RAW, value.data(), value.size());
}

void Granwin::send_datapoint_bytes_(uint8_t datapoint_id, uint8_t type, const uint8_t *value, size_t len) {
  // Count, id, type and two length bytes come before the value
  uint8_t data[255] = {1, datapoint_id, type, 0, static_cast<uint8_t>(len)};
  if (len > sizeof(data) - 5) {
    ESP_LOGW(TAG, "Datapoint %u: %u bytes do not fit in a frame", datapoint_id, (unsigned) len);
    return;
  }
  std::memcpy(data + 5, value, len);
  this->send_frame_(CMD_PROPERTY_SET, data, 5 + len);
}

void Granwin::query_datapoints() {
  if (this->listeners_.empty())
    return;
  uint8_t data[256];
  size_t len = 1;
  for (const auto &listener : this->listeners_) {
    if (len < sizeof(data) && std::memchr(data + 1, listener.datapoint_id, len - 1) == nullptr)
      data[len++] = listener.datapoint_id;
  }
  data[0] = len - 1;
  this->send_frame_(CMD_PROPERTY_QUERY, data, len);
}

void Granwin::send_frame_(uint8_t cmd, const uint8_t *data, size_t len) {
#ifdef USE_UART_TX_BREAK
  if (this->tx_break_active_)
    return;
#endif
  uint8_t frame[255 + FRAME_OVERHEAD];
  frame[0] = TX_HEADER_0;
  frame[1] = TX_HEADER_1;
  frame[2] = cmd;
  frame[3] = len;
  std::memcpy(frame + 4, data, len);
  uint8_t sum = 0;
  for (size_t i = 0; i < len + 4; i++)
    sum += frame[i];
  frame[len + 4] = sum;
  frame[len + 5] = FRAME_END;
  this->write_array(frame, len + FRAME_OVERHEAD);
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
  char hex[format_hex_pretty_size(LOG_MAX_BYTES)];
  ESP_LOGV(TAG, ">>> %s", format_hex_pretty_to(hex, frame, len + FRAME_OVERHEAD, ' '));
#endif
}

void Granwin::send_network_status_() {
  // State, then 1 if the RSSI is >= 0 (else 0), then |RSSI|
  int rssi = 0;
#ifdef USE_WIFI
  if (this->network_state_ != 0 && wifi::global_wifi_component != nullptr)
    rssi = wifi::global_wifi_component->wifi_rssi();
#endif
  uint8_t data[3] = {this->network_state_, static_cast<uint8_t>(rssi >= 0 ? 1 : 0),
                     static_cast<uint8_t>(std::abs(rssi))};
  this->send_frame_(CMD_NETWORK_STATUS, data, sizeof(data));
}

void Granwin::send_date_() {
#ifdef USE_TIME
  if (this->time_id_ != nullptr) {
    ESPTime now = this->time_id_->now();
    if (now.is_valid()) {
      // Year (big-endian), month, day, weekday (0 = Sunday), hour, minute, second
      uint8_t data[8] = {static_cast<uint8_t>(now.year >> 8),
                         static_cast<uint8_t>(now.year),
                         now.month,
                         now.day_of_month,
                         static_cast<uint8_t>(now.day_of_week - 1),
                         now.hour,
                         now.minute,
                         now.second};
      this->send_frame_(CMD_DATE, data, sizeof(data));
      return;
    }
  }
#endif
  ESP_LOGW(TAG, "Date requested, but no valid time");
}

}  // namespace esphome::granwin
