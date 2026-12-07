#pragma once

#include <cinttypes>
#include <string>
#include <vector>

#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/frame_reader.h"
#include "esphome/core/helpers.h"

#ifdef USE_TIME
#include "esphome/components/time/real_time_clock.h"
#include "esphome/core/time.h"
#endif

namespace esphome::granwin {

// Max bytes to log for datapoint values (larger values are truncated)
static constexpr size_t MAX_DATAPOINT_LOG_BYTES = 16;

// Header, command, payload length, 255 byte payload, checksum, end byte
static constexpr size_t MAX_FRAME_SIZE = 261;

// 55 AA, command, payload length, payload, checksum, FE
using GranwinLength = PayloadLengthU8<LengthField{.offset = 3, .trailer = 2}>;
using GranwinFrame = FrameFormat<FrameHeader<0x55, 0xAA>, GranwinLength>;

enum class GranwinCommandType : uint8_t {
  MODULE_RESTART = 0x04,
  WIFI_STATE = 0x05,
  WIFI_RESET = 0x08,
  LOCAL_TIME_QUERY = 0x09,
  PRODUCT_QUERY = 0x10,
  DATAPOINT_DELIVER = 0x80,
  DATAPOINT_REPORT = 0x81,
  DATAPOINT_QUERY = 0x82,
};

// Datapoint type on the wire. Every other type is an unsigned integer, the low nibble its size in bytes (1 to 4):
// 0x01 boolean, 0x1x and 0x2x integer, 0x4x bitmask, 0x51 enum
static constexpr uint8_t DATAPOINT_TYPE_RAW = 0xAF;     // variable length
static constexpr uint8_t DATAPOINT_TYPE_STRING = 0xBF;  // variable length

struct GranwinDatapoint {
  uint8_t id;
  uint8_t type;
  size_t len;
  uint32_t value_uint;
  std::string value_string;
  std::vector<uint8_t> value_raw;

  bool is_integer() const { return this->type != DATAPOINT_TYPE_RAW && this->type != DATAPOINT_TYPE_STRING; }
  /// The value sign-extended from its size in bytes; the stock module never sign-extends.
  int32_t value_signed() const {
    uint8_t bits = (this->type & 0x0F) * 8;
    if (bits == 0 || bits >= 32)
      return static_cast<int32_t>(this->value_uint);
    uint32_t sign = 1u << (bits - 1);
    return static_cast<int32_t>((this->value_uint ^ sign) - sign);
  }
};

struct GranwinDatapointListener {
  uint8_t datapoint_id;
  Callback<void(const GranwinDatapoint &)> on_datapoint;
};

/// Granwin MCU controller connected over UART.
class Granwin final : public Component, public uart::UARTDevice {
 public:
  float get_setup_priority() const override { return setup_priority::LATE; }
  void setup() override;
  void loop() override;
  /// Prints its own block first, then each child entity's dump
  void dump_config() override;
#ifdef USE_GRANWIN_DUMP_PUBLISHER
  HUB_PUBLISHER(dump)
#endif
#ifdef USE_TIME
  void set_time_id(time::RealTimeClock *time_id) { this->time_id_ = time_id; }
#endif
#ifdef USE_GRANWIN_MCU_WATCHDOG
  void set_mcu_watchdog(uint32_t timeout_ms) { this->watchdog_timeout_ = timeout_ms; }
#endif
  template<typename F> void register_listener(uint8_t datapoint_id, F &&func) {
    this->register_listener_(datapoint_id, Callback<void(const GranwinDatapoint &)>::create(std::forward<F>(func)));
  }
  /// Sent with the type the MCU reported for the datapoint, so not before its first report.
  void set_integer_datapoint_value(uint8_t datapoint_id, uint32_t value);
  void set_raw_datapoint_value(uint8_t datapoint_id, const std::vector<uint8_t> &value);
  void set_string_datapoint_value(uint8_t datapoint_id, const std::string &value);
  void set_string_datapoint_value(uint8_t datapoint_id, const char *value);
  void add_ignore_mcu_update_on_datapoints(uint8_t ignore_mcu_update_on_datapoints) {
    this->ignore_mcu_update_on_datapoints_.push_back(ignore_mcu_update_on_datapoints);
  }
  /// Called when the MCU asks the module to forget its network settings.
  template<typename F> void add_on_reset_callback(F &&callback) {
    this->reset_callback_.add(std::forward<F>(callback));
  }
  /// Product id from the MCU's answer to the product query, 0 until it answers.
  uint16_t get_product_id() const { return this->product_id_; }

 protected:
  void register_listener_(uint8_t datapoint_id, Callback<void(const GranwinDatapoint &)> func);
  /// Returns false for a frame that fails the checksum
  bool handle_frame_(const uint8_t *frame, size_t len);
  void handle_command_(uint8_t command, const uint8_t *buffer, size_t len);
  void handle_datapoints_(const uint8_t *buffer, size_t len);
  /// Store a datapoint received from the MCU and notify listeners.
  void handle_datapoint_(const GranwinDatapoint &datapoint);
  const GranwinDatapoint *get_datapoint_(uint8_t datapoint_id) const;
  void dump_datapoints_();
  void send_command_(GranwinCommandType command, const uint8_t *payload, size_t len);
  void send_datapoint_command_(uint8_t datapoint_id, uint8_t datapoint_type, const uint8_t *data, size_t len);
  void send_datapoint_query_();
  void send_wifi_status_(bool force = false);
  uint8_t get_wifi_status_code_();
  int8_t get_wifi_rssi_();
  void send_local_time_();
#ifdef USE_GRANWIN_MCU_WATCHDOG
  void check_mcu_watchdog_();
  uint32_t watchdog_timeout_{0};
  uint32_t last_frame_timestamp_{0};
  bool watchdog_queried_{false};
#endif
#ifdef USE_TIME
  time::RealTimeClock *time_id_{nullptr};
#endif
  uint32_t last_rx_char_timestamp_{0};
  uint16_t product_id_{0};
  uint16_t product_queries_{0};
  uint8_t wifi_status_ = -1;
  bool product_received_{false};
  std::vector<GranwinDatapointListener> listeners_;
  std::vector<GranwinDatapoint> datapoints_;
  std::vector<uint8_t> ignore_mcu_update_on_datapoints_{};
  CallbackManager<void()> reset_callback_{};
  LengthFrameReader<MAX_FRAME_SIZE, GranwinFrame> reader_;
};

}  // namespace esphome::granwin
