#pragma once

#include <array>
#include <string>
#include <vector>

#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"

#ifdef USE_TIME
#include "esphome/components/time/real_time_clock.h"
#endif

namespace esphome::granwin {

/// One MCU property. The low nibble of the type is the value size in bytes (1-4), sent big-endian.
struct GranwinDatapoint {
  uint8_t id;
  uint8_t type;
  uint32_t value;
  /// Bytes of a string (type 0xBF) or raw (type 0xAF) datapoint, empty for the integer types.
  std::vector<uint8_t> raw;

  bool is_string() const { return this->type == 0xBF; }
  bool is_raw() const { return this->type == 0xAF; }
  std::string value_string() const { return std::string(this->raw.begin(), this->raw.end()); }
};

struct GranwinDatapointListener {
  uint8_t datapoint_id;
  Callback<void(const GranwinDatapoint &)> on_datapoint;
};

class Granwin : public Component, public uart::UARTDevice {
 public:
  void loop() override;
  void dump_config() override;

#ifdef USE_TIME
  void set_time_id(time::RealTimeClock *time_id) { this->time_id_ = time_id; }
#endif
  /// Warn, and reboot if asked, when the MCU sends no frame for timeout_ms. It reports about once a minute.
  void set_mcu_watchdog(uint32_t timeout_ms, bool reboot) {
    this->mcu_watchdog_timeout_ = timeout_ms;
    this->mcu_watchdog_reboot_ = reboot;
  }
#ifdef USE_UART_TX_BREAK
  /// On a watchdog timeout hold TX low for reset_time_ms instead of rebooting; reboot after three in a row.
  void set_mcu_watchdog_reset(uint32_t reset_time_ms) { this->mcu_watchdog_reset_time_ = reset_time_ms; }
#endif
  /// Call func for every report or query response of the datapoint, and at once if its value is known.
  template<typename F> void register_listener(uint8_t datapoint_id, F &&func) {
    this->register_listener_(datapoint_id, Callback<void(const GranwinDatapoint &)>::create(std::forward<F>(func)));
  }
  /// Send a new value, with the type the MCU reported for the datapoint.
  void set_datapoint_value(uint8_t datapoint_id, uint32_t value);
  /// Send a new value with an explicit type, for a datapoint the MCU has not reported yet.
  void set_datapoint_value(uint8_t datapoint_id, uint8_t type, uint32_t value);
  /// Send a string datapoint (type 0xBF), at most 250 bytes.
  void set_datapoint_string(uint8_t datapoint_id, const std::string &value);
  /// Send a raw datapoint (type 0xAF), at most 250 bytes.
  void set_datapoint_raw(uint8_t datapoint_id, const std::vector<uint8_t> &value);
  /// Call func when the MCU asks the module to forget its network settings (command 0x08).
  template<typename F> void add_on_reset_callback(F &&func) { this->reset_callbacks_.add(std::forward<F>(func)); }
  /// Ask the MCU for the current value of every datapoint that has a listener.
  void query_datapoints();
  /// Product id the MCU answered to command 0x10, 0 until it answers.
  uint16_t get_product_id() const { return this->product_id_; }

 protected:
  void register_listener_(uint8_t datapoint_id, Callback<void(const GranwinDatapoint &)> func);
  const GranwinDatapoint *get_datapoint_(uint8_t datapoint_id) const;
  void handle_frame_(const uint8_t *frame, size_t len);
  void handle_datapoints_(const uint8_t *data, size_t len);
  void send_frame_(uint8_t cmd, const uint8_t *data, size_t len);
  void send_datapoint_bytes_(uint8_t datapoint_id, uint8_t type, const uint8_t *value, size_t len);
  uint8_t get_network_state_() const;
  void send_network_status_();
  void send_date_();
  void check_mcu_watchdog_(uint32_t now);

  std::vector<GranwinDatapointListener> listeners_;
  std::vector<GranwinDatapoint> datapoints_;
  CallbackManager<void()> reset_callbacks_;
  std::array<uint8_t, 262> rx_buf_{};
  size_t rx_len_{0};
  uint32_t last_network_check_{0};
  uint32_t last_frame_{0};
  uint32_t mcu_watchdog_timeout_{0};
  uint32_t last_product_id_request_{0};
#ifdef USE_UART_TX_BREAK
  uint32_t mcu_watchdog_reset_time_{0};
  uint32_t tx_break_start_{0};
  bool tx_break_active_{false};
#endif
  uint8_t mcu_resets_{0};
  uint16_t product_id_requests_{0};
  uint16_t product_id_{0};
  uint8_t network_state_{0};
  bool mcu_watchdog_reboot_{false};
  bool mcu_watchdog_queried_{false};
  bool mcu_silent_{false};
#ifdef USE_TIME
  time::RealTimeClock *time_id_{nullptr};
#endif
};

}  // namespace esphome::granwin
