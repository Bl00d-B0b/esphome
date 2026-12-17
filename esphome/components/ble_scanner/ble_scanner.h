#pragma once

#include <cinttypes>
#include <cstdio>
#include <ctime>
#include <span>

#include "esphome/core/helpers.h"
#include "esphome/core/string_ref.h"
#include "esphome/components/ble_device_base/ble_device.h"
#include "esphome/components/text_sensor/text_sensor.h"

// No platform #ifdef: ble_device_base provides the BLE types on every platform,
// and this component is only compiled when configured — which requires a BLE
// hub — so it builds on any platform with a BLEHub tracker without a per-chip
// guard.
namespace esphome::ble_scanner {

// Longest name in an advertisement (MAX_ADV_NAME_LEN in ble_device_base)
static constexpr size_t MAX_NAME_LEN = 29;

// Copy value into buf with each byte that is not valid UTF-8 replaced by U+FFFD (3 bytes).
// Prod copy of esphome#24473, which fixes this in json_escape_into_buffer().
StringRef replace_invalid_utf8(std::span<char> buf, StringRef value);

class BLEScanner final : public text_sensor::TextSensor, public ble_device_base::ESPBTDeviceListener {
 public:
  bool parse_device(const ble_device_base::ESPBTDevice &device) override {
    char addr_buf[MAC_ADDRESS_PRETTY_BUFFER_SIZE];
    // The API client drops the connection on invalid UTF-8
    char name[MAX_NAME_LEN * 3 + 1];
    const StringRef valid_name = replace_invalid_utf8(name, device.get_name());
    // Escape special characters in the device name for valid JSON. Control characters stay in the \u00XX form this
    // sensor has always published. One escape short of the worst case: the state stays within 255 characters and no
    // multi-byte character is cut.
    char escaped_name[(MAX_NAME_LEN - 1) * JSON_ESCAPE_MAX_EXPANSION + 1];
    json_escape_into_buffer(escaped_name, valid_name, /*short_control_escapes=*/false);

    char buf[256];
    snprintf(buf, sizeof(buf), "{\"timestamp\":%" PRId64 ",\"address\":\"%s\",\"rssi\":%d,\"name\":\"%s\"}",
             static_cast<int64_t>(::time(nullptr)), device.address_str_to(addr_buf), device.get_rssi(), escaped_name);
    this->publish_state(buf);
    return true;
  }
  void dump_child_config() override;
};

}  // namespace esphome::ble_scanner
