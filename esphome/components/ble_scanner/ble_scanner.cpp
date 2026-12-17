#include "ble_scanner.h"
#include "esphome/core/log.h"

#include <cstring>

namespace esphome::ble_scanner {

ESPHOME_LOG_TAG(TAG, "ble_scanner");

// Length of the well-formed multi-byte UTF-8 sequence at data, or 0 if there is none.
static size_t utf8_multibyte_length(const char *data, size_t remaining) {
  const auto lead = static_cast<uint8_t>(data[0]);
  if (lead < 0xC2 || lead > 0xF4)
    return 0;
  const size_t length = lead < 0xE0 ? 2 : (lead < 0xF0 ? 3 : 4);
  if (remaining < length)
    return 0;
  for (size_t i = 1; i < length; i++) {
    if ((static_cast<uint8_t>(data[i]) & 0xC0) != 0x80)
      return 0;
  }
  const auto second = static_cast<uint8_t>(data[1]);
  if ((lead == 0xE0 && second < 0xA0) || (lead == 0xED && second > 0x9F) || (lead == 0xF0 && second < 0x90) ||
      (lead == 0xF4 && second > 0x8F))
    return 0;
  return length;
}

StringRef replace_invalid_utf8(std::span<char> buf, StringRef value) {
  static constexpr char REPLACEMENT[] = {'\xEF', '\xBF', '\xBD'};  // U+FFFD
  const size_t limit = buf.size() - 1;
  const char *data = value.c_str();
  const size_t size = value.size();
  size_t pos = 0;
  size_t i = 0;
  while (i < size) {
    const char *src = data + i;
    size_t length = 1;
    size_t consumed = 1;
    if (static_cast<uint8_t>(data[i]) >= 0x80) {
      length = consumed = utf8_multibyte_length(data + i, size - i);
      if (length == 0) {
        src = REPLACEMENT;
        length = sizeof(REPLACEMENT);
        consumed = 1;
      }
    }
    if (pos + length > limit)
      break;
    memcpy(&buf[pos], src, length);
    pos += length;
    i += consumed;
  }
  buf[pos] = '\0';
  return StringRef(buf.data(), pos);
}

void BLEScanner::dump_child_config() { LOG_TEXT_SENSOR("", "BLE Scanner", this); }

}  // namespace esphome::ble_scanner
