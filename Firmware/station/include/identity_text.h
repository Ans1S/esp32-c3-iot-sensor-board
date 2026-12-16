#pragma once

#include <stddef.h>
#include <stdint.h>

namespace station {
inline void formatMacText(const uint8_t mac[6], char (&text)[18]) {
  static constexpr char digits[] = "0123456789ABCDEF";
  for (size_t i = 0; i < 6; ++i) {
    text[3 * i] = digits[mac[i] >> 4];
    text[3 * i + 1] = digits[mac[i] & 15];
    text[3 * i + 2] = i == 5 ? '\0' : ':';
  }
}

inline void formatSessionText(uint64_t session, char* text) {
  static constexpr char digits[] = "0123456789abcdef";
  uint32_t high = session >> 32;
  uint32_t low = static_cast<uint32_t>(session);
  for (unsigned i = 8; i; --i) {
    text[i - 1] = digits[high & 15];
    text[i + 7] = digits[low & 15];
    high >>= 4;
    low >>= 4;
  }
  text[16] = '\0';
}

inline void formatBuildPrefix(const uint8_t build[32], char (&text)[17]) {
  static constexpr char digits[] = "0123456789abcdef";
  for (size_t i = 0; i < 8; ++i) {
    text[2 * i] = digits[build[i] >> 4];
    text[2 * i + 1] = digits[build[i] & 15];
  }
  text[16] = '\0';
}
}  // namespace station
