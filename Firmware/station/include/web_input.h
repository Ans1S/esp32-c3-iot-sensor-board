#pragma once

#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <cstring>
#include <string_view>

namespace station::webinput {

inline bool validText(std::string_view text, size_t minimum, size_t maximum) {
  return text.size() >= minimum && text.size() <= maximum &&
         text.find('\0') == std::string_view::npos;
}

constexpr char kSessionCookiePrefix[] = "wch_session=";

// Return a view into the request header. A stale cookie must not hide a later valid one.
inline std::string_view nextSessionToken(std::string_view& cookies) {
  constexpr std::string_view prefix = kSessionCookiePrefix;
  constexpr std::string_view whitespace = " \t\r\n\v\f";
  while (!cookies.empty()) {
    const auto end = cookies.find(';');
    auto field = cookies.substr(0, end);
    cookies.remove_prefix(end == cookies.npos ? cookies.size() : end + 1);
    const auto first = field.find_first_not_of(whitespace);
    if (first == field.npos) continue;
    field.remove_prefix(first);
    if (field.substr(0, prefix.size()) != prefix) continue;
    field.remove_suffix(field.size() - 1 - field.find_last_not_of(whitespace));
    field.remove_prefix(prefix.size());
    if (field.size() == 32) return field;
  }
  return {};
}

constexpr int hexDigit(unsigned char c) {
  const unsigned digit = unsigned(c) - '0';
  if (digit < 10) return static_cast<int>(digit);
  const unsigned letter = (c | 0x20U) - 'a';
  return letter < 6 ? static_cast<int>(letter + 10) : -1;
}

inline bool parseMac(std::string_view text, uint8_t output[6]) {
  if (!output || text.size() < 11 || text.size() > 17) return false;
  uint8_t parsed[6];
  for (size_t i = 0; i < 6; ++i) {
    if (text.empty()) return false;
    int value = hexDigit(text.front());
    if (value < 0) return false;
    text.remove_prefix(1);
    if (!text.empty() && text.front() != ':') {
      const int second = hexDigit(text.front());
      if (second < 0) return false;
      value = value * 16 + second;
      text.remove_prefix(1);
    }
    parsed[i] = static_cast<uint8_t>(value);
    if (i < 5) {
      if (text.empty() || text.front() != ':') return false;
      text.remove_prefix(1);
    }
  }
  if (!text.empty()) return false;
  std::memcpy(output, parsed, sizeof(parsed));
  return true;
}

// Both headers have already been lowercased by the caller.
inline bool matchesOrigin(std::string_view origin, std::string_view host) {
  const bool https = origin.substr(0, 8) == "https://";
  if (!https && origin.substr(0, 7) != "http://") return false;
  origin.remove_prefix(https ? 8 : 7);
  const std::string_view port = https ? ":443" : ":80";
  auto stripPort = [port](std::string_view value) {
    if (value.size() >= port.size() && value.substr(value.size() - port.size()) == port)
      value.remove_suffix(port.size());
    return value;
  };
  host = stripPort(host);
  return !host.empty() && host.find('\0') == std::string_view::npos && stripPort(origin) == host;
}

// Append unchanged runs in one call. The input must not alias the output.
template<class Output>
bool appendUrlEncoded(Output& output, const char* text, size_t length) {
  static constexpr char hex[] = "0123456789ABCDEF";
  size_t start = 0;
  for (size_t i = 0; i < length; ++i) {
    const uint8_t c = text[i];
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
        (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.' || c == '~') continue;
    if (i != start && !output.concat(text + start, i - start)) return false;
    const char escape[] = {'%', hex[c >> 4], hex[c & 15]};
    if (!output.concat(escape, sizeof(escape))) return false;
    start = i + 1;
  }
  return start == length || output.concat(text + start, length - start);
}

// Validate before narrowing HTTP form values to protocol fields. Arduino's
// toInt() accepts prefixes and cannot distinguish a missing value from zero.
inline bool unsignedDecimal(std::string_view text, uint32_t& output,
                            uint32_t minimum = 0,
                            uint32_t maximum = UINT32_MAX) {
  if (text.empty() || minimum > maximum) return false;
  const uint32_t maxDiv10 = maximum / 10U;
  const uint32_t maxMod10 = maximum - maxDiv10 * 10U;
  uint32_t value = 0;
  for (const char c : text) {
    const uint32_t digit =
        static_cast<uint32_t>(static_cast<unsigned char>(c) - static_cast<unsigned char>('0'));
    if (digit > 9U) return false;
    if (value > maxDiv10 || (value == maxDiv10 && digit > maxMod10)) return false;
    value = value * 10U + digit;
  }
  if (value < minimum) return false;
  output = value;
  return true;
}

inline bool unsignedDecimal(const char* text, uint32_t& output,
                            uint32_t minimum = 0, uint32_t maximum = UINT32_MAX) {
  return text && unsignedDecimal(std::string_view(text), output, minimum, maximum);
}

// Input is a terminated string. Check its logical length to reject embedded NULs.
inline bool finiteDecimal(const char* text, size_t length, float& output,
                          float minimum, float maximum) {
  if (!text || !*text) return false;
  // Accept the decimal syntax emitted by number inputs, including exponents,
  // while rejecting whitespace, partial values, hexadecimal, NaN and infinity.
  const char* cursor = text;
  if (*cursor == '-' || *cursor == '+') ++cursor;
  bool digits = false;
  while (*cursor >= '0' && *cursor <= '9') { digits = true; ++cursor; }
  if (*cursor == '.') {
    ++cursor;
    while (*cursor >= '0' && *cursor <= '9') { digits = true; ++cursor; }
  }
  if (!digits) return false;
  if (*cursor == 'e' || *cursor == 'E') {
    ++cursor;
    if (*cursor == '-' || *cursor == '+') ++cursor;
    const char* exponent = cursor;
    while (*cursor >= '0' && *cursor <= '9') ++cursor;
    if (cursor == exponent) return false;
  }
  if (*cursor || size_t(cursor - text) != length) return false;
  const float value = strtof(text, nullptr);
  if (!isfinite(value) || value < minimum || value > maximum) return false;
  output = value;
  return true;
}

}  // namespace station::webinput
