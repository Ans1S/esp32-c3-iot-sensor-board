#include "web_input.h"
#include "login_throttle.h"

#include <assert.h>
#include <stdio.h>
#include <string>

int main() {
  using station::webinput::validText;
  assert(validText("", 0, 32) && !validText("", 1, 32));
  assert(validText("abc", 1, 3) && !validText("abcd", 1, 3));
  assert(!validText(std::string_view("a\0b", 3), 1, 3));
  std::string_view cookies = "other=1; ;wch_session=bad; wch_session=01234567890123456789012345678901  ;"
                             "\twch_session=abcdefghijklmnopqrstuvwxyzABCDEF; other=2";
  assert(station::webinput::nextSessionToken(cookies) == "01234567890123456789012345678901");
  assert(station::webinput::nextSessionToken(cookies) == "abcdefghijklmnopqrstuvwxyzABCDEF");
  assert(station::webinput::nextSessionToken(cookies).empty() && cookies.empty());
  struct Output {
    std::string text;
    unsigned calls = 0, failAt = 0;
    bool concat(const char* bytes, size_t length) {
      if (++calls == failAt) return false;
      text.append(bytes, length);
      return true;
    }
  } output;
  const char input[] = "Az-09_.~ &=%\0\xc3\xa4Z";
  assert(station::webinput::appendUrlEncoded(output, input, sizeof(input) - 1));
  assert(output.text == "Az-09_.~%20%26%3D%25%00%C3%A4Z" && output.calls == 9);
  for (unsigned i = 1; i <= 9; ++i) {
    Output limited;
    limited.failAt = i;
    assert(!station::webinput::appendUrlEncoded(limited, input, sizeof(input) - 1));
    assert(limited.calls == i);
  }
  using station::webinput::unsignedDecimal;
  using station::webinput::finiteDecimal;
  uint32_t value = 42;
  assert(unsignedDecimal("0", value) && value == 0);
  assert(unsignedDecimal("4294967295", value) && value == UINT32_MAX);
  assert(unsignedDecimal("00008", value, 1, 8) && value == 8);
  const char* invalid[] = {nullptr, "", "-1", "+1", "1.0", "1foo", " 1",
                           "1 ", "4294967296", "999999999999999999999"};
  for (const auto* text : invalid) {
    value = 42;
    assert(!unsignedDecimal(text, value) && value == 42);
  }
  assert(!unsignedDecimal("0", value, 1, 8));
  assert(!unsignedDecimal(std::string_view("1\0x", 3), value) && value == 42);
  assert(!unsignedDecimal("257", value, 0, 8));
  assert(!unsignedDecimal("259", value, 0, 255));
  assert(!unsignedDecimal("1", value, 2, 1));

  float number = 42;
  assert(!finiteDecimal("3.3\0x", 5, number, 2, 5) && number == 42);
  assert(finiteDecimal("-0.466", 6, number, -10, 10) && number == -0.466F);
  assert(finiteDecimal("1e-1", 4, number, -10, 10) && number == 0.1F);
  assert(finiteDecimal(".5", 2, number, -10, 10) && number == 0.5F);
  const char* invalidFloats[] = {nullptr, "", "0.466bad", "NaN", "inf",
                                 "0x1p0", " 1", "1 ", "+", ".", "1e",
                                 "1e+", "1e999", "11"};
  for (const auto* text : invalidFloats) {
    number = 42;
    assert(!finiteDecimal(text, text ? std::strlen(text) : 0, number, -10, 10) && number == 42);
  }
  using station::webinput::matchesOrigin;
  assert(matchesOrigin("http://station:80", "station"));
  assert(matchesOrigin("https://station", "station:443"));
  assert(matchesOrigin("http://[::1]:8080", "[::1]:8080"));
  assert(!matchesOrigin("https://station:80", "station"));
  assert(!matchesOrigin("http://station", "station:443"));
  assert(!matchesOrigin("http://station.example", "station"));
  assert(!matchesOrigin("http://station/", "station"));
  assert(!matchesOrigin("http://:80", ":80"));
  assert(!matchesOrigin("ftp://station", "station"));
  assert(!matchesOrigin(std::string_view("http://station\0x", 16), "station"));
  station::LoginThrottle throttle;
  uint32_t retryAfter = 42;
  assert(!throttle.blocked(100, retryAfter) && retryAfter == 0);
  for (unsigned i = 0; i < 4; ++i) assert(!throttle.recordFailure(100+i, retryAfter));
  assert(throttle.recordFailure(104, retryAfter) && retryAfter == 30);
  for (uint32_t remaining = 30000; remaining; --remaining) {
    assert(throttle.blocked(30104 - remaining, retryAfter));
    assert(retryAfter == 1 + (remaining - 1) / 1000);
  }
  assert(!throttle.blocked(30104, retryAfter) && retryAfter == 0);
  for (unsigned i = 0; i < 5; ++i) throttle.recordFailure(40000+i, retryAfter);
  assert(!throttle.blocked(0x80010000ULL, retryAfter) && retryAfter == 0);
  // A current block still applies across the 32-bit millis boundary.
  for (unsigned i = 0; i < 5; ++i) throttle.recordFailure(0xfffffff0ULL+i, retryAfter);
  assert(throttle.blocked(0x100000010ULL, retryAfter));
  assert(!throttle.blocked(0x100010000ULL, retryAfter));
  // Many wraps and long quiet periods cannot resurrect a previous block.
  assert(!throttle.blocked(0x800000000ULL, retryAfter));
  puts("HTTP inputs and login throttling: bounded decimals, monotonic cooldowns and long uptime passed");
}
