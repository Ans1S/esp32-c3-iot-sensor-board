#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <type_traits>

using std::isfinite;
template <typename T, typename U> auto min(T a, U b) { return a < b ? a : b; }
template <typename T, typename U> auto max(T a, U b) { return a > b ? a : b; }
template <typename T, typename U, typename V> auto constrain(T a, U b, V c) {
  return a < b ? b : a > c ? c : a;
}

class String {
 public:
  String(const char* value = "") : value_(value ? value : "") {}
  String(std::string value) : value_(std::move(value)) {}
  template <typename Number, typename = std::enable_if_t<std::is_arithmetic_v<Number>>>
  String(Number value) : value_(std::to_string(value)) {}
  friend String operator+(const String& left, const String& right) {
    return String(left.value_ + right.value_);
  }
  String substring(size_t start, size_t end = std::string::npos) const {
    return value_.substr(start, end == std::string::npos ? end : end - start);
  }
  void toCharArray(char* out, size_t capacity) const {
    std::snprintf(out, capacity, "%s", value_.c_str());
  }
  size_t length() const { return value_.size(); }
  const char* c_str() const { return value_.c_str(); }

 private:
  std::string value_;
};

struct SerialStub {
  template <typename... Args>
  void printf(const char*, Args...) {}
  void println(const char*) {}
};
inline SerialStub Serial;
inline std::atomic<uint32_t> testMillis{1000};
inline uint32_t millis() { return testMillis.load(std::memory_order_relaxed); }
inline void delay(uint32_t ms) { testMillis.fetch_add(ms, std::memory_order_relaxed); }
#ifdef _WIN32
#include <io.h>
inline int testHostFsync(int fd) { return _tell(fd) >= 0 ? 0 : -1; }
#endif
#define RTC_DATA_ATTR
