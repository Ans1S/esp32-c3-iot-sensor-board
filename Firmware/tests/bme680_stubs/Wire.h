#pragma once
#include <cstddef>
#include <cstdint>
class TwoWire {
 public:
  bool repeatedStart = false;
  void (*afterRegisterSelect)() = nullptr;
  unsigned failWriteAt = 0, writes = 0, stops = 0;
  void beginTransmission(uint8_t) { writes = 0; }
  size_t write(uint8_t) { return ++writes == failWriteAt ? 0 : 1; }
  int endTransmission(bool stop = true) {
    if (stop) ++stops;
    repeatedStart = !stop;
    if (!stop && afterRegisterSelect) afterRegisterSelect();
    return 0;
  }
  size_t requestFrom(uint8_t, size_t count) { repeatedStart = false; return count; }
  int available() { return 1; }
  int read() { return 0; }
};
inline TwoWire Wire;
