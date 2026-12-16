#pragma once
#include <array>
#include <cstddef>
#include <deque>
#include <vector>
#include <cstdint>
struct WireStub {
  unsigned readRequests = 0, pairedWrites = 0;
  bool ignoreGyro = false;
  size_t shortFifoRequest = 0;
  std::vector<uint8_t> fifoRequests;
  uint8_t registers[256]{};
  uint8_t address = 0, reg = 0;
  bool fail = false, stuckReset = false, shortRead = false, overrun = false;
  bool latchedOverrun = false;
  std::vector<uint8_t> tx;
  std::deque<uint8_t> rx;
  std::deque<std::array<uint8_t, 7>> fifo;
  void beginTransmission(uint8_t a) { address = a; tx.clear(); }
  size_t write(uint8_t value) { tx.push_back(value); return 1; }
  uint8_t endTransmission(bool = true) {
    if (fail || address != 0x6A) return 2;
    reg = tx[0];
    if (tx.size() == 3 && reg == 0x10 && (registers[0x12] & 4)) {
      ++pairedWrites;
      registers[0x10] = tx[1];
      if (!ignoreGyro) registers[0x11] = tx[2];
    }
    if (tx.size() == 2) registers[reg] = reg == 0x12 && tx[1] == 1 && !stuckReset ? 0 : tx[1];
    if (tx.size() == 2 && reg == 0x0A && tx[1] == 0) {
      fifo.clear(); overrun = latchedOverrun = false;
    }
    return 0;
  }
  uint8_t requestFrom(uint8_t, uint8_t n) {
    ++readRequests;
    rx.clear();
    if (shortRead) return 0;
    if (reg == 0x3A) {
      rx.push_back(fifo.size() & 255);
      rx.push_back((fifo.size() >> 8) | (overrun ? 0x40 : 0) | (latchedOverrun ? 8 : 0));
    } else if (reg == 0x78 && !fifo.empty()) {
      fifoRequests.push_back(n);
      const size_t bytes = fifoRequests.size() == shortFifoRequest ? n - 1 : n;
      // ST AN5272 section 4.7.1 specifies automatic wrap after each 7-byte word.
      while (rx.size() < bytes && !fifo.empty()) {
        for (auto b : fifo.front()) {
          if (rx.size() == bytes) break;
          rx.push_back(b);
        }
        fifo.pop_front();
      }
    } else for (uint8_t i = 0; i < n; ++i) rx.push_back(registers[reg + i]);
    return rx.size();
  }
  int read() { auto value = rx.front(); rx.pop_front(); return value; }
  void sample(uint8_t tag, int16_t x, int16_t y, int16_t z) {
    std::array<uint8_t, 7> data{}; data[0] = tag << 3;
    int16_t axes[] = {x, y, z};
    for (int a = 0; a < 3; ++a) {
      data[a * 2 + 1] = axes[a] & 255;
      data[a * 2 + 2] = uint16_t(axes[a]) >> 8;
    }
    fifo.push_back(data);
  }
};
inline WireStub Wire;
