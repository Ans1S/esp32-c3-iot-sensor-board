#pragma once
#include <array>
#include <deque>
#include <vector>
#include <cstdint>
struct PrecisionWire {
  uint8_t address = 0, reg = 0, present = 0x48;
  bool fail = false, shortRead = false, stuckReset = false;
  uint8_t partialFifoBytes = 0;
  uint8_t ignoredRegister = 0xff;
  unsigned fifoReadCalls = 0, shortFifoAt = 0;
  unsigned opticalMetadataReads = 0;
  std::vector<uint8_t> fifoRequests;
  uint16_t words[256]{};
  uint8_t registers[256]{};
  std::vector<uint8_t> tx;
  std::deque<uint8_t> rx;
  std::deque<std::array<uint8_t,6>> fifo;
  PrecisionWire() { words[15] = 0x117; registers[255] = 0x15; }
  void beginTransmission(uint8_t a) { address = a; tx.clear(); }
  unsigned failWriteAt = 0, stops = 0, requests = 0;
  size_t write(uint8_t b) {
    if (failWriteAt == tx.size() + 1) return 0;
    tx.push_back(b);
    return 1;
  }
  int endTransmission(bool stop = true) {
    if (stop) ++stops;
    if (tx.empty()) return 0;
    if (fail || address != present) return 2;
    reg = tx[0];
    if (present != 0x57) {
      if (tx.size() == 3) words[reg] = (tx[1] << 8) | tx[2];
      if (tx.size() == 2) registers[reg] = tx[1];
    } else {
      for (size_t i = 1; i < tx.size(); ++i) {
        const uint8_t r = reg + i - 1;
        if (r == ignoredRegister) continue;
        registers[r] = r == 9 && tx[i] == 0x40 && !stuckReset ? 0 : tx[i];
        if (r == 6) fifo.clear();
      }
    }
    return 0;
  }
  int requestFrom(uint8_t, uint8_t n) {
    ++requests;
    rx.clear(); if (shortRead) return 0;
    if (present == 0x57 && (reg == 0 || reg == 4)) ++opticalMetadataReads;
    if (present >= 0x48 && present <= 0x4B) {
      rx.push_back(words[reg] >> 8); rx.push_back(words[reg] & 255);
      if (reg == 1 || reg == 0) words[1] &= ~0x2000;
    } else if (reg == 0 && n == 7) {
      for (uint8_t i = 0; i < 4; ++i) rx.push_back(registers[i]);
      registers[0] = registers[1] = 0;
      rx.push_back(fifo.size() & 31); rx.push_back(registers[5]); rx.push_back(0);
    } else if (reg == 4 && n == 3) {
      rx.push_back(fifo.size() & 31); rx.push_back(registers[5]); rx.push_back(0);
    } else if (reg == 7 && !fifo.empty()) {
      ++fifoReadCalls; fifoRequests.push_back(n);
      const unsigned limit = shortFifoAt == fifoReadCalls ? n - 1 :
          partialFifoBytes && partialFifoBytes < n ? partialFifoBytes : n;
      // The FIFO data register stays at 0x07 across complete red/IR frames.
      // A short transfer deliberately leaves an uncertain consumed boundary.
      while (rx.size() < limit && !fifo.empty()) {
        const auto frame = fifo.front(); fifo.pop_front();
        for (size_t i = 0; i < frame.size() && rx.size() < limit; ++i) rx.push_back(frame[i]);
      }
    } else {
      for (int i=0;i<n;++i) rx.push_back(registers[reg+i]);
      if (reg == 0) registers[0] = 0;
    }
    return rx.size();
  }
  int read() { int b=rx.front(); rx.pop_front(); return b; }
  void sample(uint32_t red, uint32_t infrared) {
    std::array<uint8_t,6> b{};
    for (int i=0;i<2;++i) {
      const uint32_t value = i == 0 ? red : infrared;
      b[i*3]=value>>16; b[i*3+1]=value>>8; b[i*3+2]=value;
    }
    fifo.push_back(b);
    if (fifo.size() == 32) registers[0] |= 0x80;
  }
  void sample(uint32_t value) { sample(value, value); }
};
inline PrecisionWire Wire;
