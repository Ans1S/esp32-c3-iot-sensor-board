#pragma once

#include <stdint.h>

namespace sensor {
// A reported transaction length does not guarantee every byte is readable.
// Never turn Stream::read() exhaustion into a valid 0xff sample.
template<class Bus>
bool readI2cBytes(Bus& bus, uint8_t* data, uint32_t count) {
  for (uint32_t i = 0; i < count; ++i) {
    const int value = bus.read();
    if (value < 0) return false;
    data[i] = static_cast<uint8_t>(value);
  }
  return true;
}

// Always release Wire with STOP, even if a register or payload byte was rejected.
template<class Bus>
bool finishI2cWrite(Bus& bus, bool complete, const uint8_t* data, uint32_t count) {
  for (uint32_t i = 0; complete && i < count; ++i) complete = bus.write(data[i]) == 1;
  return bus.endTransmission(true) == 0 && complete;
}

// Keep one shared transaction body across sensor driver translation units.
// A repeated start holds the ESP32 Wire lock until requestFrom.
template<auto& bus>
[[gnu::noinline]] bool readRegister8(uint8_t address, uint8_t reg, uint8_t* data, uint8_t count) {
  bus.beginTransmission(address);
  if (bus.write(reg) != 1) {
    bus.endTransmission(true);
    return false;
  }
  return bus.endTransmission(false) == 0 && bus.requestFrom(address, count) == count &&
         readI2cBytes(bus, data, count);
}

template<auto& bus>
[[gnu::noinline]] bool writeRegister8(uint8_t address, uint8_t reg, uint8_t value) {
  bus.beginTransmission(address);
  const bool complete = bus.write(reg) == 1 && bus.write(value) == 1;
  return bus.endTransmission(true) == 0 && complete;
}
}  // namespace sensor
