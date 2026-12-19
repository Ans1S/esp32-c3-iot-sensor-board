#include "lsm6dsox_driver.h"
#include "i2c_bytes.h"
#ifdef ESP_PLATFORM
#include "measurement_budget.h"
#endif
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

namespace sensor {
namespace {
constexpr uint8_t kFifoWordBytes = 7;
constexpr uint8_t kFifoBurstWords = 18;  // 126 bytes in the 128-byte Wire buffer.
constexpr float kAccelerationScale = 0.000122F;
constexpr float kGyroscopeScale = 0.0175F;

float gyroSquared(const int16_t (&axes)[3]) {
  float squared = 0;
  for (const int16_t raw : axes) {
    const float scaled = raw * kGyroscopeScale;
    squared += scaled * scaled;
  }
  return squared;
}
}

void Lsm6dsoxDriver::discardWindow() {
  accelCount_ = gyroCount_ = 0;
  for (auto& axes : rawSums_) for (auto& value : axes) value = 0;
  accelPeakRawSq_ = 0;
  gyroPeakRawSq_ = 0;
  gyroNearPeakSquared_ = 0;
  feedback_.restartFilter();
}
bool Lsm6dsoxDriver::writeRegister(uint8_t reg, uint8_t value) {
  return writeRegister8<Wire>(address_, reg, value);
}
bool Lsm6dsoxDriver::readRegisters(uint8_t reg, uint8_t* data, uint8_t size) {
  return readRegister8<Wire>(address_, reg, data, size);
}
bool Lsm6dsoxDriver::begin(uint8_t address) {
  address_ = address;
  initialized_ = failed_ = overflow_ = gap_ = false;
  lastAccelMs_ = lastGyroMs_ = lastPollMs_ = 0;
  discardWindow();
  uint8_t value = 0;
  if (!readRegisters(0x0F, &value, 1) || value != 0x6C ||
      !writeRegister(0x12, 0x01)) return false;
  const uint32_t start = millis();
  do {
    delay(1);
    if (!readRegisters(0x12, &value, 1)) return false;
    if (millis() - start >= 100) return false;
  } while (value & 1);
  const auto configure = [&](uint8_t reg, uint8_t setting) {
    return writeRegister(reg, setting) && readRegisters(reg, &value, 1) && value == setting;
  };
  // Verify auto-increment and BDU before the adjacent CTRL1_XL / CTRL2_G transaction.
  if (!configure(0x18, 0xE2) || !configure(0x12, 0x44)) return false;
  constexpr uint8_t controls[] = {0x48, 0x44};
  uint8_t readback[sizeof(controls)];
  Wire.beginTransmission(address_);
  if (!finishI2cWrite(Wire, Wire.write(0x10) == 1, controls, sizeof(controls)) ||
      !readRegisters(0x10, readback, sizeof(readback)) ||
      readback[0] != controls[0] || readback[1] != controls[1] ||
      !configure(0x09, 0x44)) return false;
  // Discard startup transients before enabling continuous FIFO mode.
#ifdef ESP_PLATFORM
  measurementWaitUs(100000);
#else
  delay(100);
#endif
  if (!configure(0x0A, 0x06)) return false;
  initialized_ = true;
  lastPollMs_ = millis();
#ifdef ESP_PLATFORM
  measurementWaitUs(25000);
#else
  delay(25);
#endif
  return poll();
}
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2")]]
#endif
bool Lsm6dsoxDriver::poll() {
  if (!initialized_) return false;
  const uint32_t now = millis();
  const bool pollingGap = now - lastPollMs_ >= 200;
  lastPollMs_ = now;
  uint8_t status[2];
  if (!readRegisters(0x3A, status, 2)) {
    failed_ = true; initialized_ = false; discardWindow(); return false;
  }
  const unsigned count = status[0] | ((status[1] & 3U) << 8);
  if ((status[1] & 0x48) || pollingGap || count > 512) {
    // Both FIFO_OVR_IA and OVER_RUN_LATCHED indicate missing samples. Do not
    // average the partial interval before the gap with the surviving tail.
    // FIFO entries carry no enabled timestamp: after a scheduling stall their
    // real ages are unknown. Discard them instead of dating old data at drain
    // time. A count above the physical 512-entry FIFO is also invalid.
    overflow_ = overflow_ || (status[1] & 0x48) || count > 512;
    gap_ = true; discardWindow();
    if (!writeRegister(0x0A, 0) || !writeRegister(0x0A, 6)) {
      failed_ = true; initialized_ = false;
    }
    return !failed_;
  }
  // The LSM6DSOX wraps 0x7E back to the tag at 0x78 (ST AN5272 §4.7.1).
  // Read complete words and drain only the original snapshot.
  for (unsigned remaining = count; remaining;) {
    const unsigned words = min(remaining, unsigned(kFifoBurstWords));
    uint8_t bytes[kFifoBurstWords * kFifoWordBytes];
    if (!readRegisters(0x78, bytes, words * kFifoWordBytes)) {
      // A short burst may already have consumed words from the FIFO.
      failed_ = true; initialized_ = false; discardWindow(); return false;
    }
    const uint32_t readAt = millis();
    for (unsigned i = 0; i < words; ++i) {
      const uint8_t* data = bytes + i * kFifoWordBytes;
      const unsigned tag = data[0] >> 3;
      if (tag != 1 && tag != 2) continue;
      auto& sums = rawSums_[2 - tag];  // Tag 2 is acceleration, tag 1 is angular rate.
      int16_t axes[3];
      uint32_t rawSq = 0;
      for (unsigned axis = 0; axis < 3; ++axis) {
        const auto* bytes = data + 1 + axis * 2;
        const int16_t raw = static_cast<int16_t>(bytes[0] | (uint16_t(bytes[1]) << 8));
        axes[axis] = raw;
        sums[axis] += raw;
        // The three squares sum to at most 3 * 2^30, including INT16_MIN.
        rawSq += uint32_t(int32_t(raw) * raw);
      }
      if (tag == 2) {
        if (rawSq > accelPeakRawSq_) accelPeakRawSq_ = rawSq;
        const uint32_t magRawQ8 = lil::timing::sqrtQ8(rawSq);
        // kAccelerationScale * 65536 = 7.995392 -> 7.995392 * 256 = 2046.820352.
        const int32_t magQ16 = lil::timing::accelerationQ16(magRawQ8);
        feedback_.observeQ16(magQ16);
        ++accelCount_; lastAccelMs_ = readAt;
      } else {
        // Save a clear winner unscaled. Only near ties need software float
        // inside the FIFO loop. Keep the original axis order for IEEE rounding.
        const uint32_t margin = (gyroPeakRawSq_ >> 18) + 16U;
        if (!gyroCount_ || rawSq > gyroPeakRawSq_ + margin) {
          for (unsigned axis = 0; axis < 3; ++axis) gyroPeakAxes_[axis] = axes[axis];
          gyroNearPeakSquared_ = 0;
        } else if (rawSq + margin >= gyroPeakRawSq_) {
          gyroNearPeakSquared_ = fmaxf(gyroNearPeakSquared_, gyroSquared(axes));
        }
        if (rawSq > gyroPeakRawSq_) gyroPeakRawSq_ = rawSq;
        ++gyroCount_; lastGyroMs_ = readAt;
      }
    }
    remaining -= words;
  }
  return true;
}
EnvironmentalReading Lsm6dsoxDriver::read(bool pollFirst) {
  if (pollFirst) poll();
  EnvironmentalReading result{};
  result.sensorType = lil::protocol::EnvironmentalSensorType::kLsm6dsox;
  const uint32_t now = millis();
  const uint32_t age = max(now - lastAccelMs_, now - lastGyroMs_);
  result.valid = initialized_ && !failed_ && accelCount_ && gyroCount_ && age < 200;
  result.motion.peakAccelerationG =
      accelCount_ ? sqrtf(static_cast<float>(accelPeakRawSq_)) * kAccelerationScale : 0.0F;
  result.motion.peakAngularRateDps = gyroCount_
      ? sqrtf(fmaxf(gyroNearPeakSquared_, gyroSquared(gyroPeakAxes_))) : 0;
  result.motionFeedback = feedback_.value();
  const float accelSamples = static_cast<float>(accelCount_);
  const float gyroSamples = static_cast<float>(gyroCount_);
  for (uint8_t axis = 0; axis < 3; ++axis) {
    // Scale the exact 32-bit sum at readout (preserves exact IEEE-754 order).
    result.motion.accelerationG[axis] =
        accelCount_ ? static_cast<float>(rawSums_[0][axis]) / accelSamples * kAccelerationScale : 0.0F;
    result.motion.angularRateDps[axis] =
        gyroCount_ ? static_cast<float>(rawSums_[1][axis]) / gyroSamples * kGyroscopeScale : 0.0F;
    rawSums_[0][axis] = rawSums_[1][axis] = 0;
  }
  result.live.flags = lil::protocol::kLiveTimingKnown | (result.valid ? lil::protocol::kLiveSampleFresh : 0);
  result.live.flags |= lil::protocol::kMotionFeedbackPresent;
  if (gap_ || overflow_ || failed_) result.live.flags |= lil::protocol::kLiveGap;
  result.live.samplePeriodUs = 1000000UL / lil::timing::kImuHz;
  constexpr uint32_t maxWindowSamples = 65534U * lil::timing::kImuHz / 1000U;
  const uint32_t samples = max(accelCount_, gyroCount_);
  const uint32_t windowMs = samples > maxWindowSamples ? 65534U
      : (lil::timing::kImuHz == 104U
             ? static_cast<uint32_t>((uint64_t((samples * 1000U) >> 3) * 0x9D89D89EULL) >> 35)
             : (samples * 1000U / lil::timing::kImuHz));
  result.live.windowMs = static_cast<uint16_t>(windowMs);
  result.live.acquisitionAgeMs = min(uint32_t(65534), age);
  result.motion.sampleCount = static_cast<uint16_t>(min(accelCount_, uint32_t(UINT16_MAX)));
  result.motion.fifoOverrun = overflow_;
  if (result.valid) result.capabilities = lil::protocol::kMotion;
  accelPeakRawSq_ = 0;
  gyroPeakRawSq_ = 0;
  gyroNearPeakSquared_ = 0;
  accelCount_ = gyroCount_ = 0;
  gap_ = overflow_ = failed_ = false;
  return result;
}
}  // namespace sensor
