#include "precision_sensors.h"
#include "i2c_bytes.h"
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <cstring>
#include "float_bits.h"
#include "pulse_signal.h"
#ifdef ESP_PLATFORM
#include "measurement_budget.h"
#endif

namespace sensor {
using Type = lil::protocol::EnvironmentalSensorType;
namespace {
constexpr size_t kWaveCapacity = lil::protocol::kOpticalBatchSize;
uint8_t opticalCurrent(uint8_t current, uint32_t level) {
  // Separate optical paths can have very different DC levels. Use a wide
  // settling band and bounded proportional steps, not opposing shared gains.
  // Below 2000 counts there is no useful evidence of contact: do not boost
  // dark-current noise all the way to the maximum LED setting.
  uint32_t desired = current;
  if (level > 220000) desired = uint32_t(current) * 150000 / level;
  else if (level >= 2000 && level < 50000)
    desired = (uint32_t(current) * 100000 + level - 1) / level;
  desired = constrain(desired, uint32_t(4), uint32_t(0x60));
  return static_cast<uint8_t>(constrain(desired,
      current > 12 ? uint32_t(current - 8) : uint32_t(4), uint32_t(current) + 8));
}
}
bool PrecisionSensors::readBytesAt(uint8_t address, uint8_t reg, uint8_t* bytes, uint8_t count) {
  return readRegister8<Wire>(address, reg, bytes, count);
}
bool PrecisionSensors::readBytes(uint8_t reg, uint8_t* bytes, uint8_t count) {
  return readBytesAt(address_, reg, bytes, count);
}
bool PrecisionSensors::write8(uint8_t reg, uint8_t value) {
  return writeRegister8<Wire>(address_, reg, value);
}
bool PrecisionSensors::write16(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(address_);
  const bool complete = Wire.write(reg) == 1 &&
                        Wire.write(static_cast<uint8_t>(value >> 8)) == 1 &&
                        Wire.write(static_cast<uint8_t>(value)) == 1;
  return Wire.endTransmission(true) == 0 && complete;
}
bool PrecisionSensors::probe(Type type, uint8_t& address) {
  uint8_t bytes[2];
  if (type == Type::kTmp117) {
    for (uint8_t a = 0x48; a <= 0x4B; ++a) {
      // Device ID 0x117 is big-endian. Ignore the revision nibble.
      if (readBytesAt(a, 0x0F, bytes, 2) && (bytes[0] & 0x0F) == 1 && bytes[1] == 0x17) {
        address = a; return true;
      }
    }
  } else if (type == Type::kMax30102) {
    if (readBytesAt(0x57, 0xFF, bytes, 1) && bytes[0] == 0x15) { address = 0x57; return true; }
  }
  return false;
}
void PrecisionSensors::resetState() {
  type_ = Type::kAutoDetect;
  address_ = 0;
  redCurrent_ = 0x24;
  infraredCurrent_ = 0x24;
  initialized_ = failed_ = overflow_ = false;
  lastSampleMs_ = lastAdjustMs_ = 0;
  red_ = infrared_ = 0;
  temperature_ = 0.0F;
  hasTemperature_ = freshTemperature_ = hasOptical_ = false;
  lastPollMs_ = lastEstimateMs_ = estimateSampleMs_ = 0;
  estimate_ = {};
  hasEstimate_ = hasCalculated_ = waveGap_ = false;
  // Counts gate every ring read, including the full-window estimator.
  waveNext_ = waveCount_ = 0;
  head_ = count_ = 0;
}
void PrecisionSensors::resetSignal() { head_ = count_ = 0; hasEstimate_ = hasCalculated_ = false; }
bool PrecisionSensors::invalidateOpticalCapture() {
  // A partial FIFO read can already advance the hardware pointer. Reinitialize
  // instead of accepting an uncertain sample boundary after the bus recovers.
  initialized_ = false; failed_ = waveGap_ = true; waveCount_ = 0;
  resetSignal();
  return false;
}
bool PrecisionSensors::configureOptical(uint8_t reg, const uint8_t* values, uint8_t count) {
  uint8_t actual[5];
  if (!count || count > sizeof(actual)) return false;
  Wire.beginTransmission(address_);
  return finishI2cWrite(Wire, Wire.write(reg) == 1, values, count) &&
         readBytes(reg, actual, count) && std::memcmp(actual, values, count) == 0;
}
bool PrecisionSensors::clearOpticalFifo(bool alreadyShutdown) {
  // Stop conversions before resetting and verifying the three FIFO registers.
  static constexpr uint8_t reset[] = {0, 0, 0};
  uint8_t status;
  return (alreadyShutdown || write8(9, 0x83)) && configureOptical(4, reset, sizeof(reset)) &&
         readBytes(0, &status, 1) && write8(9, 3);
}
bool PrecisionSensors::begin(Type type, uint8_t address) {
  resetState(); type_ = type; address_ = address;
  uint8_t bytes[2];
  if (type == Type::kTmp117) {
    if (!write16(1, 2)) return false;
#ifdef ESP_PLATFORM
    measurementWaitUs(5000);
#else
    delay(5);
#endif
    // TI accuracy test condition: eight averages, 1 Hz continuous conversion.
    // About 124 ms active + 876 ms standby limits self-heating.
    if (!write16(1, 0x0220) || !readBytes(1, bytes, 2) ||
        ((((bytes[0] << 8) | bytes[1]) & 0xFFE) != 0x220)) return false;
    initialized_ = true; lastPollMs_ = millis() - 10;
    return true;
  }
  if (type != Type::kMax30102 || !write8(9, 0x40)) return false;
  const uint32_t start = millis();
  do {
    delay(1);
    if (!readBytes(9, bytes, 1) || millis() - start > 100) return false;
  } while (bytes[0] & 0x40);
  // Red + IR, 100 samples/s, 411 us / 18 bits, 4096 nA range.
  // Average four conversions per FIFO sample: 25 Hz signal, 1.28 s FIFO.
  // Auto-increment stops at FIFO_DATA (0x07). Start conversions last.
  static constexpr uint8_t interruptsAndFifo[] = {0xA0, 0, 0, 0, 0};
  static constexpr uint8_t fifo = 0x40, spo2 = 0x27, mode = 3;
  const uint8_t currents[] = {redCurrent_, infraredCurrent_};
  if (!configureOptical(2, interruptsAndFifo, sizeof(interruptsAndFifo)) ||
      !configureOptical(8, &fifo, 1) || !configureOptical(0x0A, &spo2, 1) ||
      !configureOptical(0x0C, currents, sizeof(currents)) ||
      !configureOptical(9, &mode, 1)) return false;
  // Clear the initial PWR_RDY indication; a subsequent one is a brownout.
  if (!readBytes(0, bytes, 1)) return false;
  initialized_ = true; lastAdjustMs_ = lastPollMs_ = millis();
  return true;
}
bool PrecisionSensors::poll() {
  if (!initialized_) return false;
  if (type_ == Type::kTmp117) {
    const uint32_t now = millis();
    if (now - lastPollMs_ < 10) return !failed_;
    lastPollMs_ = now;
    uint8_t b[2];
    const bool statusOk = readBytes(1, b, 2);
    if (statusOk && !(b[0] & 0x20)) return true;
    if (!statusOk || !readBytes(0, b, 2)) {
      failed_ = true;
      hasTemperature_ = freshTemperature_ = false;
      return false;
    }
    const int16_t rawTemp = static_cast<int16_t>((b[0] << 8) | b[1]);
    // Exact integer bounds for -55.0..150.0 C at 1/128 C/LSB avoid soft-float
    // comparisons on FPU-less RV32IMC.
    hasTemperature_ = rawTemp >= -7040 && rawTemp <= 19200;
    temperature_ = rawTemp * (1.0F / 128.0F);
    lastSampleMs_ = millis(); freshTemperature_ = hasTemperature_;
    failed_ = false;
    return true;
  }
  // Auto-increment covers status, interrupt enables and FIFO pointers up
  // to 0x06. Status 2 only clears the unused die-temperature interrupt.
  uint8_t metadata[7];
  if (!readBytes(0, metadata, sizeof(metadata))) return invalidateOpticalCapture();
  const uint8_t status = metadata[0];
  if (status & 0x01) {
    // Brownout resets mode, averaging and LED currents. The acquisition task
    // must reinitialize the device before any more samples are accepted.
    return invalidateOpticalCapture();
  }
  const uint32_t newestMs = millis();
  const bool pollGap = newestMs - lastPollMs_ >= 1200;
  lastPollMs_ = newestMs;
  if (metadata[5] || (status & 0xA0) || pollGap) {
    // Equal read/write pointers can also mean all 32 slots are occupied.
    // A_FULL resolves that ambiguity. ALC_OVF means ambient light corrupted
    // the ADC signal even when the numerical sample range looks plausible.
    overflow_ = waveGap_ = true; waveCount_ = 0; hasOptical_ = false; resetSignal();
    if (!clearOpticalFifo()) return invalidateOpticalCapture();
    return !failed_;
  }
  const unsigned count = (metadata[4] - metadata[6]) & 31;
  if (!count) {
    if (hasOptical_ && newestMs - lastSampleMs_ >= 300) {
      waveGap_ = true; waveCount_ = 0; hasOptical_ = false; resetSignal();
    }
    return !failed_;
  }
  // Start at the oldest nominal timestamp. Unsigned increments handle millis rollover.
  uint32_t sampleMs = newestMs - (count - 1) * lil::timing::kOpticalSampleMs;
  // MAX30102 FIFO_DATA stays at 0x07 during a burst. Bound requests to eight
  // complete red/IR frames (48 bytes), well within the ESP32 Wire buffer.
  // Drain only the original pointer snapshot; new samples wait for next poll.
  for (unsigned first = 0; first < count;) {
    const unsigned frames = count - first > 8 ? 8 : count - first;
    uint8_t bytes[8 * 6];
    if (!readBytes(7, bytes, frames * 6)) return invalidateOpticalCapture();
    for (unsigned local = 0; local < frames; ++local) {
      const uint8_t* b = bytes + local * 6;
      red_ = ((uint32_t(b[0]) << 16) | (uint32_t(b[1]) << 8) | b[2]) & 0x3FFFF;
      infrared_ = ((uint32_t(b[3]) << 16) | (uint32_t(b[4]) << 8) | b[5]) & 0x3FFFF;
      lastSampleMs_ = sampleMs;
      sampleMs += lil::timing::kOpticalSampleMs;
      hasOptical_ = true;
      if (waveCount_ == kWaveCapacity) waveGap_ = true;
      else ++waveCount_;
      wave_[waveNext_] = {red_, infrared_, lastSampleMs_};
      if (++waveNext_ == kWaveCapacity) waveNext_ = 0;
      // Only IR enters the heart-rate estimator. A dim or clipped red channel
      // is not evidence that the separately sampled IR pulse is unusable.
      if (infrared_ < 10000 || infrared_ > 250000) { resetSignal(); continue; }
      signal_[head_] = infrared_;
      if (++head_ == lil::timing::kPulseSamples) head_ = 0;
      if (count_ < lil::timing::kPulseSamples) ++count_;
    }
    first += frames;
  }
  // Bounded optical gain settling; every change invalidates the analysis window.
  if (newestMs - lastAdjustMs_ >= 1000) {
    lastAdjustMs_ = newestMs;
    const uint8_t nextRed = opticalCurrent(redCurrent_, red_);
    const uint8_t nextInfrared = opticalCurrent(infraredCurrent_, infrared_);
    if (nextRed != redCurrent_ || nextInfrared != infraredCurrent_) {
      // Samples acquired before the gain change must not enter the new window.
      // Discard the FIFO and mark the discontinuity in the waveform explicitly.
      const uint8_t currents[] = {nextRed, nextInfrared};
      const bool changed = write8(9, 0x83) && configureOptical(0x0C, currents, sizeof(currents)) &&
          clearOpticalFifo(true);
      if (!changed) return invalidateOpticalCapture();
      redCurrent_ = nextRed; infraredCurrent_ = nextInfrared;
      // Do not present pre-adjustment ADC values as a fresh settled capture.
      waveGap_ = true; waveCount_ = 0; hasOptical_ = false; resetSignal();
    }
  }
  return !failed_;
}
EnvironmentalReading PrecisionSensors::read(bool pollFirst) {
  if (pollFirst) poll();
  EnvironmentalReading result{}; result.sensorType = type_;
  const uint32_t processingStart = millis();
  result.live.flags = lil::protocol::kLiveTimingKnown;
  if (type_ == Type::kTmp117) {
    result.valid = initialized_ && !failed_ && hasTemperature_ && processingStart - lastSampleMs_ < 1500;
    result.temperatureC = temperature_;
    result.live.windowMs = lil::timing::kTemperatureActiveMs;
    if (freshTemperature_) result.live.flags |= lil::protocol::kLiveSampleFresh;
    freshTemperature_ = false;
    if (result.valid) result.capabilities = lil::protocol::kTemperature;
  } else {
    result.valid = initialized_ && !failed_ && hasOptical_ && processingStart - lastSampleMs_ < 300;
    result.live.samplePeriodUs = lil::timing::kOpticalSampleMs * 1000;
    result.live.windowMs = lil::timing::kPulseWindowMs;
    result.live.warmupMs = (lil::timing::kPulseSamples - count_) * lil::timing::kOpticalSampleMs;
    result.live.count = waveCount_;
    size_t idx = waveNext_ >= waveCount_ ? waveNext_ - waveCount_ : waveNext_ + kWaveCapacity - waveCount_;
    for (size_t i = 0; i < waveCount_; ++i) {
      const auto& sample = wave_[idx];
      if (++idx == kWaveCapacity) idx = 0;
      result.live.optical[i] = {sample.red, sample.infrared,
          static_cast<uint16_t>(min(uint32_t(65534), processingStart - sample.timestampMs))};
    }
    if (waveCount_) result.live.flags |= lil::protocol::kLiveSampleFresh;
    if (waveGap_) result.live.flags |= lil::protocol::kLiveGap;
    waveCount_ = 0; waveGap_ = false;
    result.pulse.red = red_; result.pulse.infrared = infrared_;
    result.pulse.status = overflow_ ? 3 : (infrared_ < 10000 ? 0 : 1);
    if (result.valid) result.capabilities = lil::protocol::kOptical;
    // Eight seconds of uninterrupted samples. Detrend with a centered 1 s
    // mean, then accept only a strong periodic peak (30..200 bpm).
    if (result.valid && count_ == lil::timing::kPulseSamples && !overflow_ &&
        (!hasCalculated_ || processingStart - lastEstimateMs_ >= lil::timing::kPulseUpdateMs)) {
      lastEstimateMs_ = processingStart; hasCalculated_ = true;
      hasEstimate_ = false;
      constexpr int analyzed = pulse::kAnalyzedSamples;
      static_assert(sizeof(ac25_) / sizeof(ac25_[0]) == analyzed);
      static_assert(sizeof(correlations_) / sizeof(correlations_[0]) == pulse::kMaximumLag + 1);
      const int64_t energy625 = pulse::detrendInt25Energy(signal_, head_, ac25_);
      // Exact integer squared-RMS bounds avoid software double sqrt/division:
      // rms > 20  <=>  energy625 > 400 * 625 * analyzed
      // rms < infrared * 0.1  <=>  energy625 * 100 < infrared^2 * 625 * analyzed
      constexpr int64_t kScale625 =
          static_cast<int64_t>(pulse::kMeanSamples * pulse::kMeanSamples) * analyzed;
      constexpr int64_t kMinEnergy625 = 400LL * kScale625;
      const int64_t irSq = static_cast<int64_t>(infrared_) * infrared_;
      static_assert(kScale625 % 100 == 0);
      const bool rmsInRange = energy625 > kMinEnergy625 &&
                              energy625 < irSq * (kScale625 / 100);
      // Skip all lag products for flat, noisy or out-of-range windows.
      if (rmsInRange) {
        pulse::correlateInt25(ac25_, energy625, correlations_);
        float best = 0;
        int32_t thresholdKey = lil::protocol::floatOrderKey(0.75F);
        int lagBest = 0;
        for (int lag = pulse::kMinimumLag + 1; lag < pulse::kMaximumLag; ++lag) {
          const int32_t curKey = lil::protocol::floatOrderKey(correlations_[lag]);
          if (curKey > thresholdKey &&
              curKey > lil::protocol::floatOrderKey(correlations_[lag - 1]) &&
              curKey >= lil::protocol::floatOrderKey(correlations_[lag + 1])) {
            best = correlations_[lag];
            thresholdKey = lil::protocol::floatOrderKey(best + 0.05F);
            lagBest = lag;
          }
        }
        if (lagBest) {
          // Sub-sample peak interpolation avoids 25 Hz integer-period quantization.
          const float left = correlations_[lagBest - 1], right = correlations_[lagBest + 1];
          const float denominator = left - 2 * best + right;
          const float offset =
              lil::protocol::floatOrderKey(denominator) < lil::protocol::floatOrderKey(-0.00001F)
                  ? 0.5F * (left - right) / denominator
                  : 0;
          const float bpm = 1500.0F / (lagBest + offset);
          if (lil::protocol::floatInRange(bpm, 30.0F, 200.0F)) {
            estimate_.beatsPerMinute = bpm;
            estimate_.quality = static_cast<uint8_t>(best * 100);
            estimateSampleMs_ = lastSampleMs_; hasEstimate_ = true;
            result.live.flags |= lil::protocol::kLiveEstimateFresh;
          }
        }
      }
    }
  }
  const uint32_t finished = millis();
  if (type_ == Type::kMax30102 && result.valid && hasEstimate_ && finished - estimateSampleMs_ < 1500 && !overflow_) {
    result.pulse.beatsPerMinute = estimate_.beatsPerMinute; result.pulse.quality = estimate_.quality;
    result.pulse.status = 2; result.capabilities |= lil::protocol::kHeartRate;
    result.live.estimateAgeMs = static_cast<uint16_t>(finished - estimateSampleMs_);
  }
  result.live.processingMs = static_cast<uint16_t>(min(uint32_t(65534), finished - processingStart));
  if (hasTemperature_ || hasOptical_) result.live.acquisitionAgeMs = static_cast<uint16_t>(min(uint32_t(65534), finished - lastSampleMs_));
  // Include estimator work in the relative ages carried over the radio.
  if (result.live.processingMs) {
    for (size_t i = 0; i < result.live.count; ++i) {
      auto& sample = result.live.optical[i];
      sample.ageMs = static_cast<uint16_t>(min(uint32_t(65534), uint32_t(sample.ageMs) + result.live.processingMs));
    }
  }
  failed_ = overflow_ = false;
  return result;
}
}
