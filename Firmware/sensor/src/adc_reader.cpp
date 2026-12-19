#include "adc_reader.h"

#include "hardware_profile.h"
#include "low_power_wait.h"
#include "power_policy.h"
#ifdef ESP_PLATFORM
#include <esp_timer.h>
#endif
#include <string.h>

namespace sensor {

namespace {
constexpr size_t kSampleCount = 16;

uint64_t monotonicMicros() {
#ifdef ESP_PLATFORM
  return static_cast<uint64_t>(esp_timer_get_time());
#else
  return static_cast<uint64_t>(micros());
#endif
}
}

void AdcReader::begin(PowerController& power) {
  power_ = &power;
  analogReadResolution(12);
#ifdef ESP_PLATFORM
  analogSetAttenuation(ADC_11db);
#endif
  analogSetPinAttenuation(static_cast<uint8_t>(kHardware.adcPin), ADC_11db);
}

void AdcReader::startBatteryMeasurement() {
  if (power_ == nullptr || measurementPending_) {
    return;
  }
  power_->adcPower(true);
  settleStartedUs_ = monotonicMicros();
  measurementPending_ = true;
}

void AdcReader::cancelBatteryMeasurement() {
  if (power_ == nullptr || !measurementPending_) {
    return;
  }
  power_->adcPower(false);
  measurementPending_ = false;
}

BatteryReading AdcReader::finishBatteryMeasurement(float calibrationFactor) {
  BatteryReading reading{};
  if (power_ == nullptr) {
    return reading;
  }
  if (!measurementPending_) {
    startBatteryMeasurement();
  }

  const uint64_t requiredSettleUs =
      static_cast<uint64_t>(kHardware.adcSettleMs) * 1000ULL;
  const uint64_t nowUs = monotonicMicros();
#ifdef ESP_PLATFORM
  const uint64_t elapsedSettleUs =
      nowUs >= settleStartedUs_ ? (nowUs - settleStartedUs_) : 0ULL;
#else
  const uint64_t elapsedSettleUs = static_cast<uint32_t>(nowUs) -
                                   static_cast<uint32_t>(settleStartedUs_);
#endif
  if (elapsedSettleUs < requiredSettleUs) {
    const uint32_t remainingUs =
        static_cast<uint32_t>(requiredSettleUs - elapsedSettleUs);
    lowPowerSensorWaitUs(remainingUs);
  }

  auto sampleBurst = [&](uint32_t& outSum, uint32_t& outHighest,
                         uint32_t& outTrimmedSpread) {
    uint32_t sum = 0;
    uint32_t lowest = UINT32_MAX, secondLowest = UINT32_MAX;
    uint32_t highest = 0, secondHighest = 0;
    for (size_t i = 0; i < kSampleCount; ++i) {
      const uint32_t sample = analogReadMilliVolts(static_cast<uint8_t>(kHardware.adcPin));
      sum += sample;
      if (sample < lowest) {
        secondLowest = lowest;
        lowest = sample;
      } else if (sample < secondLowest) {
        secondLowest = sample;
      }
      if (sample > highest) {
        secondHighest = highest;
        highest = sample;
      } else if (sample > secondHighest) {
        secondHighest = sample;
      }
      if (i + 1 < kSampleCount) delayMicroseconds(150);
    }
    outHighest = highest;
    outTrimmedSpread = secondHighest >= secondLowest ? secondHighest - secondLowest : UINT32_MAX;
    outSum = sum - (lowest + secondLowest + highest + secondHighest);
  };

  uint32_t sum = 0;
  uint32_t highest = 0;
  uint32_t trimmedSpread = 0;
  sampleBurst(sum, highest, trimmedSpread);

  // The same two readings from each end of a sorted window are discarded,
  // including repeated extrema, without sorting or buffering the samples.
  auto evaluate = [&](uint32_t burstSum, uint32_t burstHighest) -> BatteryReading {
    BatteryReading result{};
    if (burstHighest > UINT16_MAX) return result;  // Reject out-of-range ADC results before scaling.
    uint32_t factorBits;
    static_assert(sizeof(factorBits) == sizeof(calibrationFactor));
    memcpy(&factorBits, &calibrationFactor, sizeof(factorBits));
    const uint32_t gain = lil::power::calibrationQ20(factorBits);
    if (gain == 0) return result;
    const uint32_t batteryMillivolts = lil::power::batteryMillivolts(
        burstSum, gain, kHardware.batteryDividerNumerator,
        kHardware.batteryDividerDenominator);
    result.valid = batteryMillivolts >= 2000 && batteryMillivolts <= 5000;
    result.millivolts = static_cast<uint16_t>(
        batteryMillivolts > UINT16_MAX ? UINT16_MAX : batteryMillivolts);
    return result;
  };

  reading = evaluate(sum, highest);
#ifdef ESP_PLATFORM
  // Bounded single re-measurement on ESP32-C3 hardware when a burst exhibits
  // excessive pin-voltage spread (> 120 mV across the 12 trimmed samples),
  // an implausible high voltage (> 4350 mV or out-of-range), or a sub-2800 mV
  // reading that would enter 24-hour battery protection, catching transient
  // ADC glitches without smoothing genuine voltages.
  constexpr uint32_t kMaxPlausibleSpreadMv = 120;
  constexpr uint16_t kLowerConfirmCellMv = 2800;
  constexpr uint16_t kUpperPlausibleCellMv = 4350;
  if (!reading.valid || reading.millivolts < kLowerConfirmCellMv ||
      reading.millivolts > kUpperPlausibleCellMv ||
      trimmedSpread > kMaxPlausibleSpreadMv) {
    delay(2);
    sampleBurst(sum, highest, trimmedSpread);
    reading = evaluate(sum, highest);
    if (trimmedSpread > kMaxPlausibleSpreadMv) {
      reading.valid = false;
    }
  }
#else
  (void)trimmedSpread;
#endif
  power_->adcPower(false);
  measurementPending_ = false;
  return reading;
}

BatteryReading AdcReader::readBattery(float calibrationFactor) {
  startBatteryMeasurement();
  return finishBatteryMeasurement(calibrationFactor);
}

}  // namespace sensor
