#include "low_power_wait.h"
#include "measurement_budget.h"

#include <Arduino.h>
#include <atomic>
#include <driver/gpio.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <soc/gpio_reg.h>
#include <soc/soc.h>

#include "hardware_profile.h"

namespace sensor {

namespace {
// Break-even between 80 MHz idle (~18 mA) and ESP32-C3 Light-sleep (~0.24 mA
// with ~1.8 ms entry/wake overhead) is ~1.8 ms. Using 4 ms leaves >= 2.5 ms
// of actual sleep after subtracting the 1.5 ms wake compensation, safely above
// ESP-IDF's minimum sleep duration.
constexpr uint32_t kMinimumLightSleepUs = 4000;
constexpr uint32_t kLightSleepWakeOverheadUs = 1500;
constexpr uint8_t kMaxLightSleepRejectRetries = 2;
std::atomic<int32_t> lightSleepInhibitCount{0};
std::atomic<int32_t> cpuBoostCount{0};

void cooperativeDelayUs(uint32_t periodUs) {
  const bool dropBoost =
      periodUs >= kMinimumLightSleepUs &&
      cpuBoostCount.load(std::memory_order_acquire) > 0;
  if (dropBoost) setCpuFrequencyMhz(80);
  const int64_t deadlineUs = esp_timer_get_time() + periodUs;
  for (;;) {
    const int64_t remainingUs = deadlineUs - esp_timer_get_time();
    if (remainingUs <= 0) break;
    if (remainingUs >= 2000) {
      delay(static_cast<uint32_t>(remainingUs) / 1000UL);
    } else if (remainingUs >= 1000) {
      delay(1);
    } else {
      delayMicroseconds(static_cast<uint32_t>(remainingUs));
      break;
    }
  }
  if (dropBoost) setCpuFrequencyMhz(160);
}
}  // namespace

void pushCpuBoost() {
  if (cpuBoostCount.fetch_add(1, std::memory_order_acq_rel) == 0) {
    setCpuFrequencyMhz(160);
  }
}

void popCpuBoost() {
  int32_t current = cpuBoostCount.load(std::memory_order_acquire);
  while (current > 0) {
    if (cpuBoostCount.compare_exchange_weak(current, current - 1,
                                            std::memory_order_acq_rel)) {
      if (current == 1) {
        setCpuFrequencyMhz(80);
      }
      return;
    }
  }
}

void pushLowPowerWaitInhibit() {
  lightSleepInhibitCount.fetch_add(1, std::memory_order_acq_rel);
}

void popLowPowerWaitInhibit() {
  int32_t current = lightSleepInhibitCount.load(std::memory_order_acquire);
  while (current > 0 &&
         !lightSleepInhibitCount.compare_exchange_weak(
             current, current - 1, std::memory_order_acq_rel)) {
  }
}

bool lowPowerWaitAllowed() {
  return lightSleepInhibitCount.load(std::memory_order_acquire) <= 0;
}

void lowPowerSensorWaitUs(uint32_t periodUs) {
  if (periodUs < kMinimumLightSleepUs || !lowPowerWaitAllowed()) {
    cooperativeDelayUs(periodUs);
    return;
  }

  const int64_t startedUs = esp_timer_get_time();
  const int64_t deadlineUs = startedUs + static_cast<int64_t>(periodUs);
  // On the C3 both gates are in the low GPIO bank. Restore the commanded
  // output latch, even if the loaded V3 supply pin reads low at the pad.
  const uint32_t outputs = REG_READ(GPIO_OUT_REG);
  const int sensorPowerLevel = (outputs >> kHardware.sensorPowerPin) & 1U;
  // Temporary Light-sleep pad hold only; unconditionally released below and
  // never combined with gpio_deep_sleep_hold_en().
  const bool sensorPowerHeld =
      gpio_hold_en(kHardware.sensorPowerPin) == ESP_OK;
  const bool hasAdcEnable = kHardware.adcEnablePin != GPIO_NUM_NC;
  int adcEnableLevel = 0;
  if constexpr (kHardware.adcEnablePin != GPIO_NUM_NC) {
    adcEnableLevel = (outputs >> kHardware.adcEnablePin) & 1U;
  }
  const bool adcEnableHeld =
      !hasAdcEnable || gpio_hold_en(kHardware.adcEnablePin) == ESP_OK;

  if (sensorPowerHeld && adcEnableHeld) {
    for (uint8_t attempt = 0; attempt <= kMaxLightSleepRejectRetries; ++attempt) {
      const int64_t remainingUs = deadlineUs - esp_timer_get_time();
      if (remainingUs < static_cast<int64_t>(kMinimumLightSleepUs)) break;
      const uint64_t sleepUs =
          static_cast<uint64_t>(remainingUs) > kLightSleepWakeOverheadUs + 1000ULL
              ? static_cast<uint64_t>(remainingUs) - kLightSleepWakeOverheadUs
              : static_cast<uint64_t>(remainingUs);
      if (esp_sleep_enable_timer_wakeup(sleepUs) != ESP_OK) break;
      const esp_err_t err = esp_light_sleep_start();
      esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
      if (err == ESP_OK) break;
      if (err != ESP_ERR_SLEEP_REJECT || attempt == kMaxLightSleepRejectRetries) {
        break;
      }
      // Yield one tick so any transient interrupt/source clears before retry.
      delay(1);
    }
  }

  if (sensorPowerHeld) {
    // Restore the output latch before releasing the pad so neither the direct
    // V3 rail nor the active-low V4 PMOS sees a power glitch.
    gpio_set_level(kHardware.sensorPowerPin, sensorPowerLevel);
    gpio_hold_dis(kHardware.sensorPowerPin);
  }
  if (hasAdcEnable && adcEnableHeld) {
    // GPIO6 can be high while its 100-ms divider settling time overlaps a
    // BME680 conversion. Preserve that state across the same Light-sleep.
    gpio_set_level(kHardware.adcEnablePin, adcEnableLevel);
    gpio_hold_dis(kHardware.adcEnablePin);
  }

  const int64_t remainingUs = deadlineUs - esp_timer_get_time();
  if (remainingUs > 0) {
    cooperativeDelayUs(static_cast<uint32_t>(remainingUs));
  }
}

}  // namespace sensor

extern "C" void wchargerBsecLowPowerWait(uint32_t periodUs) {
  sensor::measurementWaitUs(periodUs);
}
