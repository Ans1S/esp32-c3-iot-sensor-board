#pragma once

#include <stdint.h>

namespace sensor {

// Keeps the environmental-sensor and optional ADC-enable GPIOs latched while
// the CPU sleeps.
// Any setup or wake-up overhead is included in periodUs; if Light-sleep is not
// available, the remaining time is completed with a normal cooperative delay.
void lowPowerSensorWaitUs(uint32_t periodUs);

#ifdef ESP_PLATFORM
// Reference-counted inhibit used while Wi-Fi/ESP-NOW or multi-task live
// acquisition is active so sensor waits never invoke esp_light_sleep_start()
// concurrently with active radio or another FreeRTOS task.
void pushLowPowerWaitInhibit();
void popLowPowerWaitInhibit();
bool lowPowerWaitAllowed();
#else
inline void pushLowPowerWaitInhibit() {}
inline void popLowPowerWaitInhibit() {}
inline bool lowPowerWaitAllowed() { return true; }
#endif

struct AwakeGuard {
  AwakeGuard() { pushLowPowerWaitInhibit(); }
  ~AwakeGuard() { popLowPowerWaitInhibit(); }
  AwakeGuard(const AwakeGuard&) = delete;
  AwakeGuard& operator=(const AwakeGuard&) = delete;
};

#ifdef ESP_PLATFORM
// Scoped 160 MHz CPU boost for pure CPU-bound bursts (BSEC2 math, OTA crypto)
// on the 80 MHz base profile. APB stays at 80 MHz across both frequencies on
// ESP32-C3, leaving I2C, ADC, timers, FreeRTOS ticks and Wi-Fi unaffected.
void pushCpuBoost();
void popCpuBoost();
#else
inline void pushCpuBoost() {}
inline void popCpuBoost() {}
#endif

struct CpuBoostGuard {
  CpuBoostGuard() { pushCpuBoost(); }
  ~CpuBoostGuard() { popCpuBoost(); }
  CpuBoostGuard(const CpuBoostGuard&) = delete;
  CpuBoostGuard& operator=(const CpuBoostGuard&) = delete;
};

}  // namespace sensor

extern "C" void wchargerBsecLowPowerWait(uint32_t periodUs);
