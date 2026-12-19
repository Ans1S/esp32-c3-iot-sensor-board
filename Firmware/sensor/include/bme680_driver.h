#pragma once

#include <Wire.h>
#include <bme68x.h>
#include <bsec2.h>

#include "bsec_state_store.h"
#include "environmental_reading.h"

namespace sensor {

class Bme680Driver {
 public:
  bool begin(uint8_t address, float temperatureOffsetC, bool isBme688 = false);
  EnvironmentalReading read();
  // Maintenance-only wake: run BSEC ULP without firing an untransmitted
  // 320 C raw-fallback heater pulse if BSEC reports a future slot or error.
  EnvironmentalReading readMaintenance();
  static void prepareForDeepSleep(uint32_t seconds, const Bme680Driver* active);
  uint32_t recommendedSleepSeconds(uint32_t fallbackSeconds) const;
  bool clearPersistentState();
  static bool clearInactiveState();

 private:
  static int8_t rawI2cRead(uint8_t registerAddress, uint8_t* data,
                           uint32_t length, void* context);
  static int8_t rawI2cWrite(uint8_t registerAddress, const uint8_t* data,
                            uint32_t length, void* context);
  static void rawDelayUs(uint32_t periodUs, void* context);
  bool beginRaw();
  EnvironmentalReading readBsec();
  EnvironmentalReading readRaw();
  bool beginBsec();
  bool seedClockOverflowCounter();
  void restoreState();
  void saveState(uint8_t iaqAccuracy);
  void saveCalibrationMetadata();
  bool ensureStateStore();
  void updateCalibrationStatus(EnvironmentalReading& reading);
  uint32_t currentCalibrationElapsedSeconds() const;

  Bsec2 bsec_;
  uint8_t bsecMemory_[BSEC_INSTANCE_SIZE]{};
  bme68x_dev rawDevice_{};
  bme68x_conf rawConfiguration_{};
  bme68x_heatr_conf rawHeater_{};
  BsecStateStore stateStore_;
  float temperatureOffsetC_ = 0.0F;
  bool rawReady_ = false;
  bool bsecReady_ = false;
  bool stateStoreReady_ = false;
  bool scheduleUpdated_ = false;
  bool calibrationClockSeeded_ = false;
  bool isBme688_ = false;
  uint8_t address_ = 0;
  uint64_t calibrationAwakeStartedMs_ = 0;
  uint32_t calibrationElapsedAtBeginSeconds_ = 0;
};

}  // namespace sensor
