#include "bme680_driver.h"
#include "i2c_bytes.h"

#include <float.h>
#include <new>

#include <esp_attr.h>
#include <esp_timer.h>
#include <string.h>

#include "low_power_wait.h"
#include "sensor_log.h"
#include "measurement_budget.h"
#include "logical_clock.h"
#include "power_policy.h"

namespace sensor {

namespace {
// Revision 8 invalidates RTC data learned by the former LP/ULP switching
// routine. It complements the NVS format bump in bsec_state_store.cpp.
constexpr uint32_t kRtcSignature = 0x42525439UL;  // "BRT9"
// Bosch's examples persist the adaptive BSEC state periodically. Every sample
// remains in RTC memory; NVS is only updated on an accuracy improvement or
// after six hours.
constexpr uint64_t kNvsSaveIntervalMs = 6ULL * 60ULL * 60ULL * 1000ULL;
constexpr uint32_t kUlpStabilizationSeconds = 20UL * 60UL;
constexpr uint16_t kRawHeaterTemperatureC = 320;
constexpr uint16_t kRawHeaterDurationMs = 100;
constexpr uint32_t kRawMeasurementMarginUs = 10000;
// A power-cycled BME680 has no previous field which BSEC can consume.  Keep
// the rail on for one bounded acquisition window and require a genuinely new
// BSEC output before falling back to the direct Bosch API.  The five-second
// ceiling covers the BME680's maximum 4032-ms gas wait plus T/P/H conversion,
// I2C and scheduling margin without ever keeping the node awake for 300 s.
constexpr uint32_t kBsecOutputTimeoutMs = 5000;
constexpr uint32_t kBsecOutputPollMs = 10;

// The BME680 stays in ULP mode for its complete service life. Bosch advises
// against changing between LP and ULP because their adaptive gas baselines are
// not interchangeable. The board powers the sensor from 3.3 V, so use only the
// matching energy-efficient 300-second configuration.
const uint8_t kBsecConfigUlp33v[] = {
#include "config/bme680/bme680_iaq_33v_300s_4d/bsec_iaq.txt"
};
static_assert(sizeof(kBsecConfigUlp33v) == BSEC_MAX_PROPERTY_BLOB_SIZE,
              "Unexpected Bosch ULP configuration size");
#if defined(ESP_PLATFORM)
const uint8_t kBsecConfigBme688Ulp33v[] = {
#include "config/bme688/bme688_sel_33v_300s_4d/bsec_selectivity.txt"
};
static_assert(sizeof(kBsecConfigBme688Ulp33v) == BSEC_MAX_PROPERTY_BLOB_SIZE,
              "Unexpected Bosch BME688 ULP configuration size");
#endif

struct BsecRtcState {
  uint32_t signature = 0;
  uint8_t state[BSEC_MAX_STATE_BLOB_SIZE]{};
  uint8_t lastSavedAccuracy = 0;
  uint64_t lastNvsSaveLogicalMs = 0;
  bool stateValid = false;
  uint32_t calibrationElapsedSeconds = 0;
  bool calibrationReady = false;
  bool stabilizationStatusSeen = false;
  bool stabilizationFinished = false;
  bool runInStatusSeen = false;
  bool runInFinished = false;
  bool bsecOutputTimestampSeen = false;
  int64_t lastBsecOutputTimestampNs = 0;
  float lastValidIaq = 0.0F;
  uint8_t lastValidIaqAccuracy = 0;
  bool lastValidIaqSeen = false;
  uint64_t nextBsecCallLogicalMs = 0;
  // Diagnostic only. BSEC must still be attempted on every ULP wake: skipping
  // calls stops IAQ learning and can keep accuracy at zero indefinitely.
};

RTC_DATA_ATTR BsecRtcState rtcBsecState{};
bool clockOverride = false;
uint32_t clockOverrideValue = 0;

uint64_t bootElapsedMs() {
  return lil::timing::signedUsToMs(esp_timer_get_time());
}

unsigned long bsecLogicalMillis() {
  if (clockOverride) {
    return clockOverrideValue;
  }
  return static_cast<uint32_t>(sensor::logicalTimeMs());
}

bool validReading(float value) {
  return lil::protocol::finiteFloat(value);
}

bool inRange(float value, float minimum, float maximum) {
  return lil::protocol::floatInRange(value, minimum, maximum);
}

constexpr uint16_t kRequiredEnvironment =
    lil::protocol::kTemperature | lil::protocol::kHumidity | lil::protocol::kPressure;

void validateEnvironment(EnvironmentalReading& reading, uint16_t present) {
  uint16_t valid = 0;
  if ((present & lil::protocol::kTemperature) && inRange(reading.temperatureC, -40.0F, 85.0F))
    valid |= lil::protocol::kTemperature;
  if ((present & lil::protocol::kHumidity) && inRange(reading.humidityPercent, 0.0F, 100.0F))
    valid |= lil::protocol::kHumidity;
  if ((present & lil::protocol::kPressure) && inRange(reading.pressureHpa, 300.0F, 1100.0F))
    valid |= lil::protocol::kPressure;
  if ((present & lil::protocol::kGasResistance) &&
      lil::protocol::finiteFloat(reading.gasResistanceOhms) &&
      lil::protocol::floatOrderKey(reading.gasResistanceOhms) > 0)
    valid |= lil::protocol::kGasResistance;
  reading.capabilities |= valid;
  reading.valid = (valid & kRequiredEnvironment) == kRequiredEnvironment;
}

uint64_t logicalNowMs() {
  return sensor::logicalTimeMs();
}
}  // namespace

bool Bme680Driver::ensureStateStore() {
  if (!stateStoreReady_) {
    stateStoreReady_ = stateStore_.begin();
  }
  return stateStoreReady_;
}

bool Bme680Driver::begin(uint8_t address, float temperatureOffsetC, bool isBme688) {
  rawReady_ = false;
  bsecReady_ = false;
  scheduleUpdated_ = false;
  isBme688_ = isBme688;
  address_ = address;
  if (!validReading(temperatureOffsetC)) return false;
  temperatureOffsetC_ = lil::protocol::floatClamp(temperatureOffsetC, -10.0F, 10.0F);
  if (rtcBsecState.signature != kRtcSignature) {
    new (&rtcBsecState) BsecRtcState{};
    rtcBsecState.signature = kRtcSignature;
    if (ensureStateStore()) {
      rtcBsecState.stateValid =
          stateStore_.load(rtcBsecState.state, sizeof(rtcBsecState.state));
      // Calibration metadata cannot establish a learned baseline on its own.
      // A missing/corrupt state blob must restart calibration honestly.
      if (rtcBsecState.stateValid) {
        stateStore_.loadCalibration(rtcBsecState.calibrationElapsedSeconds,
                                    rtcBsecState.calibrationReady);
      }
    }
    rtcBsecState.lastNvsSaveLogicalMs = logicalNowMs();
  }
  calibrationAwakeStartedMs_ = bootElapsedMs();
  calibrationElapsedAtBeginSeconds_ =
      rtcBsecState.calibrationElapsedSeconds;
  calibrationClockSeeded_ = true;

  SENSOR_LOG_PRINTF("[BME680] Chip ID 0x61 detected at address 0x%02X\n",
                    address);

  // Run BSEC on every ULP wake to preserve IAQ learning. Initialize the raw
  // Bosch fallback only when this path fails, avoiding a second sensor reset.
  // beginCommon() resets BSEC configuration but does not reset the wrapper's
  // millis overflow counter. Repeated initialization must seed it only once.
  // Reset Bsec2 in-place via placement-new to avoid constructing a ~650-byte
  // temporary Bsec2 object on the stack.
  bsec_.~Bsec2();
  new (&bsec_) Bsec2();
  bsec_.allocateMemory(bsecMemory_);
  {
    // Boost to 160 MHz for BSEC2 initialization, config blob and state restore
    // (pure CPU-bound work on FPU-less RV32IMC). APB stays at 80 MHz.
    CpuBoostGuard cpuBoost;
    bsecReady_ = beginBsec() && seedClockOverflowCounter();
    if (bsecReady_) {
#if defined(ESP_PLATFORM)
      const uint8_t* cfg = isBme688_ ? kBsecConfigBme688Ulp33v : kBsecConfigUlp33v;
#else
      const uint8_t* cfg = kBsecConfigUlp33v;
#endif
      const bool configApplied = bsec_.setConfig(cfg);
      if (!configApplied || bsec_.status < BSEC_OK) {
        SENSOR_LOG_PRINTF("[BME680] BSEC configuration failed: %d\n",
                          static_cast<int>(bsec_.status));
        bsecReady_ = false;
      }
    }
    if (bsecReady_) {
      bsec_.setTemperatureOffset(temperatureOffsetC_);
      restoreState();

      bsecSensor outputs[] = {
          BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
          BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
          BSEC_OUTPUT_RAW_PRESSURE,
          BSEC_OUTPUT_RAW_GAS,
          BSEC_OUTPUT_STATIC_IAQ,
          BSEC_OUTPUT_STABILIZATION_STATUS,
          BSEC_OUTPUT_RUN_IN_STATUS,
      };
      bsecReady_ = bsec_.updateSubscription(
          outputs, ARRAY_LEN(outputs), BSEC_SAMPLE_RATE_ULP);
      if (!bsecReady_) {
        SENSOR_LOG_PRINTF("[BME680] BSEC subscription failed: %d\n",
                          static_cast<int>(bsec_.status));
      }
    }
  }
  if (bsecReady_) {
    SENSOR_LOG_PRINTF(
        "[BME680] BSEC %u.%u.%u.%u ready (%s, 3.3 V profile)\n",
        bsec_.version.major, bsec_.version.minor,
        bsec_.version.major_bugfix, bsec_.version.minor_bugfix, "ULP/300 s");
  } else {
    SENSOR_LOG_PRINTLN("[BME680] Direct forced-mode fallback active");
  }
  // Initialize the fallback only if BSEC initialization failed. A successful
  // BSEC cycle already owns a fully initialized physical sensor.
  return bsecReady_ || (!measurementBudgetExpired() && beginRaw());
}

int8_t Bme680Driver::rawI2cRead(uint8_t registerAddress, uint8_t* data,
                                uint32_t length, void* context) {
  const auto* address = static_cast<const uint8_t*>(context);
  if (measurementBudgetExpired()) return BME68X_E_COM_FAIL;
  if (address == nullptr || data == nullptr) {
    return BME68X_E_NULL_PTR;
  }
  Wire.beginTransmission(*address);
  if (Wire.write(registerAddress) != 1) {
    Wire.endTransmission(true);
    return BME68X_E_COM_FAIL;
  }
  // On ESP32, endTransmission(false) retains the Wire lock until requestFrom.
  // Finish the combined transaction even if the deadline expires mid-read.
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(*address, static_cast<size_t>(length)) !=
          length || measurementBudgetExpired()) {
    return BME68X_E_COM_FAIL;
  }
  return readI2cBytes(Wire, data, length) ? BME68X_OK : BME68X_E_COM_FAIL;
}

int8_t Bme680Driver::rawI2cWrite(uint8_t registerAddress,
                                 const uint8_t* data, uint32_t length,
                                 void* context) {
  const auto* address = static_cast<const uint8_t*>(context);
  if (measurementBudgetExpired()) return BME68X_E_COM_FAIL;
  if (address == nullptr || data == nullptr) {
    return BME68X_E_NULL_PTR;
  }
  Wire.beginTransmission(*address);
  return finishI2cWrite(Wire, Wire.write(registerAddress) == 1, data, length)
             ? BME68X_OK : BME68X_E_COM_FAIL;
}

void Bme680Driver::rawDelayUs(uint32_t periodUs, void* context) {
  (void)context;
  measurementWaitUs(periodUs);
}

bool Bme680Driver::beginRaw() {
  rawDevice_ = bme68x_dev{};
  rawDevice_.read = rawI2cRead;
  rawDevice_.write = rawI2cWrite;
  rawDevice_.delay_us = rawDelayUs;
  rawDevice_.intf = BME68X_I2C_INTF;
  rawDevice_.intf_ptr = &address_;
  rawDevice_.amb_temp = 25;
  if (bme68x_init(&rawDevice_) != BME68X_OK) return false;
  // All five fields are assigned below. set_conf reads the register block itself.
  // This path is only a one-shot availability fallback. With no continuous
  // sample stream there is no useful IIR history, so filtering is disabled
  // and 1x oversampling minimizes awake/rail time for indoor room sensing.
  rawConfiguration_.filter = BME68X_FILTER_OFF;
  rawConfiguration_.odr = BME68X_ODR_NONE;
  rawConfiguration_.os_temp = BME68X_OS_1X;
  rawConfiguration_.os_hum = BME68X_OS_1X;
  rawConfiguration_.os_pres = BME68X_OS_1X;
  rawHeater_ = bme68x_heatr_conf{};
  rawHeater_.enable = BME68X_ENABLE;
  rawHeater_.heatr_temp = kRawHeaterTemperatureC;
  rawHeater_.heatr_dur = kRawHeaterDurationMs;
  rawReady_ = bme68x_set_conf(&rawConfiguration_, &rawDevice_) == BME68X_OK &&
              bme68x_set_heatr_conf(BME68X_FORCED_MODE, &rawHeater_,
                                    &rawDevice_) == BME68X_OK;
  return rawReady_;
}

bool Bme680Driver::beginBsec() {
  return bsec_.begin(BME68X_I2C_INTF, rawI2cRead, rawI2cWrite,
                     rawDelayUs, &address_, bsecLogicalMillis) &&
         bsec_.status >= BSEC_OK && bsec_.sensor.status >= BME68X_OK;
}

bool Bme680Driver::seedClockOverflowCounter() {
  const uint64_t absoluteMs = sensor::logicalTimeMs();
  // BSEC uses signed nanoseconds. Reject corrupt RTC values before replaying wraps.
  if (absoluteMs > INT64_MAX / 1000000LL) return false;
  const uint32_t wraps = static_cast<uint32_t>(absoluteMs >> 32U);
  clockOverride = true;
  for (uint32_t wrap = 0; wrap < wraps; ++wrap) {
    clockOverrideValue = UINT32_MAX;
    bsec_.getTimeMs();
    clockOverrideValue = 0;
    bsec_.getTimeMs();
  }
  clockOverrideValue = static_cast<uint32_t>(absoluteMs);
  bsec_.getTimeMs();
  clockOverride = false;
  return true;
}

void Bme680Driver::restoreState() {
  if (!rtcBsecState.stateValid) {
    return;
  }
  if (!bsec_.setState(rtcBsecState.state)) {
    SENSOR_LOG_PRINTF("[BME680] Discarded BSEC state, status %d\n",
                      static_cast<int>(bsec_.status));
    rtcBsecState.stateValid = false;
    rtcBsecState.calibrationReady = false;
    rtcBsecState.calibrationElapsedSeconds = 0;
    rtcBsecState.lastValidIaqSeen = false;
    rtcBsecState.lastSavedAccuracy = 0;
    rtcBsecState.stabilizationStatusSeen = false;
    rtcBsecState.stabilizationFinished = false;
    rtcBsecState.runInStatusSeen = false;
    rtcBsecState.runInFinished = false;
    rtcBsecState.nextBsecCallLogicalMs = 0;
    calibrationElapsedAtBeginSeconds_ = 0;
    calibrationAwakeStartedMs_ = bootElapsedMs();
  } else {
    SENSOR_LOG_PRINTLN("[BME680] Restored saved BSEC learning state");
  }
}

EnvironmentalReading Bme680Driver::readMaintenance() {
  if (bsecReady_) {
    return readBsec();
  }
  EnvironmentalReading reading{};
  reading.sensorType = isBme688_
      ? lil::protocol::EnvironmentalSensorType::kBme688
      : lil::protocol::EnvironmentalSensorType::kBme680;
  return reading;
}

EnvironmentalReading Bme680Driver::read() {
  if (bsecReady_) {
    EnvironmentalReading bsecReading = readBsec();
    if (bsecReading.valid) {
      return bsecReading;
    }
  }
  // Use an awake forced conversion on the fallback path. Keep the original
  // acquisition deadline and the BSEC ULP schedule.
  AwakeGuard awake;
  if (!rawReady_ && !measurementBudgetExpired()) beginRaw();
  return readRaw();
}

EnvironmentalReading Bme680Driver::readBsec() {
  EnvironmentalReading reading{};
  reading.sensorType = isBme688_
      ? lil::protocol::EnvironmentalSensorType::kBme688
      : lil::protocol::EnvironmentalSensorType::kBme680;
  if (!bsecReady_) {
    return reading;
  }

  const bsecOutputs* outputs = nullptr;
  int64_t newestTimestampNs = INT64_MIN;
  const uint32_t startedMs = millis();
  for (;;) {
    if (measurementBudgetExpired()) return reading;
    bool ran = false;
    {
      // Boost to 160 MHz for BSEC2 do_steps floating-point math. The internal
      // forced-mode heater wait enters Light-sleep where CPU clocks are gated.
      CpuBoostGuard cpuBoost;
      ran = bsec_.run();
    }
    if (!ran || bsec_.status < BSEC_OK ||
        bsec_.sensor.status < BME68X_OK) {
      SENSOR_LOG_PRINTF(
          "[BME680] BSEC cycle produced no output (BSEC %d, sensor %d)\n",
          static_cast<int>(bsec_.status),
          static_cast<int>(bsec_.sensor.status));
      return reading;
    }
    const int64_t nextCallNs = bsec_.getNextCallNs();
    // Round the absolute schedule once. Subtracting an integer millisecond
    // time afterwards gives the same ceiling for the remaining delay.
    const uint64_t nextCallMs = nextCallNs > 0 ?
        lil::timing::usToMs(lil::timing::usToMs(static_cast<uint64_t>(nextCallNs) + 999999ULL)) : 0;
    if (nextCallMs != 0) {
      scheduleUpdated_ = true;
      rtcBsecState.nextBsecCallLogicalMs = nextCallMs;
    }
    if (bsec_.status > BSEC_OK || bsec_.sensor.status > BME68X_OK) {
      SENSOR_LOG_PRINTF("[BME680] BSEC warning %d, sensor warning %d\n",
                        static_cast<int>(bsec_.status),
                        static_cast<int>(bsec_.sensor.status));
    }

    outputs = bsec_.getOutputs();
    newestTimestampNs = INT64_MIN;
    if (outputs != nullptr) {
      // Reject a corrupt library result before indexing its fixed array. A
      // partial output cannot establish a coherent environmental reading.
      if (outputs->nOutputs > ARRAY_LEN(outputs->output)) return reading;
      for (unsigned index = 0; index < outputs->nOutputs; ++index) {
        newestTimestampNs =
            max(newestTimestampNs, outputs->output[index].time_stamp);
      }
    }
    const bool freshOutput =
        outputs != nullptr && outputs->nOutputs > 0 &&
        (!rtcBsecState.bsecOutputTimestampSeen ||
         newestTimestampNs > rtcBsecState.lastBsecOutputTimestampNs);
    if (freshOutput) {
      rtcBsecState.bsecOutputTimestampSeen = true;
      rtcBsecState.lastBsecOutputTimestampNs = newestTimestampNs;
      break;
    }
    outputs = nullptr;
    const uint32_t elapsedMs = millis() - startedMs;
    if (elapsedMs >= kBsecOutputTimeoutMs) {
      break;
    }
    // Bsec2::run() returning true only means that no library error occurred;
    // it does not promise that next_call was due or that do_steps produced an
    // output.  Poll for a bounded time while the rail is still powered.
    uint32_t waitMs = kBsecOutputPollMs;
    const int64_t nowMs = bsec_.getTimeMs();
    if (nowMs >= 0 && nextCallMs > static_cast<uint64_t>(nowMs)) {
      const uint64_t untilNextMs = nextCallMs - static_cast<uint64_t>(nowMs);
      if (untilNextMs > kBsecOutputTimeoutMs - elapsedMs) {
        // Do not burn energy waiting for a future ULP slot. The absolute
        // next_call is retained so the caller can power the rail down and
        // deep-sleep for only the remaining time.
        break;
      }
      waitMs = static_cast<uint32_t>(untilNextMs);
    }
    measurementWaitUs(
        min(waitMs, kBsecOutputTimeoutMs - elapsedMs) * 1000UL);
  }
  if (outputs == nullptr) {
    SENSOR_LOG_PRINTF(
        "[BME680] BSEC produced no fresh output within %lu ms\n",
        static_cast<unsigned long>(kBsecOutputTimeoutMs));
    return reading;
  }

  uint16_t present = 0;
  for (unsigned index = 0; index < outputs->nOutputs; ++index) {
    const bsecData& output = outputs->output[index];
    switch (output.sensor_id) {
      case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE:
        reading.temperatureC = output.signal;
        present |= lil::protocol::kTemperature;
        break;
      case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY:
        reading.humidityPercent = output.signal;
        present |= lil::protocol::kHumidity;
        break;
      case BSEC_OUTPUT_RAW_PRESSURE:
        reading.pressureHpa =
            lil::protocol::floatGreater(output.signal, 2000.0F)
                ? output.signal / 100.0F
                : output.signal;
        present |= lil::protocol::kPressure;
        break;
      case BSEC_OUTPUT_RAW_GAS:
        reading.gasResistanceOhms = output.signal;
        present |= lil::protocol::kGasResistance;
        break;
      case BSEC_OUTPUT_STATIC_IAQ:
        reading.iaq = output.signal;
        reading.iaqAccuracy = output.accuracy;
        present |= lil::protocol::kIaq;
        break;
      case BSEC_OUTPUT_STABILIZATION_STATUS:
        rtcBsecState.stabilizationStatusSeen = true;
        rtcBsecState.stabilizationFinished =
            lil::protocol::floatGreaterOrEqual(output.signal, 0.5F);
        break;
      case BSEC_OUTPUT_RUN_IN_STATUS:
        rtcBsecState.runInStatusSeen = true;
        rtcBsecState.runInFinished =
            lil::protocol::floatGreaterOrEqual(output.signal, 0.5F);
        break;
      default:
        break;
    }
  }

  validateEnvironment(reading, present);
  if ((present & lil::protocol::kIaq) && inRange(reading.iaq, 0.0F, 500.0F)) {
    reading.capabilities |= lil::protocol::kIaq;
    reading.iaqAccuracy = min(reading.iaqAccuracy, static_cast<uint8_t>(3));
    rtcBsecState.lastValidIaq = reading.iaq;
    rtcBsecState.lastValidIaqAccuracy = reading.iaqAccuracy;
    rtcBsecState.lastValidIaqSeen = true;
  } else {
    reading.iaqAccuracy = 0;
  }
  updateCalibrationStatus(reading);
  if (reading.valid) {
    saveState(reading.iaqAccuracy);
  }
  SENSOR_LOG_PRINTF(
      "[BME680] BSEC ULP: T=%.2f C, H=%.2f %%, P=%.1f hPa, "
      "gas=%.0f ohm, IAQ=%.1f, accuracy=%u, stabilization=%d, "
      "Run-in=%d\n",
      reading.temperatureC, reading.humidityPercent, reading.pressureHpa,
      reading.gasResistanceOhms, reading.iaq, reading.iaqAccuracy,
      rtcBsecState.stabilizationStatusSeen
          ? static_cast<int>(rtcBsecState.stabilizationFinished)
          : -1,
      rtcBsecState.runInStatusSeen
          ? static_cast<int>(rtcBsecState.runInFinished)
          : -1);
  return reading;
}

EnvironmentalReading Bme680Driver::readRaw() {
  EnvironmentalReading reading{};
  reading.sensorType = isBme688_
      ? lil::protocol::EnvironmentalSensorType::kBme688
      : lil::protocol::EnvironmentalSensorType::kBme680;
  reading.bme680RawFallback = true;
  if (measurementBudgetExpired() || !rawReady_ ||
      bme68x_set_conf(&rawConfiguration_, &rawDevice_) != BME68X_OK ||
      bme68x_set_heatr_conf(BME68X_FORCED_MODE, &rawHeater_, &rawDevice_) !=
          BME68X_OK ||
      bme68x_set_op_mode(BME68X_FORCED_MODE, &rawDevice_) != BME68X_OK) {
    SENSOR_LOG_PRINTLN("[BME680] Forced-mode configuration failed");
    updateCalibrationStatus(reading);
    return reading;
  }

  const uint32_t measurementUs =
      bme68x_get_meas_dur(BME68X_FORCED_MODE, &rawConfiguration_,
                          &rawDevice_) +
      static_cast<uint32_t>(rawHeater_.heatr_dur) * 1000UL +
      kRawMeasurementMarginUs;
  rawDelayUs(measurementUs, nullptr);

  bme68x_data data{};
  uint8_t fields = 0;
  for (uint8_t attempt = 0; attempt < 3; ++attempt) {
    if (attempt) measurementWaitUs(10000);
    if (measurementBudgetExpired()) break;
    const int8_t status = bme68x_get_data(BME68X_FORCED_MODE, &data, &fields, &rawDevice_);
    if (status < BME68X_OK) {
      SENSOR_LOG_PRINTF("[BME680] Read failed, Bosch status %d\n",
                        static_cast<int>(status));
      updateCalibrationStatus(reading);
      return reading;
    }
    if (fields) break;
  }
  if (fields == 0) {
    SENSOR_LOG_PRINTLN("[BME680] No new data after forced-mode measurement");
    updateCalibrationStatus(reading);
    return reading;
  }

  reading.temperatureC = data.temperature - temperatureOffsetC_;
  reading.humidityPercent = data.humidity;
  reading.pressureHpa = data.pressure / 100.0F;
  reading.gasResistanceOhms = data.gas_resistance;
  const bool heaterStable = (data.status & BME68X_HEAT_STAB_MSK) != 0;
  const bool gasReady = heaterStable && (data.status & BME68X_GASM_VALID_MSK);
  validateEnvironment(reading, kRequiredEnvironment | (gasReady ? lil::protocol::kGasResistance : 0));
  if (rtcBsecState.lastValidIaqSeen) {
    // Preserve the last real BSEC value for the local display.  The raw
    // fallback flag still marks it as stale, and the station deliberately
    // excludes it from cloud uploads until a fresh BSEC cycle succeeds.
    reading.iaq = rtcBsecState.lastValidIaq;
    reading.iaqAccuracy = rtcBsecState.lastValidIaqAccuracy;
    reading.capabilities |= lil::protocol::kIaq;
  }
  updateCalibrationStatus(reading);
  // Raw gas resistance is useful diagnostic data, but it is not Bosch Static
  // IAQ. Only a previously obtained BSEC value can supply the IAQ capability;
  // its raw-fallback flag marks the retained value as stale.
  SENSOR_LOG_PRINTF(
      "[BME680] Direct reading: %.2f C, %.2f %%, %.1f hPa, %.0f ohm "
      "(gas_valid=%u, heat_stable=%u; no substitute IAQ value)\n",
      reading.temperatureC, reading.humidityPercent, reading.pressureHpa,
      reading.gasResistanceOhms, (reading.capabilities & lil::protocol::kGasResistance) != 0, heaterStable);
  return reading;
}

void Bme680Driver::updateCalibrationStatus(EnvironmentalReading& reading) {
  const uint32_t elapsed = currentCalibrationElapsedSeconds();
  reading.iaqCalibrationElapsedMinutes = static_cast<uint16_t>(
      min(elapsed / 60UL, static_cast<uint32_t>(UINT16_MAX - 1U)));
  // Accuracy 1 is the first BSEC level that provides a usable learned IAQ
  // baseline. From this point onward the sensor remains in normal operation
  // while BSEC continues improving the accuracy in the background.
  if (!rtcBsecState.calibrationReady && reading.valid && !reading.bme680RawFallback &&
      (reading.capabilities & lil::protocol::kIaq) != 0 && reading.iaqAccuracy >= 1) {
    rtcBsecState.calibrationElapsedSeconds = elapsed;
    rtcBsecState.calibrationReady = true;
    saveCalibrationMetadata();
  }
  if (rtcBsecState.calibrationReady) {
    reading.iaqCalibrationPhase =
        reading.iaqAccuracy >= 3
            ? lil::protocol::IaqCalibrationPhase::kHighAccuracy
            : lil::protocol::IaqCalibrationPhase::kReady;
    reading.iaqCalibrationRemainingMinutes = 0;
    return;
  }
  constexpr uint32_t stabilizationSeconds = kUlpStabilizationSeconds;
  static_assert(stabilizationSeconds % 60 == 0);
  const bool bsecStillStabilizing =
      (rtcBsecState.stabilizationStatusSeen &&
       !rtcBsecState.stabilizationFinished) ||
      (rtcBsecState.runInStatusSeen && !rtcBsecState.runInFinished);
  if (elapsed < stabilizationSeconds || bsecStillStabilizing) {
    reading.iaqCalibrationPhase =
        lil::protocol::IaqCalibrationPhase::kStabilizing;
    reading.iaqCalibrationRemainingMinutes =
        elapsed < stabilizationSeconds
            ? static_cast<uint16_t>(
                  stabilizationSeconds / 60 - reading.iaqCalibrationElapsedMinutes)
            : lil::protocol::kCalibrationTimeUnknown;
    return;
  }
  reading.iaqCalibrationPhase =
      lil::protocol::IaqCalibrationPhase::kLearning;
  // BSEC accuracy depends on receiving both clean-air and polluted-air
  // stimuli. There is no honest fixed countdown after stabilization.
  reading.iaqCalibrationRemainingMinutes =
      lil::protocol::kCalibrationTimeUnknown;
}

void Bme680Driver::saveState(uint8_t iaqAccuracy) {
  if (!bsecReady_ || !bsec_.getState(rtcBsecState.state)) {
    return;
  }
  rtcBsecState.stateValid = true;
  const bool accuracyImproved = iaqAccuracy > rtcBsecState.lastSavedAccuracy;
  const uint64_t nowMs = logicalNowMs();
  const bool periodicSaveDue =
      nowMs >= rtcBsecState.lastNvsSaveLogicalMs &&
      nowMs - rtcBsecState.lastNvsSaveLogicalMs >= kNvsSaveIntervalMs;
  if ((accuracyImproved || periodicSaveDue) && ensureStateStore()) {
    if (stateStore_.save(rtcBsecState.state, sizeof(rtcBsecState.state))) {
      rtcBsecState.lastNvsSaveLogicalMs = nowMs;
      rtcBsecState.lastSavedAccuracy = iaqAccuracy;
      if (!rtcBsecState.calibrationReady) {
        rtcBsecState.calibrationElapsedSeconds =
            currentCalibrationElapsedSeconds();
      }
      saveCalibrationMetadata();
      SENSOR_LOG_PRINTF("[BME680] Saved BSEC state (accuracy %u)\n",
                        iaqAccuracy);
    }
  }
}

void Bme680Driver::saveCalibrationMetadata() {
  if (ensureStateStore()) {
    stateStore_.saveCalibration(rtcBsecState.calibrationElapsedSeconds,
                                rtcBsecState.calibrationReady);
  }
}

uint32_t Bme680Driver::currentCalibrationElapsedSeconds() const {
  const uint64_t awakeSeconds =
      lil::timing::usToMs(bootElapsedMs() - calibrationAwakeStartedMs_);
  return UINT32_MAX - calibrationElapsedAtBeginSeconds_ < awakeSeconds
             ? UINT32_MAX
             : calibrationElapsedAtBeginSeconds_ +
                   static_cast<uint32_t>(awakeSeconds);
}

void Bme680Driver::prepareForDeepSleep(uint32_t seconds, const Bme680Driver* active) {
  if (rtcBsecState.signature == kRtcSignature) {
    if (!rtcBsecState.calibrationReady) {
      const uint32_t elapsed = active && active->calibrationClockSeeded_
                                   ? active->currentCalibrationElapsedSeconds()
                                   : rtcBsecState.calibrationElapsedSeconds;
      rtcBsecState.calibrationElapsedSeconds =
          UINT32_MAX - elapsed < seconds ? UINT32_MAX : elapsed + seconds;
    }
  }
}

uint32_t Bme680Driver::recommendedSleepSeconds(
    uint32_t fallbackSeconds) const {
  if (!scheduleUpdated_ || rtcBsecState.signature != kRtcSignature ||
      rtcBsecState.nextBsecCallLogicalMs == 0) {
    return fallbackSeconds;
  }
  return lil::power::scheduledSleepSeconds(
      scheduleUpdated_, logicalNowMs(), rtcBsecState.nextBsecCallLogicalMs,
      fallbackSeconds);
}

bool Bme680Driver::clearInactiveState() {
  BsecStateStore store;
  if (!store.begin() || !store.clear()) return false;
  new (&rtcBsecState) BsecRtcState{};
  return true;
}

bool Bme680Driver::clearPersistentState() {
  // Do not acknowledge a reset while flash still contains the old baseline.
  // Keep the current learning usable when persistence is temporarily broken.
  if (!ensureStateStore() || !stateStore_.clear()) return false;
  new (&rtcBsecState) BsecRtcState{};
  bsecReady_ = rawReady_ = scheduleUpdated_ = calibrationClockSeeded_ = false;
  calibrationElapsedAtBeginSeconds_ = 0;
  calibrationAwakeStartedMs_ = bootElapsedMs();
  return true;
}

}  // namespace sensor
