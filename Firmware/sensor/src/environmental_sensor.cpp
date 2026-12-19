#include "environmental_sensor.h"

#include <Wire.h>
#ifdef ESP_PLATFORM
#include <esp_attr.h>
#endif

#include "hardware_profile.h"
#include "i2c_bytes.h"
#include "lil_protocol.h"
#include <sensor_log.h>
#include "measurement_budget.h"
#include "low_power_wait.h"

namespace sensor {

namespace {
EnvironmentalReading emptyReading(lil::protocol::EnvironmentalSensorType type, bool valid) {
  EnvironmentalReading reading{};
  reading.sensorType = type;
  reading.valid = valid;
  return reading;
}

struct MeasurementWindow {
  MeasurementWindow() { beginMeasurementBudget(); }
  ~MeasurementWindow() { endMeasurementBudget(); }
  MeasurementWindow(const MeasurementWindow&) = delete;
  MeasurementWindow& operator=(const MeasurementWindow&) = delete;
};

constexpr uint32_t kSensorPowerUpMs = 12;
// CCS811 datasheet DS000459 specifies t_START <= 20 ms after power-on reset;
// allow 100 ms for breakout RC reset circuits and LDO settling before I2C access.
constexpr uint32_t kCcs811PowerUpMs = 100;
constexpr uint32_t kPowerCycleOffMs = 100;
constexpr uint32_t kPowerCycleRecoveryMs = 200;
constexpr uint8_t kChipIdRegister = 0xD0;
constexpr uint8_t kBme68xVariantRegister = 0xF0;
constexpr uint8_t kBmp280ChipId = 0x58;
constexpr uint8_t kBme280ChipId = 0x60;
constexpr uint8_t kBme680ChipId = 0x61;
constexpr uint8_t kBme688VariantId = 0x01;
constexpr uint8_t kAddresses[] = {0x76, 0x77};
#ifdef ESP_PLATFORM
constexpr uint32_t kRtcProbeHintMagic = 0x50524231UL;  // "PRB1"
struct RtcProbeHint {
  uint32_t magic;
  lil::protocol::EnvironmentalSensorType type;
  uint8_t address;
};
RTC_DATA_ATTR RtcProbeHint rtcProbeHint{};
#endif
bool probeImu(uint8_t& detectedAddress) {
  for (uint8_t address : {uint8_t(0x6A), uint8_t(0x6B)}) {
    if (measurementBudgetExpired()) break;
    uint8_t id;
    if (readRegister8<Wire>(address, 0x0F, &id, 1) && id == 0x6C) {
      detectedAddress = address;
      return true;
    }
  }
  return false;
}

void releaseI2cPins() {
  // Wire.end() alone does not guarantee that internal pull-ups are disabled.
  pinMode(static_cast<uint8_t>(kHardware.sdaPin), INPUT);
  pinMode(static_cast<uint8_t>(kHardware.sclPin), INPUT);
}
}

bool EnvironmentalSensor::begin(
    PowerController& power,
    lil::protocol::EnvironmentalSensorType requestedType,
    float temperatureOffsetC, StartMode mode) {
  startMode_ = mode;
  const bool restartingActiveSensor = initialized_;
  if (power_ != nullptr) end();
  power_ = &power;
  requestedType_ = requestedType;
  detectedType_ = lil::protocol::EnvironmentalSensorType::kAutoDetect;
  initialized_ = false;
  recoveryUsed_ = false;
  beginMeasurementBudget();
  // Release the previous bus/driver before a live type change. Normal BME
  // wakes already start with their rail off and keep the 12 ms fast path.
  if (restartingActiveSensor) measurementWaitUs(kPowerCycleOffMs * 1000UL);
  if (requestedType == lil::protocol::EnvironmentalSensorType::kDisabled) {
    detectedType_ = lil::protocol::EnvironmentalSensorType::kDisabled;
    initialized_ = true;
    return true;
  }
  power_->sensorPower(true);
  const uint32_t powerUpMs =
      requestedType == lil::protocol::EnvironmentalSensorType::kCcs811
          ? kCcs811PowerUpMs
          : kSensorPowerUpMs;
  measurementWaitUs(powerUpMs * 1000UL);
  SENSOR_LOG_PRINTLN("Attempt 1: initial rail power-up and probe");
  initialized_ = startBusAndSensor(requestedType, temperatureOffsetC);
  if (!initialized_ && !measurementBudgetExpired()) {
    AwakeGuard awake;
    initialized_ = restartSensor(requestedType, temperatureOffsetC);
  }
  if (!initialized_) {
    SENSOR_LOG_PRINTLN(
        "[I2C] Selected sensor unavailable after power cycle; check type, address and switched supply");
    end();
  }
  return initialized_;
}

bool EnvironmentalSensor::startBusAndSensor(
    lil::protocol::EnvironmentalSensorType requestedType, float temperatureOffsetC) {
  // V4 has 5.1 kOhm pull-ups on the switched rail. At 400 kHz the 300 ns
  // rise-time limit leaves only about 69 pF of bus capacitance. Slow Bosch
  // measurements do not need that marginal fast-mode timing.
  // The MAX30102's 25 Hz, six-byte FIFO frames fit comfortably at 100 kHz.
  // Keep its bus in standard mode for external modules and the V4 pull-ups.
  const bool isCcs811 =
      requestedType == lil::protocol::EnvironmentalSensorType::kCcs811;
  const uint32_t busHz = isCcs811 ? 50000 :
      (requestedType == lil::protocol::EnvironmentalSensorType::kLsm6dsox ||
       requestedType == lil::protocol::EnvironmentalSensorType::kTmp117 ? 400000 : 100000);
  if (!Wire.begin(static_cast<int>(kHardware.sdaPin),
                  static_cast<int>(kHardware.sclPin), busHz)) {
    SENSOR_LOG_PRINTLN("[I2C] Bus initialization failed");
    return false;
  }
  Wire.setTimeOut(isCcs811 ? 100 : 20);
  return startDetectedSensor(requestedType, temperatureOffsetC);
}

bool EnvironmentalSensor::restartSensor(
    lil::protocol::EnvironmentalSensorType type, float temperatureOffsetC) {
  SENSOR_LOG_PRINTLN("Attempt 2: rail power cycle and probe");
  recoveryUsed_ = true;
  Wire.end();
  releaseI2cPins();
  power_->sensorPower(false);
  measurementWaitUs(kPowerCycleOffMs * 1000UL);
  if (measurementBudgetExpired()) {
    SENSOR_LOG_PRINTLN("Attempt 2: measurement deadline reached with rail off");
    return false;
  }
  power_->sensorPower(true);
  measurementWaitUs(kPowerCycleRecoveryMs * 1000UL);
  if (measurementBudgetExpired()) {
    SENSOR_LOG_PRINTLN("Attempt 2: measurement deadline reached after rail power-up");
    return false;
  }
  detectedType_ = lil::protocol::EnvironmentalSensorType::kAutoDetect;
  return startBusAndSensor(type, temperatureOffsetC);
}

EnvironmentalReading EnvironmentalSensor::readForReport(float temperatureOffsetC) {
  const auto type = detectedType_;
  auto result = read();
  SENSOR_LOG_PRINTF("Report read: initialized=%d valid=%d retryAlreadyUsed=%d budgetExpired=%d\n",
           int(initialized_), int(result.valid), int(recoveryUsed_), int(measurementBudgetExpired()));
  if (result.valid || !initialized_ || recoveryUsed_ || measurementBudgetExpired() ||
      (type == lil::protocol::EnvironmentalSensorType::kCcs811 &&
       result.extended.airQuality.errorId == 0x08U) ||
      (type != lil::protocol::EnvironmentalSensorType::kBme280 &&
       type != lil::protocol::EnvironmentalSensorType::kBmp280 &&
       type != lil::protocol::EnvironmentalSensorType::kBme680 &&
       type != lil::protocol::EnvironmentalSensorType::kBme688 &&
       !lil::protocol::hasExtendedPayload(type))) return result;

  // A successful chip ID and configuration do not guarantee a valid conversion.
  // Re-read calibration and acquire a fresh sample within the original deadline.
  {
    AwakeGuard awake;
    initialized_ = restartSensor(type, temperatureOffsetC);
    if (initialized_) result = read();
    SENSOR_LOG_PRINTF("Attempt 2: initialized=%d freshValid=%d reusedFirst=%d\n",
             int(initialized_), int(initialized_ && result.valid), int(!initialized_));
  }
  if (!initialized_) {
    detectedType_ = type;
    end();
  }
  return result;
}

lil::protocol::EnvironmentalSensorType EnvironmentalSensor::probeSensorType(
    uint8_t& detectedAddress) const {
  using Type = lil::protocol::EnvironmentalSensorType;
  const Type requested = requestedType_;
  detectedAddress = 0;
#ifdef ESP_PLATFORM
  // Fast-path: on AutoDetect warm wakes, probe the last confirmed sensor type
  // first to skip up to 10+ NACK transactions across absent I2C addresses.
  if (requested == Type::kAutoDetect && !recoveryUsed_ &&
      rtcProbeHint.magic == kRtcProbeHintMagic) {
    const Type hint = rtcProbeHint.type;
    if ((hint == Type::kTmp117 || hint == Type::kMax30102) &&
        PrecisionSensors::probe(hint, detectedAddress)) {
      return hint;
    }
    if (lil::protocol::hasExtendedPayload(hint) && hint != Type::kCcs811 &&
        ExtendedSensors::probe(hint, detectedAddress)) {
      return hint;
    }
    if (hint == Type::kLsm6dsox && probeImu(detectedAddress)) {
      return hint;
    }
    if (hint == Type::kBme280 || hint == Type::kBmp280 ||
        hint == Type::kBme680 || hint == Type::kBme688) {
      uint8_t chipId = 0;
      if (readRegister8<Wire>(rtcProbeHint.address, kChipIdRegister, &chipId, 1)) {
        if ((hint == Type::kBme280 && chipId == kBme280ChipId) ||
            (hint == Type::kBmp280 && chipId == kBmp280ChipId)) {
          detectedAddress = rtcProbeHint.address;
          return hint;
        }
        if ((hint == Type::kBme680 || hint == Type::kBme688) &&
            chipId == kBme680ChipId) {
          uint8_t variant = 0;
          if (readRegister8<Wire>(rtcProbeHint.address, kBme68xVariantRegister, &variant, 1) &&
              ((hint == Type::kBme688 && variant == kBme688VariantId) ||
               (hint == Type::kBme680 && variant == 0))) {
            detectedAddress = rtcProbeHint.address;
            return hint;
          }
        }
      }
    }
    rtcProbeHint.magic = 0;
  }
#endif
  if ((requested == Type::kTmp117 || requested == Type::kMax30102) &&
      PrecisionSensors::probe(requested, detectedAddress)) return requested;
  if (lil::protocol::hasExtendedPayload(requested) &&
      ExtendedSensors::probe(requested, detectedAddress)) {
    return requested;
  }
  // Prefer an explicitly selected IMU; otherwise preserve Bosch-first auto detection.
  if (requested == Type::kLsm6dsox && probeImu(detectedAddress)) return requested;
  auto firstBoschType = Type::kAutoDetect;
  uint8_t firstBoschAddress = 0;
  for (const uint8_t address : kAddresses) {
    if (measurementBudgetExpired()) return Type::kAutoDetect;
    uint8_t chipId;
    if (!readRegister8<Wire>(address, kChipIdRegister, &chipId, 1)) {
      SENSOR_LOG_PRINTF("[I2C] Bosch probe failed: address=0x%02X\n", address);
      continue;
    }
    SENSOR_LOG_PRINTF("[I2C] Bosch probe: address=0x%02X chip_id=0x%02X\n", address, chipId);
    auto type = Type::kAutoDetect;
    if (chipId == kBme680ChipId) {
      uint8_t variant;
      if (!readRegister8<Wire>(address, kBme68xVariantRegister, &variant, 1)) continue;
      if (variant != 0 && variant != kBme688VariantId) continue;
      type = (variant == kBme688VariantId)
                 ? Type::kBme688
                 : Type::kBme680;
    } else if (chipId == kBme280ChipId) {
      type = Type::kBme280;
    } else if (chipId == kBmp280ChipId) {
      type = Type::kBmp280;
    }
    if (type == Type::kAutoDetect) continue;
    if (requested == Type::kAutoDetect ||
        requested == type) {
      detectedAddress = address;
      return type;
    }
    // An explicitly selected Bosch type may occupy the other I2C address.
    // Remember a positive mismatch, but search both before rejecting it.
    if (firstBoschAddress == 0) {
      firstBoschAddress = address;
      firstBoschType = type;
    }
  }
  if (firstBoschAddress != 0) {
    detectedAddress = firstBoschAddress;
    return firstBoschType;
  }
  if (requested != Type::kLsm6dsox && probeImu(detectedAddress)) return Type::kLsm6dsox;
  for (auto type : {Type::kTmp117, Type::kMax30102}) {
    if (requested == type) continue;
    if (measurementBudgetExpired()) return Type::kAutoDetect;
    if (PrecisionSensors::probe(type, detectedAddress)) return type;
  }
  for (auto type : {Type::kAs7341,
                    Type::kVl53l1x,
                    Type::kCcs811}) {
    if (requested == type) continue;
    if (measurementBudgetExpired()) return Type::kAutoDetect;
    if (type == Type::kCcs811 &&
        requested == Type::kAutoDetect &&
        !recoveryUsed_) {
      // Recovery has already waited 200 ms with the rail on.
      measurementWaitUs((kCcs811PowerUpMs - kSensorPowerUpMs) * 1000UL);
    }
    if (ExtendedSensors::probe(type, detectedAddress)) return type;
  }
  return Type::kAutoDetect;
}

bool EnvironmentalSensor::startDetectedSensor(
    lil::protocol::EnvironmentalSensorType requestedType,
    float temperatureOffsetC) {
  uint8_t address = 0;
  if (measurementBudgetExpired()) return false;
  const auto detected = probeSensorType(address);
  if (detected == lil::protocol::EnvironmentalSensorType::kAutoDetect) {
    return false;
  }
#ifdef ESP_PLATFORM
  rtcProbeHint.type = detected;
  rtcProbeHint.address = address;
  rtcProbeHint.magic = kRtcProbeHintMagic;
#endif
  if (requestedType != lil::protocol::EnvironmentalSensorType::kAutoDetect &&
      requestedType != detected) {
    detectedType_ = detected;
    return false;
  }
  // Only identify live devices here. The acquisition owner configures the
  // hardware at the first window (SW2 only for the optical sensor).
  if ((startMode_ == StartMode::PairedWake && lil::protocol::isLiveSensor(detected)) ||
      (startMode_ == StartMode::Discovery &&
       detected == lil::protocol::EnvironmentalSensorType::kMax30102)) {
    driver_.emplace<std::monostate>();
    detectedType_ = detected;
    return true;
  }
  return beginType(detected, address, temperatureOffsetC);
}

bool EnvironmentalSensor::beginType(
    lil::protocol::EnvironmentalSensorType type, uint8_t address,
    float temperatureOffsetC) {
  // Auto-detect starts the bus at 100 kHz for Bosch/MAX30102 safety; upgrade
  // to 400 kHz Fast Mode once LSM6DSOX or TMP117 is confirmed.
  if (requestedType_ == lil::protocol::EnvironmentalSensorType::kAutoDetect &&
      (type == lil::protocol::EnvironmentalSensorType::kLsm6dsox ||
       type == lil::protocol::EnvironmentalSensorType::kTmp117)) {
    Wire.setClock(lil::timing::kI2cHz);
  }
  bool started = false;
  if (type == lil::protocol::EnvironmentalSensorType::kTmp117 ||
      type == lil::protocol::EnvironmentalSensorType::kMax30102) {
    auto* prec = std::get_if<PrecisionSensors>(&driver_);
    if (!prec) prec = &driver_.emplace<PrecisionSensors>();
    started = prec->begin(type, address);
  } else if (type == lil::protocol::EnvironmentalSensorType::kLsm6dsox) {
    auto* imu = std::get_if<Lsm6dsoxDriver>(&driver_);
    if (!imu) imu = &driver_.emplace<Lsm6dsoxDriver>();
    started = imu->begin(address);
  } else if (type == lil::protocol::EnvironmentalSensorType::kBme280 ||
             type == lil::protocol::EnvironmentalSensorType::kBmp280) {
    auto* bme = std::get_if<Bme280Driver>(&driver_);
    if (!bme) bme = &driver_.emplace<Bme280Driver>();
    started = bme->begin(address);
  } else if (type == lil::protocol::EnvironmentalSensorType::kBme680 ||
             type == lil::protocol::EnvironmentalSensorType::kBme688) {
    auto* bme = std::get_if<Bme680Driver>(&driver_);
    if (!bme) bme = &driver_.emplace<Bme680Driver>();
    started = bme->begin(address, temperatureOffsetC,
                         type == lil::protocol::EnvironmentalSensorType::kBme688);
  } else if (lil::protocol::hasExtendedPayload(type)) {
    auto* ext = std::get_if<ExtendedSensors>(&driver_);
    if (!ext) ext = &driver_.emplace<ExtendedSensors>();
    started = ext->begin(type, address);
  }
  if (started) {
    detectedType_ = type;
  }
  return started;
}

bool EnvironmentalSensor::setCcs811Interval(uint32_t reportSeconds) {
  auto* ext = std::get_if<ExtendedSensors>(&driver_);
  if (!initialized_ || !ext) return false;
  MeasurementWindow window;
  return ext->setCcs811Interval(reportSeconds);
}

EnvironmentalReading EnvironmentalSensor::readContinuous() {
  if (!initialized_) {
    return emptyReading(detectedType_ == lil::protocol::EnvironmentalSensorType::kAutoDetect
                            ? requestedType_
                            : detectedType_,
                        false);
  }
  MeasurementWindow window;
  return read();
}

EnvironmentalReading EnvironmentalSensor::readMaintenance() {
  if (initialized_ && !measurementBudgetExpired() &&
      lil::protocol::isBoschGasSensor(detectedType_)) {
    if (auto* bme = std::get_if<Bme680Driver>(&driver_)) {
      return bme->readMaintenance();
    }
  }
  return read();
}

EnvironmentalReading EnvironmentalSensor::read(bool pollFirst) {
  if (initialized_) {
    if (auto* imu = std::get_if<Lsm6dsoxDriver>(&driver_)) {
      if (detectedType_ == lil::protocol::EnvironmentalSensorType::kLsm6dsox) return imu->read(pollFirst);
    }
    if (auto* prec = std::get_if<PrecisionSensors>(&driver_)) {
      if (detectedType_ == lil::protocol::EnvironmentalSensorType::kTmp117 ||
          detectedType_ == lil::protocol::EnvironmentalSensorType::kMax30102) {
        return prec->read(pollFirst);
      }
    }
  }
  if (requestedType_ == lil::protocol::EnvironmentalSensorType::kDisabled) {
    return emptyReading(requestedType_, true);
  }
  if (!initialized_ || measurementBudgetExpired()) {
    const auto type = detectedType_ == lil::protocol::EnvironmentalSensorType::kAutoDetect
                          ? requestedType_ : detectedType_;
    return emptyReading(type, false);
  }
  if (lil::protocol::isBoschGasSensor(detectedType_)) {
    if (auto* bme = std::get_if<Bme680Driver>(&driver_)) return bme->read();
  }
  if (lil::protocol::hasExtendedPayload(detectedType_)) {
    if (auto* ext = std::get_if<ExtendedSensors>(&driver_)) return ext->read();
  }
  if (auto* bme = std::get_if<Bme280Driver>(&driver_)) return bme->read();
  return EnvironmentalReading{};
}

void EnvironmentalSensor::end() {
  if (!power_) return;
  Wire.end();
  releaseI2cPins();
  power_->sensorPower(false);
  power_ = nullptr;
  initialized_ = false;
  endMeasurementBudget();
}

void EnvironmentalSensor::prepareForDeepSleep(
    uint32_t seconds, lil::protocol::EnvironmentalSensorType activeType) {
  if (lil::protocol::isBoschGasSensor(detectedType_) ||
      lil::protocol::isBoschGasSensor(activeType)) {
    Bme680Driver::prepareForDeepSleep(seconds, std::get_if<Bme680Driver>(&driver_));
  }
}

uint32_t EnvironmentalSensor::bme680RecommendedSleepSeconds(
    uint32_t fallbackSeconds) const {
  if (const auto* bme = std::get_if<Bme680Driver>(&driver_)) {
    return bme->recommendedSleepSeconds(fallbackSeconds);
  }
  return fallbackSeconds;
}

bool EnvironmentalSensor::clearIaqState(bool resetRunningCcs811) {
  ExtendedSensors::clearCcs811Baseline();
  if (resetRunningCcs811 && initialized_ &&
      detectedType_ == lil::protocol::EnvironmentalSensorType::kCcs811) {
    auto* ext = std::get_if<ExtendedSensors>(&driver_);
    MeasurementWindow window;
    if (!ext || !ext->resetCcs811()) return false;
  }
  if (auto* bme = std::get_if<Bme680Driver>(&driver_)) {
    return bme->clearPersistentState();
  }
  return Bme680Driver::clearInactiveState();
}

lil::protocol::EnvironmentalSensorType EnvironmentalSensor::detectedType()
    const {
  return detectedType_;
}

}  // namespace sensor
