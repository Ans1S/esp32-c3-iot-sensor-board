#include "sensor_config_store.h"
#include "station_assignment.h"

#include <esp_app_desc.h>
#include <esp_attr.h>
#include <string.h>

namespace sensor {

namespace {
constexpr char kNamespace[] = "lil_sensor";
constexpr char kConfigKey[] = "config";
constexpr char kFirmwareKey[] = "fw_sha";
constexpr uint32_t kMinSleepSeconds = 1;
constexpr uint32_t kMaxSleepSeconds = 86400;
constexpr uint32_t kRtcConfigSignature = 0x43464739UL;  // "CFG9"

struct RtcConfigCache {
  uint32_t signature = 0;
  uint8_t firmwareSha[32]{};
  SensorRuntimeConfig config{};
  bool persisted = false;
};

RTC_DATA_ATTR RtcConfigCache rtcConfigCache{};

// NVS versions 1..6 share revision through stationKnown. The sensor type
// moved by one byte each time a new flag was added. Calibration stayed at 28.
static_assert(kSensorConfigVersion == 6 && sizeof(SensorRuntimeConfig) == 36 &&
              offsetof(SensorRuntimeConfig, revision) == 8 &&
              offsetof(SensorRuntimeConfig, stationKnown) == 24 &&
              offsetof(SensorRuntimeConfig, provisioned) == 25 &&
              offsetof(SensorRuntimeConfig, bme680QuickStartComplete) == 26 &&
              offsetof(SensorRuntimeConfig, environmentalSensorType) == 27 &&
              offsetof(SensorRuntimeConfig, temperatureOffsetC) == 28 &&
              offsetof(SensorRuntimeConfig, batteryCalibrationFactor) == 32);

uint16_t decodeConfig(const uint8_t* blob, size_t stored, SensorRuntimeConfig& config) {
  uint32_t magic;
  uint16_t version;
  memcpy(&magic, blob, sizeof(magic));
  memcpy(&version, blob + sizeof(magic), sizeof(version));
  if (magic != kSensorConfigMagic || version < 1 || version > kSensorConfigVersion)
    return 0;
  const size_t expected = version == 1 ? 28 : version == 2 ? 32 : 36;
  if (stored != expected || blob[24] > 1 || (version >= 4 && blob[25] > 1) ||
      (version == 6 && blob[26] > 1)) return 0;

  auto* bytes = reinterpret_cast<uint8_t*>(&config);
  memcpy(bytes + 8, blob + 8, 17);
  config.provisioned = version >= 4 ? blob[25] != 0 : config.stationKnown;
  config.bme680QuickStartComplete = version < 6 || blob[26] != 0;
  if (version >= 2) {
    const size_t typeOffset = version < 4 ? 25 : version == 4 ? 26 : 27;
    config.environmentalSensorType =
        static_cast<lil::protocol::EnvironmentalSensorType>(blob[typeOffset]);
    memcpy(bytes + 28, blob + 28, stored - 28);
  }
  return version;
}

bool validSensorType(lil::protocol::EnvironmentalSensorType type) {
  return lil::protocol::isValidSensorType(type);
}

bool validRuntimeConfig(const SensorRuntimeConfig& config) {
  return config.magic == kSensorConfigMagic &&
         config.version == kSensorConfigVersion &&
         config.sleepSeconds >= kMinSleepSeconds &&
         config.sleepSeconds <= kMaxSleepSeconds && config.wifiChannel >= 1 &&
         config.wifiChannel <= 13 && config.txPowerQuarterDbm >= 8 &&
         config.txPowerQuarterDbm <= 84 &&
         validSensorType(config.environmentalSensorType) &&
         lil::protocol::validTemperatureOffset(config.temperatureOffsetC) &&
         lil::protocol::validBatteryCalibration(config.batteryCalibrationFactor);
}

bool configEquals(const SensorRuntimeConfig& a, const SensorRuntimeConfig& b) {
  // Skip the reserved word and compare calibration numerically (+0 equals -0).
  constexpr size_t first = offsetof(SensorRuntimeConfig, revision);
  constexpr size_t end = offsetof(SensorRuntimeConfig, temperatureOffsetC);
  return a.magic == b.magic && a.version == b.version &&
         memcmp(reinterpret_cast<const uint8_t*>(&a) + first,
                reinterpret_cast<const uint8_t*>(&b) + first, end - first) == 0 &&
         lil::protocol::floatEqual(a.temperatureOffsetC, b.temperatureOffsetC) &&
         lil::protocol::floatEqual(a.batteryCalibrationFactor, b.batteryCalibrationFactor);
}

SensorRuntimeConfig normalizedCopy(const SensorRuntimeConfig& source) {
  SensorRuntimeConfig config = source;
  config.reserved = 0;
  return config;
}

void updateRtcConfigCache(const uint8_t firmwareSha[32],
                          const SensorRuntimeConfig& config, bool persisted = true) {
  rtcConfigCache.signature = 0;
  memcpy(rtcConfigCache.firmwareSha, firmwareSha,
         sizeof(rtcConfigCache.firmwareSha));
  rtcConfigCache.config = config;
  rtcConfigCache.persisted = persisted;
  rtcConfigCache.signature = kRtcConfigSignature;
}
}

bool SensorConfigStore::ensurePreferencesOpen() {
  if (preferencesOpen_) {
    return true;
  }
  preferencesOpen_ = preferences_.begin(kNamespace, false);
  return preferencesOpen_;
}

bool SensorConfigStore::begin() {
  const esp_app_desc_t* description = esp_app_get_description();
  if (description == nullptr) {
    return false;
  }
  static_assert(sizeof(currentFirmwareSha_) ==
                    sizeof(description->app_elf_sha256),
                "Firmware SHA size changed");
  memcpy(currentFirmwareSha_, description->app_elf_sha256,
         sizeof(currentFirmwareSha_));

  if (rtcConfigCache.signature == kRtcConfigSignature &&
      memcmp(rtcConfigCache.firmwareSha, currentFirmwareSha_,
             sizeof(currentFirmwareSha_)) == 0 &&
      validRuntimeConfig(rtcConfigCache.config)) {
    lastStored_ = rtcConfigCache.config;
    hasStoredCopy_ = rtcConfigCache.persisted;
    rtcConfigAvailable_ = true;
    firmwareChanged_ = false;
    return true;
  }

  if (!ensurePreferencesOpen()) {
    return false;
  }
  uint8_t storedSha[sizeof(currentFirmwareSha_)];
  const bool sameFirmware =
      preferences_.getBytes(kFirmwareKey, storedSha, sizeof(storedSha)) ==
          sizeof(storedSha) &&
      memcmp(storedSha, currentFirmwareSha_, sizeof(storedSha)) == 0;
  firmwareChanged_ = !sameFirmware;
  if (firmwareChanged_) {
    // Firmware upgrades invalidate RTC data, not the persisted pairing. Keep
    // the previous schema readable so a bootloader rollback retains settings.
    if (preferences_.putBytes(kFirmwareKey, currentFirmwareSha_,
                              sizeof(currentFirmwareSha_)) !=
            sizeof(currentFirmwareSha_)) {
      return false;
    }
  }
  rtcConfigCache.signature = 0;
  return true;
}

SensorRuntimeConfig SensorConfigStore::load() {
  if (rtcConfigAvailable_) {
    return lastStored_;
  }

  SensorRuntimeConfig config{};
  bool migrated = false;
  if (!ensurePreferencesOpen()) {
    return config;
  }
  const size_t stored = preferences_.getBytesLength(kConfigKey);
  bool recognized = false;
  alignas(4) uint8_t blob[sizeof(config)];
  if (stored >= 28 && stored <= sizeof(blob)) {
    if (preferences_.getBytes(kConfigKey, blob, stored) != stored) return config;
    const uint16_t version = decodeConfig(blob, stored, config);
    recognized = version != 0;
    migrated = recognized && version != kSensorConfigVersion;
  }
  constexpr uint8_t emptyMac[6]{};
  // Salvage independent calibration and reporting settings from incomplete
  // legacy assignments. An unpaired node may retain a valid channel hint.
  if (recognized && !hasStationAssignment(config) &&
      (config.stationKnown || config.provisioned ||
       config.wifiChannel < 1 || config.wifiChannel > 13 ||
       memcmp(config.stationMac, emptyMac, sizeof(emptyMac)) != 0)) {
    config.stationKnown = config.provisioned = false;
    memset(config.stationMac, 0, sizeof(config.stationMac));
    if (config.wifiChannel < 1 || config.wifiChannel > 13) config.wifiChannel = 1;
    config.revision = 0;
    migrated = true;
  }
  if (!validRuntimeConfig(config)) {
    config = SensorRuntimeConfig{};
    recognized = migrated = false;
  }
  // The decoder leaves the reserved word at its zero default.
  lastStored_ = config;
  hasStoredCopy_ = recognized && (!migrated ||
      preferences_.putBytes(kConfigKey, &config, sizeof(config)) == sizeof(config));
  updateRtcConfigCache(currentFirmwareSha_, config, hasStoredCopy_);
  rtcConfigAvailable_ = true;
  return config;
}

bool SensorConfigStore::saveIfChanged(const SensorRuntimeConfig& config) {
  if (!validRuntimeConfig(config) ||
      ((config.stationKnown || config.provisioned) && !hasStationAssignment(config))) return false;
  if (hasStoredCopy_ && configEquals(lastStored_, config)) {
    return true;
  }
  const SensorRuntimeConfig clean = normalizedCopy(config);
  if (!ensurePreferencesOpen() ||
      preferences_.putBytes(kConfigKey, &clean, sizeof(clean)) !=
      sizeof(clean)) {
    return false;
  }
  lastStored_ = clean;
  hasStoredCopy_ = true;
  updateRtcConfigCache(currentFirmwareSha_, clean);
  rtcConfigAvailable_ = true;
  return true;
}

bool SensorConfigStore::factoryReset() {
  if (!ensurePreferencesOpen() || !preferences_.clear()) return false;
  // Re-store the running firmware digest so the next wake after factory reset
  // does not trigger a redundant NVS write for firmware-change detection.
  (void)preferences_.putBytes(kFirmwareKey, currentFirmwareSha_,
                              sizeof(currentFirmwareSha_));
  rtcConfigCache.signature = 0;
  hasStoredCopy_ = false;
  rtcConfigAvailable_ = false;
  return true;
}

}  // namespace sensor
