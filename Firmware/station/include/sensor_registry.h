#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "app_config.h"
#include "config_store.h"
#include "lil_protocol.h"
#include "recording_protocol.h"
#include "paged_history.h"

namespace station {

constexpr uint32_t kHistoryWindowSeconds = 24UL * 60UL * 60UL;

struct LiveSample {
  uint32_t receivedMs = 0;
  alignas(4) lil::protocol::TelemetryPayload telemetry{};
};
constexpr size_t liveHistoryCapacity(lil::protocol::EnvironmentalSensorType type) {
  using Type = lil::protocol::EnvironmentalSensorType;
  switch (type) {
    case Type::kLsm6dsox: return 60000 / lil::protocol::liveHistoryIntervalMs(Type::kLsm6dsox) + 1;
    case Type::kMax30102: return 60000 / lil::protocol::liveHistoryIntervalMs(Type::kMax30102) + 1;
    default: return 60000 / lil::protocol::liveHistoryIntervalMs(Type::kTmp117) + 1;
  }
}
constexpr size_t kLiveCapacity = liveHistoryCapacity(lil::protocol::EnvironmentalSensorType::kLsm6dsox);

struct SensorRuntime {
  alignas(4) lil::protocol::TelemetryPayload telemetry{};
  int8_t stationRssi = 0;
  uint64_t lastSeenMonotonicMs = 0;
  uint32_t lastSeenMs = 0, receivedIntervalMs = 0;
  uint32_t lastSequence = 0;
  uint32_t receivedPackets = 0;
  uint32_t measurementRevision = 0;
  lil::recording::Status recording{};
  bool hasRecordingStatus = false;
  bool hasTelemetry = false;
  bool hasPersistedTelemetry = false;
  bool hasSequence = false;
  int8_t sensorTxPowerQuarterDbm = 52;
  uint8_t strongSignalSamples = 0;
  uint8_t weakSignalSamples = 0;
  bool txPowerInitialized = false;
  bool configPersistencePending = false;
  bool storageInitializationPending = false;
};

struct SetupSensor {
  float temperatureOffsetC, batteryCalibrationFactor;
  lil::protocol::EnvironmentalSensorType reported;
};

struct SensorSettingsSnapshot {
  float temperatureOffsetC, batteryCalibrationFactor;
  uint32_t revision, appliedRevision, thingSpeakChannelId;
  uint16_t batteryMillivolts;
  lil::protocol::EnvironmentalSensorType reported;
  bool batteryValid;
  char thingSpeakWriteKey[sizeof(SensorConfig::thingSpeakWriteKey)];
};

struct HistorySource {
  lil::protocol::EnvironmentalSensorType configured, reported;
  bool batteryProtection;
};

struct SensorView {
  SensorConfig config{};
  SensorRuntime runtime{};
  MotionReference motionReference{};
};

inline bool commissioningConfirmed(const SensorConfig& config, const SensorRuntime& runtime) {
  return config.provisioned && !(config.pendingFlags & (kAwaitingProvisioningAck | kSensorCommandFlags)) &&
         runtime.hasTelemetry && !(runtime.telemetry.flags & lil::protocol::kDiscoveryBeacon) &&
         runtime.telemetry.appliedConfigRevision == config.revision;
}

struct DiscoveryView {
  uint8_t mac[6];
  char name[sizeof(SensorConfig::name)];
  uint32_t sleepSeconds;
  uint8_t sensorType, configuredType, pcbVersion, operatingMode;
  bool provisioned, confirmed, measured, resetPending;
};

class SensorRegistry {
 public:
  ~SensorRegistry();
  bool begin(ConfigStore& store, uint32_t defaultSleepSeconds, PagedHistory* paged = nullptr);
  void resetForFactory();
  PagedHistory* normalHistory() const { return paged_; }
  void flushHistory() { if (paged_) paged_->flushDue(); }
  void flushAllHistory() { if (paged_) paged_->flushAll(); }
  size_t liveHistory(const uint8_t mac[6], LiveSample* output, size_t capacity,
                     const uint32_t* afterMs = nullptr) const;
  bool registerTelemetry(const uint8_t mac[6], uint32_t sequence,
                         const lil::protocol::TelemetryPayload& telemetry,
                         int8_t rssi, SensorConfig& responseConfig,
                         int8_t& txPowerQuarterDbm, bool& duplicate,
                         uint32_t& generation);
  bool persistTelemetry(const uint8_t mac[6], uint32_t sequence,
                        const lil::protocol::TelemetryPayload& telemetry,
                        int8_t rssi, uint32_t generation, uint32_t receivedAt);
  size_t views(SensorView* output, size_t capacity) const;
  size_t discoveryViews(DiscoveryView* output, size_t capacity) const;
  void openEnrollmentWindow();
  bool updateConfig(const uint8_t mac[6], const String& name,
                    uint32_t sleepSeconds, uint32_t channelId,
                    const String& writeKey, bool uploadEnabled,
                    const ThingSpeakFieldMapping& fields,
                    uint8_t thingSpeakProfileSlot,
                    lil::protocol::EnvironmentalSensorType sensorType,
                    float temperatureOffsetC,
                    float batteryCalibrationFactor);
  bool setThingSpeakChannel(const uint8_t mac[6], uint32_t channelId,
                            const String& writeKey,
                            uint8_t thingSpeakProfileSlot = 0xFF);
  bool syncThingSpeakProfile(uint8_t slot,
                             const ThingSpeakChannelProfile& profile);
  bool removeThingSpeakProfile(uint8_t slot);
  bool requestFactoryReset(const uint8_t mac[6]);
  bool requestIaqCalibrationReset(const uint8_t mac[6]);
  bool deleteSensor(const uint8_t mac[6], bool pendingOnly = false);
  bool setMotionReference(const uint8_t mac[6], bool clear);
  bool channelShared(uint32_t channelId) const;
  bool generationMatches(const uint8_t mac[6], uint32_t generation) const;
  bool contains(const uint8_t mac[6]) const;
  bool provisioned(const uint8_t mac[6], uint32_t* generation = nullptr) const;
  bool findConfig(const uint8_t mac[6], SensorConfig& output,
                  uint32_t* generation = nullptr) const;
  bool cloudUploadMatches(const uint8_t mac[6], uint32_t generation,
                          uint32_t channelId, const char* writeKey,
                          const ThingSpeakFieldMapping& fields) const;
  bool historySource(const uint8_t mac[6], HistorySource& source) const;
  bool unprovisionedSensor(const uint8_t mac[6], SetupSensor& output) const;
  bool settingsSnapshot(const uint8_t mac[6], SensorSettingsSnapshot& output) const;
  bool findView(const uint8_t mac[6], SensorView& output) const;
  bool pendingRecordingSession(const uint8_t mac[6], uint64_t& session) const;
  void updateRecording(const uint8_t mac[6], const lil::recording::Status& status);
  bool needsPersistence(const uint8_t mac[6]) const;
  size_t history(const uint8_t mac[6], HistorySample* output,
                 size_t capacity, uint32_t* bucketSeconds = nullptr) const;
  size_t historyCapacity(const uint8_t mac[6]) const;
  uint32_t historyRevision(const uint8_t mac[6]) const;
  static bool parseMac(const String& text, uint8_t output[6]);

 private:
  bool updateProfileBindings(uint8_t slot, const ThingSpeakChannelProfile* profile);
  void copyViewLocked(size_t index, SensorView& output) const;
  int findIndexLocked(const uint8_t mac[6]) const;
  int allocateIndexLocked(const uint8_t mac[6]);
  int identityIndexLocked(const uint8_t mac[6]) const;
  int rememberIdentityLocked(const uint8_t mac[6], const char* name,
                             SensorIdentity* previous = nullptr);
  bool saveAndCommitConfig(size_t index, uint16_t previousFlags, const SensorConfig& config);
  void commitConfigLocked(size_t index, uint16_t previousFlags,
                          const SensorConfig& saved);
  bool recordHistoryLocked(size_t index,
                           const lil::protocol::TelemetryPayload& telemetry,
                           uint32_t bucketSeconds, uint32_t receivedAt);
  bool loadHistoryLocked(size_t index);
  bool loadLegacyHistoryV2Locked(size_t index, uint32_t desiredBucketSeconds);
  bool loadLegacyHistoryV3Locked(size_t index, uint32_t desiredBucketSeconds,
                                 uint16_t capacity, uint32_t revision);
  bool configureHistoryLocked(size_t index, uint32_t bucketSeconds,
                              bool preserveSamples,
                              bool persistImmediately = true);
  bool persistHistoryLocked(size_t index);
  bool persistHistorySampleLocked(size_t index, size_t slot);
  static void updateTxPowerLocked(SensorRuntime& current, int8_t rssi, uint8_t pcbVersion);
  SensorIdentity* ensureIdentitiesScratchLocked();

  struct LatestTelemetry {
    uint32_t magic = 0;
    uint8_t protocolVersion = 0;
    lil::protocol::TelemetryPayload telemetry{};
    int8_t stationRssi = 0;
  };
  struct LatestTelemetryV2 {
    LatestTelemetry base{};
    uint32_t crc32 = 0;
  };

  struct StoredHistory {
    uint32_t revision = 0;
    uint32_t bucketSeconds = 0;
    size_t capacity = 0;
    HistorySample* samples = nullptr;
  };

  ConfigStore* store_ = nullptr;
  PagedHistory* paged_ = nullptr;
  uint32_t defaultSleepSeconds_ = 600;
  int64_t enrollmentUntilUs_ = 0;
  mutable SemaphoreHandle_t mutex_ = nullptr;
  mutable SemaphoreHandle_t storageMutex_ = nullptr;
  uint32_t generations_[kMaxSensors]{};
  SensorConfig configs_[kMaxSensors]{};
  SensorConfig storageConfigScratch_[kMaxSensors]{};
  SensorIdentity identities_[kMaxSensorIdentities]{};
  SensorIdentity* identitiesScratch_ = nullptr;
  bool pagedConfigDirty_ = false;
  SensorRuntime runtime_[kMaxSensors]{};
  StoredHistory history_[kMaxSensors]{};
  struct LiveHistory {
    LiveSample* samples = nullptr;
    size_t head = 0, count = 0, capacity = 0;
    uint64_t lastSampleMonotonicMs = 0;
  };
  LiveHistory live_[kMaxSensors]{};
};

}  // namespace station
