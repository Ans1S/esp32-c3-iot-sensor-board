#include <Arduino.h>
#include <memory>
#include <new>

#include <esp_random.h>
#include <esp_timer.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

#include "adc_reader.h"
#include "live_acquisition.h"
#include "recording_store.h"
#include "ota_client.h"
#include "environmental_sensor.h"
#include "espnow_transport.h"
#include "hardware_profile.h"
#include "lil_protocol.h"
#include "power_controller.h"
#include "radio_benchmark.h"
#include "sensor_config_store.h"
#include "station_assignment.h"
#include "sensor_log.h"
#include "sleep_controller.h"
#include "logical_clock.h"
#include "low_power_wait.h"
#include "power_policy.h"
#include "power_options.h"
#include "precision_cadence.h"

namespace {
// Discovery is deliberately limited to sensors which have not been added to a
// station yet. Configured nodes only use short recovery wakes for a bounded
// initialization attempt, then resume their energy-saving measurement interval.
constexpr uint32_t kRtcSignature = 0x52544346UL;  // "RTCF"
constexpr uint32_t kPairingMeasurementSeconds = 5UL * 60UL;
constexpr uint32_t kAssistedWindowMs = 45000;
constexpr uint32_t kAssistedCooldownMs = 600000;
constexpr uint8_t kAssistedWakeBudget = 3;
constexpr uint32_t kInitialSleepPhaseWindowMs = 1000UL;
constexpr uint8_t kRecoveryChannelsPerReport = 3;
constexpr uint8_t kSensorStartAttempts = 3;
constexpr uint32_t kSensorRecoverySleepSeconds = 5;
// Coalesce a scheduled BME680/BME688 report with the just-completed BSEC ULP
// cycle when the report deadline falls within 15 seconds, eliminating a second
// wake, second V4 ADC settle and second 320 C raw-fallback heater pulse.
constexpr uint64_t kBme680ReportCoalesceMs = 15000ULL;

struct RtcState {
  uint32_t signature;
  uint32_t bootCount;
  uint32_t sequence;
  uint32_t acknowledgedResetRevision;
  uint8_t resetStationMac[6];
  uint8_t assistedWakesRemaining;
  int8_t lastStationRssi;
  uint64_t assistedWindowStartedMs;
  uint64_t lastReportLogicalMs;
  uint64_t discoveryStartedMs;
  uint64_t pairingMeasurementMs;
  uint16_t initialSleepPhaseMs;
  uint8_t nextRecoveryChannel;
  bool initialSleepPhaseApplied;
  bool fullChannelRecoveryPending;
  sensor::EnvironmentalReading cachedEnvironment;
  sensor::BatteryReading cachedBattery;
  bool hasAttemptedReport;
  bool hasPairingSnapshot;
  bool batteryPaused;
  bool sensorRecoveryPending;
  uint8_t sensorStartAttemptsRemaining;
  lil::protocol::EnvironmentalSensorType lastSensorType;
};

RTC_DATA_ATTR RtcState rtcState{};

sensor::SensorConfigStore configStore;
sensor::SensorRuntimeConfig runtimeConfig;
sensor::PowerController powerController;
sensor::AdcReader adcReader;
sensor::EnvironmentalSensor environmentalSensor;
sensor::EspNowTransport espNowTransport;
bool rtcStateInitializedThisBoot = false;

enum class OperatingMode : uint8_t {
  kDiscovery,
  kEnergySaving,
};

OperatingMode operatingMode(const sensor::SensorRuntimeConfig& config) {
  // Only a complete, persisted station assignment may enable the short radio
  // path. Any incomplete or cleared assignment safely falls back to discovery.
  return sensor::hasStationAssignment(config) ? OperatingMode::kEnergySaving
                                             : OperatingMode::kDiscovery;
}

uint64_t logicalNowMs() {
  return sensor::logicalTimeMs();
}

void initializeRtcState() {
  rtcStateInitializedThisBoot = false;
  if (rtcState.signature != kRtcSignature) {
    // Construct in retained memory without a full-size temporary on the boot stack.
    new (&rtcState) RtcState{};
    rtcState.discoveryStartedMs = logicalNowMs();
    rtcState.sequence = esp_random();
    rtcState.initialSleepPhaseMs = static_cast<uint16_t>(
        esp_random() % (kInitialSleepPhaseWindowMs + 1UL));
    rtcState.nextRecoveryChannel = 1;
    rtcState.sensorRecoveryPending = true;
    rtcState.sensorStartAttemptsRemaining = kSensorStartAttempts;
    rtcState.signature = kRtcSignature;
    rtcStateInitializedThisBoot = true;
  }
  ++rtcState.bootCount;
  ++rtcState.sequence;
}

uint8_t takeNextRecoveryChannel(uint8_t savedChannel) {
  for (uint8_t checked = 0; checked < 13; ++checked) {
    if (rtcState.nextRecoveryChannel < 1 ||
        rtcState.nextRecoveryChannel > 13) {
      rtcState.nextRecoveryChannel = 1;
    }
    const uint8_t candidate = rtcState.nextRecoveryChannel;
    rtcState.nextRecoveryChannel =
        rtcState.nextRecoveryChannel == 13
            ? 1
            : static_cast<uint8_t>(rtcState.nextRecoveryChannel + 1);
    if (candidate != savedChannel) {
      return candidate;
    }
  }
  return savedChannel;
}

bool applyStationConfig(const lil::protocol::ConfigResponsePayload& response) {
  if (response.wifiChannel < 1 || response.wifiChannel > 13 ||
      !sensor::usableStationMac(response.stationMac)) return false;
  const uint32_t revision = response.revision;
  if ((response.flags & lil::protocol::kFactoryReset) != 0) {
    if (!revision) return false;
    if (rtcState.acknowledgedResetRevision == revision &&
        memcmp(rtcState.resetStationMac, response.stationMac, 6) == 0) return false;
    if (!sensor::RecordingStore::clearForReset() ||
        !environmentalSensor.clearIaqState() || !configStore.factoryReset()) {
      SENSOR_LOG_PRINTLN("[CONFIG] Factory reset could not be persisted; retrying on the next report");
      return false;
    }
    espNowTransport.end();
    rtcState.acknowledgedResetRevision = revision;
    memcpy(rtcState.resetStationMac, response.stationMac, 6);
    rtcState.initialSleepPhaseMs = static_cast<uint16_t>(
        esp_random() % (kInitialSleepPhaseWindowMs + 1UL));
    rtcState.initialSleepPhaseApplied = false;
    rtcState.nextRecoveryChannel = 1;
    rtcState.fullChannelRecoveryPending = false;
    rtcState.discoveryStartedMs = logicalNowMs();
    rtcState.assistedWindowStartedMs = 0;
    rtcState.assistedWakesRemaining = 0;
    rtcState.pairingMeasurementMs = 0;
    rtcState.hasPairingSnapshot = false;
    new (&rtcState.cachedEnvironment) sensor::EnvironmentalReading{};
    rtcState.cachedBattery = {};
    rtcState.batteryPaused = false;
    rtcState.hasAttemptedReport = false;
    rtcState.sensorRecoveryPending = true;
    rtcState.sensorStartAttemptsRemaining = kSensorStartAttempts;
    rtcState.lastSensorType =
        lil::protocol::EnvironmentalSensorType::kAutoDetect;
    sensor::SleepController::deepSleep(1, powerController);
  }

  const bool iaqResetRequested =
      (response.flags & lil::protocol::kResetIaqCalibration) != 0 &&
      revision != runtimeConfig.revision;

  const bool sensorTypeValid =
      lil::protocol::isValidSensorType(response.sensorType);
  if (response.sleepIntervalSeconds >= 1 &&
      response.sleepIntervalSeconds <= 86400 &&
      sensorTypeValid && lil::protocol::validTemperatureOffset(response.temperatureOffsetC) &&
      lil::protocol::validBatteryCalibration(response.batteryCalibrationFactor)) {
    const bool newProvisioned = response.provisioned != 0;
    const bool provisioningChanged = runtimeConfig.provisioned != newProvisioned;
    auto candidate = runtimeConfig;
    candidate.revision = revision;
    candidate.wifiChannel = response.wifiChannel;
    candidate.txPowerQuarterDbm = constrain(response.txPowerQuarterDbm, 8, 84);
    if (newProvisioned) {
      candidate.sleepSeconds = response.sleepIntervalSeconds;
      candidate.environmentalSensorType = response.sensorType;
      candidate.temperatureOffsetC = response.temperatureOffsetC;
      candidate.batteryCalibrationFactor = response.batteryCalibrationFactor;
    } else {
      // A pending station supplies a channel hint. Its old type and interval
      // must not override automatic module detection or restart discovery.
      candidate.environmentalSensorType = lil::protocol::EnvironmentalSensorType::kAutoDetect;
    }
    const bool sensorTypeChanged =
        runtimeConfig.environmentalSensorType != candidate.environmentalSensorType;
    const bool measurementChanged = sensorTypeChanged || provisioningChanged ||
        runtimeConfig.sleepSeconds != candidate.sleepSeconds ||
        !lil::protocol::floatEqual(runtimeConfig.temperatureOffsetC,
                                   candidate.temperatureOffsetC);
    candidate.provisioned = newProvisioned;
    candidate.stationKnown = newProvisioned;
    candidate.bme680QuickStartComplete = true;
    if (newProvisioned) memcpy(candidate.stationMac, response.stationMac, 6);
    else memset(candidate.stationMac, 0, sizeof(candidate.stationMac));
    // Reset commands must finish durably before their revision can be ACKed,
    // including after reboot. A later config-write failure may repeat the reset,
    // but can never advertise an unsuccessful reset as completed.
    // Replacing or removing the module must also work when its I2C bus is lost.
    const bool resetRunningSensor = iaqResetRequested && !sensorTypeChanged &&
                                    !provisioningChanged && newProvisioned;
    if ((iaqResetRequested || sensorTypeChanged || provisioningChanged) &&
        !environmentalSensor.clearIaqState(resetRunningSensor)) {
      SENSOR_LOG_PRINTLN("[CONFIG] IAQ state could not be cleared; keeping the previous revision");
      return false;
    }
    // A telemetry revision acknowledges durable settings. Keep the previous
    // revision when NVS fails so the station retries the command.
    if (!configStore.saveIfChanged(candidate)) {
      SENSOR_LOG_PRINTLN("[CONFIG] Settings could not be persisted; keeping the previous revision");
      return false;
    }
    if (!newProvisioned) {
      rtcState.fullChannelRecoveryPending = false;
      rtcState.nextRecoveryChannel = 1;
    } else if (provisioningChanged) {
      rtcState.fullChannelRecoveryPending = true;
      rtcState.nextRecoveryChannel = 1;
    }
    if (newProvisioned &&
        (response.flags & lil::protocol::kStationChannelStable) != 0) {
      rtcState.fullChannelRecoveryPending = false;
    }
    // Compatibility field in the persisted V6 layout. ULP-only operation has
    // no separate quick-start phase.
    runtimeConfig = candidate;
    if (measurementChanged) {
      // Discovery refreshes both cached values before reading an invalid snapshot.
      rtcState.hasPairingSnapshot = false;
      rtcState.sensorRecoveryPending = true;
      rtcState.sensorStartAttemptsRemaining = kSensorStartAttempts;
      if (sensorTypeChanged) rtcState.lastSensorType = lil::protocol::EnvironmentalSensorType::kAutoDetect;
    }
    if (newProvisioned || memcmp(rtcState.resetStationMac, response.stationMac, 6) == 0) {
      rtcState.acknowledgedResetRevision = 0;
    }
    return measurementChanged;
  }
  return false;
}

// The one-time window lets the operator press SW2 after the boot straps
// have latched. The rail stays off while a paired cold boot waits.
bool releaseAssignmentWithButton() {
  pinMode(9, INPUT_PULLUP);
  const uint32_t bootMs = millis();
  if (digitalRead(9) != LOW && bootMs < 1000) {
    sensor::lowPowerSensorWaitUs((1000 - bootMs) * 1000U);
  }
  if (digitalRead(9) != LOW) {
    pinMode(9, INPUT);
    return false;
  }
  const uint32_t started = millis();
  while (digitalRead(9) == LOW) {
    if (millis() - started >= 10000) {
      pinMode(9, INPUT);
      return false;
    }
    sensor::lowPowerSensorWaitUs(50000);
  }
  pinMode(9, INPUT);
  if (millis() - started < 5000) return false;
  auto candidate = runtimeConfig;
  candidate.stationKnown = candidate.provisioned = false;
  candidate.revision = 0;
  candidate.environmentalSensorType = lil::protocol::EnvironmentalSensorType::kAutoDetect;
  memset(candidate.stationMac, 0, sizeof(candidate.stationMac));
  if (!configStore.saveIfChanged(candidate)) return false;
  runtimeConfig = candidate;
  rtcState.signature = 0;
  initializeRtcState();
  return true;
}

void updatePacketBattery(lil::protocol::TelemetryPacket& packet,
                         const sensor::BatteryReading& battery) {
  packet.payload.batteryMillivolts = battery.millivolts;
  packet.payload.capabilities &= ~lil::protocol::kBattery;
  packet.payload.flags &= ~lil::protocol::kBatteryReadFailed;
  if (battery.valid) packet.payload.capabilities |= lil::protocol::kBattery;
  else packet.payload.flags |= lil::protocol::kBatteryReadFailed;
}

// Keep word alignment visible to the C3 compiler during preparation. The
// transport takes the packed base packet and never sends the trailing padding.
struct alignas(4) LocalTelemetryPacket : lil::protocol::TelemetryPacket {};

void prepareTelemetryPacket(LocalTelemetryPacket& packet,
    const sensor::EnvironmentalReading& environment,
    const sensor::BatteryReading& battery,
    lil::protocol::SensorOperatingMode operatingMode) {
  packet.header = {};
  uint16_t flags = 0;
  // A broadcast reaches unrelated stations whose revision counters can coincide.
  // Send a reset receipt only in a directed exchange with the issuing station.
  packet.payload.appliedConfigRevision = operatingMode == lil::protocol::SensorOperatingMode::kDiscovery
      ? 0 : runtimeConfig.revision;
  packet.payload.bootCount = rtcState.bootCount;
  packet.payload.capabilities = environment.capabilities |
                                (battery.valid ? lil::protocol::kBattery : 0);
  if (sensor::kHardware.pcbVersion == 4) {
    packet.payload.capabilities |= lil::protocol::kPcbV4PowerGates;
  }
  if (!environment.valid) {
    flags |= lil::protocol::kSensorReadFailed;
  }
  if (!battery.valid) {
    flags |= lil::protocol::kBatteryReadFailed;
  }
  // The packed V5 suffix is contiguous in both objects. Check every boundary.
  using Reading = sensor::EnvironmentalReading;
  using Payload = lil::protocol::TelemetryPayload;
  constexpr size_t suffix = offsetof(Payload, motion);
  static_assert(offsetof(Reading, motion) == 0 &&
                offsetof(Reading, pulse) == offsetof(Payload, pulse) - suffix &&
                offsetof(Reading, live) == offsetof(Payload, live) - suffix &&
                offsetof(Reading, motionFeedback) == offsetof(Payload, motionFeedback) - suffix &&
                offsetof(Reading, extended) == offsetof(Payload, extended) - suffix &&
                offsetof(Reading, valid) == sizeof(Payload) - suffix);
  memcpy(reinterpret_cast<uint8_t*>(&packet.payload) + suffix, &environment, sizeof(Payload) - suffix);
  packet.payload.temperatureC = environment.temperatureC;
  packet.payload.humidityPercent = environment.humidityPercent;
  packet.payload.pressureHpa = environment.pressureHpa;
  packet.payload.iaq = environment.iaq;
  packet.payload.gasResistanceOhms = environment.gasResistanceOhms;
  packet.payload.batteryMillivolts = battery.millivolts;
  packet.payload.pcbVersion = sensor::kHardware.pcbVersion;
  packet.payload.operatingMode = operatingMode;
  packet.payload.lastStationRssi = rtcState.lastStationRssi;
  packet.payload.sensorType = environment.sensorType;
  packet.payload.iaqAccuracy = environment.iaqAccuracy;
  packet.payload.iaqCalibrationPhase = environment.iaqCalibrationPhase;
  packet.payload.iaqCalibrationElapsedMinutes =
      environment.iaqCalibrationElapsedMinutes;
  packet.payload.iaqCalibrationRemainingMinutes =
      environment.iaqCalibrationRemainingMinutes;
  if (operatingMode == lil::protocol::SensorOperatingMode::kDiscovery) {
    flags |= lil::protocol::kDiscoveryBeacon;
  }
  if (environment.bme680RawFallback && environment.valid) {
    flags |= lil::protocol::kBme680RawFallback;
  }
  if ((environment.capabilities & lil::protocol::kIaq) != 0 &&
      environment.iaqAccuracy < 1) {
    flags |= lil::protocol::kIaqCalibrating;
  }
  if (runtimeConfig.environmentalSensorType !=
          lil::protocol::EnvironmentalSensorType::kAutoDetect &&
      runtimeConfig.environmentalSensorType !=
          lil::protocol::EnvironmentalSensorType::kDisabled &&
      environment.sensorType != lil::protocol::EnvironmentalSensorType::kAutoDetect &&
      environment.sensorType != runtimeConfig.environmentalSensorType) {
    flags |= lil::protocol::kSensorTypeMismatch;
  }
  packet.payload.flags = flags;
  // Payload preparation is separate from wire serialization. The transport
  // chooses the compatible length, refreshes ages and finalizes each send.
  packet.header.sequence = rtcState.sequence;
}

LocalTelemetryPacket makeTelemetryPacket(
    const sensor::EnvironmentalReading& environment,
    const sensor::BatteryReading& battery,
    lil::protocol::SensorOperatingMode operatingMode) {
  LocalTelemetryPacket packet{};
  prepareTelemetryPacket(packet, environment, battery, operatingMode);
  return packet;
}

bool batteryProtectionRequired(const sensor::BatteryReading& battery) {
  return lil::power::batteryProtectionRequired(rtcState.batteryPaused,
      battery.valid, battery.millivolts, SENSOR_LOW_BATTERY_PAUSE_MV,
      SENSOR_LOW_BATTERY_RESUME_MARGIN_MV);
}

[[noreturn]] void reportBatteryAndSleep(const sensor::BatteryReading& battery) {
  rtcState.batteryPaused = true;
  rtcState.hasPairingSnapshot = false;
  powerController.prepareForDeepSleep();
  // No sensor initialization, cached measurements, OTA download, channel scan
  // or configuration command may turn this into a normal measurement wake.
  ++rtcState.sequence;
  if (operatingMode(runtimeConfig) == OperatingMode::kEnergySaving &&
      espNowTransport.begin()) {
    LocalTelemetryPacket packet{};
    packet.payload.appliedConfigRevision = runtimeConfig.revision;
    packet.payload.bootCount = rtcState.bootCount;
    packet.payload.capabilities = battery.valid ? lil::protocol::kBattery : 0;
    if (sensor::kHardware.pcbVersion == 4) {
      packet.payload.capabilities |= lil::protocol::kPcbV4PowerGates;
    }
    packet.payload.flags = lil::protocol::kBatteryProtectionActive |
        (battery.valid ? 0 : lil::protocol::kBatteryReadFailed);
    packet.payload.batteryMillivolts = battery.millivolts;
    packet.payload.pcbVersion = sensor::kHardware.pcbVersion;
    packet.payload.operatingMode =
        lil::protocol::SensorOperatingMode::kBatteryProtection;
    packet.payload.lastStationRssi = rtcState.lastStationRssi;
    packet.payload.sensorType = runtimeConfig.environmentalSensorType ==
        lil::protocol::EnvironmentalSensorType::kAutoDetect
            ? rtcState.lastSensorType
            : runtimeConfig.environmentalSensorType;
    packet.header.sequence = rtcState.sequence;
    // One bounded reporting window on the saved channel, even if the station
    // is offline. A failed delivery must not trigger an early retry wake.
    WCH_RADIO_BENCHMARK_BEGIN();
    const auto exchange = espNowTransport.exchangeLpChannel(
        packet, runtimeConfig, runtimeConfig.wifiChannel);
    WCH_RADIO_BENCHMARK_FINISH(true, packet, exchange);
    if (exchange.configReceived) {
      rtcState.lastStationRssi = exchange.stationRssi;
      sensor::confirmOtaBootAfterContact();
    }
    espNowTransport.end();
  }
  rtcState.lastReportLogicalMs = logicalNowMs();
  rtcState.hasAttemptedReport = true;
  SENSOR_LOG_PRINTLN("[POWER] Battery protection: sensors off, next report in 24 hours");
  sensor::finishOtaBootGuard();
  sensor::SleepController::deepSleep(kBatteryProtectionSleepSeconds, powerController);
}

void advanceLiveAges(lil::protocol::LiveReading& live, uint64_t elapsedMs) {
  if (!elapsedMs) return;
  // Bound once so even after long pauses the ten additions fit in 32 bits.
  const uint32_t elapsed = elapsedMs > 65534 ? 65534 : uint32_t(elapsedMs);
  const auto advance = [elapsed](uint16_t age) -> uint16_t {
    if (age == UINT16_MAX) return age;
    const uint32_t updated = elapsed + age;
    return updated > 65534 ? 65534 : uint16_t(updated);
  };
  live.acquisitionAgeMs = advance(live.acquisitionAgeMs);
  live.estimateAgeMs = advance(live.estimateAgeMs);
  for (auto& frame : live.optical) frame.ageMs = advance(frame.ageMs);
}

// Normal precision snapshots and manual sessions have independent clocks.
// Environmental sleep / BSEC paths never allocate or initialize these objects.
struct LiveModeState {
  sensor::RecordingStore recordings;
  sensor::LiveAcquisition acquisition;
  LocalTelemetryPacket latest{};
  LocalTelemetryPacket outgoing{};
  sensor::ExchangeResult exchange{};
  sensor::LiveCapture capture{};
  alignas(4) lil::recording::UploadPacket upload{};
};

[[gnu::noinline]] [[noreturn]] void runLiveMode(sensor::BatteryReading battery) {
  const auto activeType = environmentalSensor.detectedType();
  std::unique_ptr<LiveModeState> state(new (std::nothrow) LiveModeState);
  if (!state) {
    sensor::finishOtaBootGuard();
    sensor::SleepController::deepSleep(5, powerController);
  }
  auto& recordings = state->recordings;
  auto& acquisition = state->acquisition;
  auto& latest = state->latest;
  auto& outgoing = state->outgoing;
  auto& exchange = state->exchange;
  auto& capture = state->capture;
  auto& upload = state->upload;
  sensor::pushLowPowerWaitInhibit();
  recordings.begin(activeType);
  if (!acquisition.begin(environmentalSensor, powerController, activeType,
                         runtimeConfig.temperatureOffsetC)) {
    sensor::popLowPowerWaitInhibit();
    sensor::finishOtaBootGuard();
    sensor::SleepController::deepSleep(5, powerController);
  }
  const auto mode = activeType == lil::protocol::EnvironmentalSensorType::kLsm6dsox ?
      lil::protocol::SensorOperatingMode::kContinuousMotion : lil::protocol::SensorOperatingMode::kContinuousPrecision;
  acquisition.normal(runtimeConfig.sleepSeconds);
  const uint32_t startedAt = millis();
  uint32_t handledPresses = 0, lastTelemetry = startedAt - 5000, lastStatus = startedAt - 1000;
  uint32_t lastBattery = startedAt, batteryStarted = 0, lastOta = startedAt - 30000;
  uint32_t lastRecovery = startedAt;
  lil::timing::RetryBackoff radioBackoff, syncBackoff;
  uint8_t consecutiveLiveFailures = 0;
  bool batteryPending = false, radioReady = espNowTransport.begin(), haveLatest = false, haveMeasurement = false;
  uint64_t latestCapturedMs = 0;
  auto collect = [&]() {
    while (acquisition.take(capture)) {
      ++rtcState.sequence;
      prepareTelemetryPacket(latest, capture.reading, battery, capture.recording ? mode :
          lil::protocol::SensorOperatingMode::kEnergySaving);
      latestCapturedMs = capture.capturedMs; haveLatest = haveMeasurement = true;
      if (capture.recording && recordings.recording() &&
          !recordings.append(capture.capturedMs, latest.payload)) acquisition.stop();
    }
  };
  auto waitForAcquisitionRelease = [&](bool collectPending) {
    const uint32_t started = millis();
    while (acquisition.active()) {
      if (collectPending) collect();
      if (uint32_t(millis() - started) >= 10000) {
        // Do not cut power while a stuck task may still own I2C. Restart so
        // startup can release the rail and recheck battery protection.
        SENSOR_LOG_PRINTLN("[LIVE] Acquisition did not release; restarting");
        esp_restart();
      }
      delay(1);
    }
  };
  auto stopAcquisition = [&]() {
    acquisition.stop();
    waitForAcquisitionRelease(true);
    collect();
    if (recordings.recording()) recordings.stop();
  };
#ifdef ESP_PLATFORM
  uint8_t syncBurstCount = 0;
  bool stationSupportsBatch = false;
  bool batchFallbackActive = false;
  std::unique_ptr<uint8_t[]> batchWireBuf;
#endif
  bool firstHeartbeat = true;
  for (;;) {
    const uint32_t currentPresses = acquisition.presses();
    if (handledPresses != currentPresses) {
      const uint32_t delta = currentPresses - handledPresses;
      handledPresses = currentPresses;
      if (recordings.recording()) {
        stopAcquisition();
        acquisition.normal(runtimeConfig.sleepSeconds);
        lastStatus = millis() - 1000;
      } else if (delta & 1U) {
        acquisition.stop();
        waitForAcquisitionRelease(false);
        while (acquisition.take(capture)) {}
        if (recordings.start()) acquisition.start();
        else acquisition.normal(runtimeConfig.sleepSeconds);
        lastStatus = millis() - 1000;
      }
    }
    collect();
    uint32_t now = millis();
    if (radioReady && espNowTransport.sendStalled(now, 5000)) {
      espNowTransport.end();
      radioReady = espNowTransport.begin();
    }
    if (!batteryPending && now - lastBattery >=
        (SENSOR_LOW_BATTERY_PAUSE_MV > 0 ? 10000UL : 60000UL)) {
      adcReader.startBatteryMeasurement(); batteryStarted = now; batteryPending = true;
    }
    if (batteryPending && now - batteryStarted >= sensor::kHardware.adcSettleMs) {
      battery = adcReader.finishBatteryMeasurement(runtimeConfig.batteryCalibrationFactor);
      batteryPending = false; lastBattery = now;
      if constexpr (SENSOR_LOW_BATTERY_PAUSE_MV > 0) {
        if (batteryProtectionRequired(battery)) {
          // Preserve hysteresis across a watchdog restart while waiting for
          // the acquisition task to release the rail.
          rtcState.batteryPaused = true;
          stopAcquisition();
          if (radioReady) { espNowTransport.end(); radioReady = false; }
          sensor::popLowPowerWaitInhibit();
          reportBatteryAndSleep(battery);
        }
      }
    }
    // Scale idle keepalive heartbeats to the configured interval (capped at
    // 60 s) when not recording or syncing, avoiding 720 Wi-Fi cold starts/hr.
    const bool liveIdle = !recordings.recording() && !recordings.pendingSync();
    const uint32_t heartbeatMs = liveIdle
        ? constrain(runtimeConfig.sleepSeconds * 1000UL, 5000UL, 60000UL)
        : 5000UL;
    if (radioBackoff.ready(now) &&
        (firstHeartbeat || haveLatest || now - lastTelemetry >= heartbeatMs)) {
      firstHeartbeat = false;
      if (!radioReady) radioReady = espNowTransport.begin();
      const bool recording = recordings.recording();
      const auto operatingMode = recording ? mode : lil::protocol::SensorOperatingMode::kEnergySaving;
      if (!haveMeasurement) {
        // collect() has drained the queue. Reuse its scratch space for the idle report.
        auto& idle = *new (&capture.reading) sensor::EnvironmentalReading{};
        idle.sensorType = activeType;
        idle.valid = true;
        prepareTelemetryPacket(outgoing, idle, battery, operatingMode);
      } else {
        outgoing = latest;
        const uint64_t nowMs64 = lil::timing::signedUsToMs(esp_timer_get_time());
        if (nowMs64 > latestCapturedMs) advanceLiveAges(outgoing.payload.live, nowMs64 - latestCapturedMs);
        if (!haveLatest) {
          outgoing.payload.live.flags &= ~(lil::protocol::kLiveSampleFresh |
              lil::protocol::kLiveEstimateFresh | lil::protocol::kLiveGap);
          outgoing.payload.live.count = 0;
          outgoing.payload.motion.fifoOverrun = 0;
        }
        outgoing.payload.operatingMode = operatingMode;
        updatePacketBattery(outgoing, battery);
        outgoing.payload.appliedConfigRevision = runtimeConfig.revision;
      }
      outgoing.header.sequence = ++rtcState.sequence;
      haveLatest = false; lastTelemetry = now;
      const bool trialBoot = sensor::otaBootPending();
      const bool liveStreaming = recording && !trialBoot;
      WCH_RADIO_BENCHMARK_BEGIN();
      if (radioReady) {
        exchange = espNowTransport.exchange(outgoing, runtimeConfig, trialBoot,
                                            liveStreaming, false, consecutiveLiveFailures);
      } else {
        exchange = {};
      }
      // A successful MAC delivery confirms the channel even if the station
      // is too busy to return its application response.
      if (radioReady && !exchange.configReceived && !exchange.delivered &&
          (!liveStreaming || consecutiveLiveFailures >= 2) &&
          now - lastRecovery >= 5000) {
        lastRecovery = now;
        const uint8_t recoveryChannel =
            takeNextRecoveryChannel(runtimeConfig.wifiChannel);
        exchange = espNowTransport.exchangeLpChannel(outgoing, runtimeConfig,
            recoveryChannel, true);
        if (exchange.delivered && !exchange.configReceived) {
          runtimeConfig.wifiChannel = recoveryChannel;
          configStore.saveIfChanged(runtimeConfig);
        }
      }
      WCH_RADIO_BENCHMARK_FINISH(radioReady, outgoing, exchange);
      if (exchange.configReceived) {
        rtcState.lastStationRssi = exchange.stationRssi;
#ifdef ESP_PLATFORM
        stationSupportsBatch =
            (exchange.config.flags & lil::protocol::kStationRecordBatchSupported) != 0;
        if (stationSupportsBatch) batchFallbackActive = false;
#endif
        // Confirm an OTA trial boot on first station contact even if a manual
        // recording is running or the periodic OTA check is not due yet.
        sensor::confirmOtaBootAfterContact();
        if ((exchange.config.flags & lil::protocol::kFactoryReset) != 0) {
          stopAcquisition();
          if (radioReady) { espNowTransport.end(); radioReady = false; }
          applyStationConfig(exchange.config);
          // A partial erase invalidates the open journal. Reopen on a later
          // wake and retry the still-unacknowledged station command.
          sensor::SleepController::deepSleep(60, powerController);
        } else {
          const auto previousType = runtimeConfig.environmentalSensorType;
          const float previousOffset = runtimeConfig.temperatureOffsetC;
          applyStationConfig(exchange.config);
          acquisition.setNormalInterval(runtimeConfig.sleepSeconds);
          if (!runtimeConfig.provisioned ||
              runtimeConfig.environmentalSensorType != previousType ||
              !lil::protocol::floatEqual(runtimeConfig.temperatureOffsetC, previousOffset) ||
              (runtimeConfig.environmentalSensorType != lil::protocol::EnvironmentalSensorType::kAutoDetect &&
               runtimeConfig.environmentalSensorType != activeType)) {
            stopAcquisition();
            esp_restart();
          }
          const bool stationOtaHint =
              (exchange.config.flags & lil::protocol::kStationOtaHintSupported) != 0;
          const bool otaNeeded = !stationOtaHint ||
              (exchange.config.flags & lil::protocol::kOtaCheckRequested) != 0 ||
              sensor::otaAttemptPending();
          if (!recordings.recording() && otaNeeded &&
              (sensor::otaBootPending() || millis() - lastOta >= 30000)) {
            lastOta = millis();
            acquisition.pauseNormal(true);
            waitForAcquisitionRelease(true);
            if (batteryPending) {
              battery = adcReader.finishBatteryMeasurement(runtimeConfig.batteryCalibrationFactor);
              batteryPending = false;
              lastBattery = millis();
            }
            const auto batteryBeforeOta = battery;
            sensor::checkOta(espNowTransport, runtimeConfig, adcReader, battery);
            if (battery.valid != batteryBeforeOta.valid ||
                battery.millivolts != batteryBeforeOta.millivolts) {
              lastBattery = millis();
            }
            if constexpr (SENSOR_LOW_BATTERY_PAUSE_MV > 0) {
              if (batteryProtectionRequired(battery)) {
                espNowTransport.end(); radioReady = false;
                sensor::popLowPowerWaitInhibit();
                reportBatteryAndSleep(battery);
              }
            }
            acquisition.pauseNormal(false);
          }
        }
        consecutiveLiveFailures = 0;
        radioBackoff.clear();
      } else if (liveStreaming && exchange.delivered) {
        // The station received the live telemetry frame via MAC ACK; keep the
        // radio active instead of inserting a 1-second backoff on a dropped reply.
        consecutiveLiveFailures = 0;
        radioBackoff.clear();
      } else if (liveStreaming && ++consecutiveLiveFailures < 3) {
        // Tolerate brief Wi-Fi collisions during fast live recording without
        // tearing down ESP-NOW on a single missed frame.
        radioBackoff.clear();
      } else {
        consecutiveLiveFailures = 0;
        radioBackoff.wait(millis(), 1000);
        if (radioReady) { espNowTransport.end(); radioReady = false; }
      }
      now = millis();
    }
    if (radioReady && now - lastStatus >= 1000) {
      lil::recording::StatusPacket status{};
      const uint32_t started = millis();
      status.payload = recordings.status(acquisition.dropped());
      lil::protocol::finalize(status, lil::recording::kStatusMessage, ++rtcState.sequence);
      lil::recording::Ack ack{};
      if (espNowTransport.recordingExchange(runtimeConfig, &status, sizeof(status),
          status.payload.session, status.payload.elapsedMs, 0, ack,
          recordings.recording() ? 120U : 0U))
        recordings.anchor(ack.stationEpochMs, status.payload.elapsedMs, millis() - started);
      lastStatus = millis();
      now = lastStatus;
    }
    bool synchronizedRecord = false;
    if (radioReady && !recordings.recording() && syncBackoff.ready(now)) {
#ifdef ESP_PLATFORM
      bool batchAttempted = false;
      if (stationSupportsBatch && !batchFallbackActive) {
        constexpr size_t kHdrBytes = sizeof(lil::protocol::PacketHeader);
        constexpr size_t kBatchHdrBytes = sizeof(lil::recording::BatchUploadHeader);
        constexpr size_t kMaxWire = kHdrBytes + kBatchHdrBytes + lil::recording::kMaxBatchPayloadBytes;
        if (!batchWireBuf) batchWireBuf.reset(new (std::nothrow) uint8_t[kMaxWire]);
        if (batchWireBuf) {
          lil::recording::BatchUploadHeader bh{};
          uint64_t bSession = 0;
          uint32_t bLastMs = 0, bLastCrc = 0;
          if (recordings.nextBatch(bh, batchWireBuf.get() + kHdrBytes + kBatchHdrBytes,
                                   lil::recording::kMaxBatchPayloadBytes,
                                   bSession, bLastMs, bLastCrc)) {
            batchAttempted = true;
            const size_t payloadBytes = kBatchHdrBytes + size_t(bh.recordCount) * bh.recordWidth;
            const size_t wireBytes = kHdrBytes + payloadBytes;
            memcpy(batchWireBuf.get() + kHdrBytes, &bh, kBatchHdrBytes);
            lil::protocol::finalizePacket(batchWireBuf.get(), wireBytes,
                                          lil::recording::kRecordBatchMessage,
                                          ++rtcState.sequence, payloadBytes);
            lil::recording::Ack ack{};
            if (espNowTransport.recordingExchange(runtimeConfig, batchWireBuf.get(), wireBytes,
                                                  bSession, bLastMs, bLastCrc, ack) &&
                ack.stored && recordings.acknowledgeBatch(bh.recordCount)) {
              syncBackoff.clear();
              synchronizedRecord = true;
            } else {
              // Fall back cleanly to single-record V5 frames on RF loss.
              batchFallbackActive = true;
              syncBackoff.wait(millis(), 1000);
            }
          }
        }
      }
      if (!batchAttempted)
#endif
      if (recordings.next(upload.payload)) {
        lil::protocol::finalize(upload, lil::recording::kRecordMessage, ++rtcState.sequence);
        lil::recording::Ack ack{}; const auto& record = upload.payload.record;
        if (espNowTransport.recordingExchange(runtimeConfig, &upload, sizeof(upload),
            record.session, record.sampleMs, lil::recording::checksum(record), ack) && ack.stored &&
            recordings.acknowledge(record)) { syncBackoff.clear(); synchronizedRecord = true; }
        else syncBackoff.wait(millis(), 1000);
      }
    }
    if (!recordings.recording() && !acquisition.normal() && handledPresses == acquisition.presses())
      acquisition.normal(runtimeConfig.sleepSeconds);
    // Do not call finishOtaBootGuard() unconditionally here; the 60-second
    // boot timer handles rollback if the station remains unreachable, while
    // first contact confirms the image via confirmOtaBootAfterContact().
    const uint32_t sleepNow = millis();
    const bool pendingSync = recordings.pendingSync();
    const bool canSleepForBackoff = !pendingSync || !syncBackoff.ready(sleepNow);
    bool buttonIdle = true;
#ifdef ESP_PLATFORM
    buttonIdle = digitalRead(static_cast<uint8_t>(GPIO_NUM_9)) == HIGH;
#endif
    if (!recordings.recording() && !acquisition.active() && !batteryPending &&
        !haveLatest && handledPresses == acquisition.presses() &&
        canSleepForBackoff && buttonIdle) {
      if (radioReady) {
        espNowTransport.end();
        radioReady = false;
      }
      // Publish the pause before sleep so a due normal window cannot start
      // I2C between the inactive check and light-sleep entry.
      acquisition.pauseNormal(true);
      waitForAcquisitionRelease(true);
      if (!haveLatest && handledPresses == acquisition.presses()) {
        const uint32_t wakeNow = millis();
        const uint32_t batteryIntervalMs =
            SENSOR_LOW_BATTERY_PAUSE_MV > 0 ? 10000UL : 60000UL;
        const uint32_t telemetryRemaining =
            wakeNow - lastTelemetry >= heartbeatMs
                ? 10UL
                : heartbeatMs - (wakeNow - lastTelemetry);
        const uint32_t batteryRemaining =
            wakeNow - lastBattery >= batteryIntervalMs
                ? 10UL
                : batteryIntervalMs - (wakeNow - lastBattery);
        const uint32_t normalRemaining = acquisition.nextNormalDueMs(wakeNow);
        uint32_t sleepMs =
            min(telemetryRemaining, min(batteryRemaining, normalRemaining));
        if (pendingSync) {
          sleepMs = min(sleepMs, syncBackoff.remainingMs(wakeNow));
        }
        sleepMs = constrain(sleepMs, 10UL, batteryIntervalMs);
        // GPIO9 can wake from light sleep, but not from C3 deep sleep. This path
        // exists only for manual live sensors; BME deep-sleep cadence is unchanged.
#ifdef ESP_PLATFORM
        gpio_intr_disable(GPIO_NUM_9);
#endif
        // Keep polling if either wake source fails. GPIO alone cannot
        // guarantee the next battery check, and timer alone can miss SW2.
        if (gpio_wakeup_enable(GPIO_NUM_9, GPIO_INTR_LOW_LEVEL) == ESP_OK &&
            esp_sleep_enable_gpio_wakeup() == ESP_OK &&
            esp_sleep_enable_timer_wakeup(uint64_t(sleepMs) * 1000) == ESP_OK) {
          (void)esp_light_sleep_start();
        }
        esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
        esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
        gpio_wakeup_disable(GPIO_NUM_9);
#ifdef ESP_PLATFORM
        gpio_set_intr_type(GPIO_NUM_9, GPIO_INTR_ANYEDGE);
        gpio_intr_enable(GPIO_NUM_9);
#endif
      }
      acquisition.pauseNormal(false);
    }
    // Yield cooperatively during archive replay instead of sleeping 1 ms per
    // record (~20 s saved over a full 30-minute IMU upload).
    if (synchronizedRecord) {
#ifdef ESP_PLATFORM
      if ((++syncBurstCount & 7U) == 0U) delay(1);
      else taskYIELD();
#else
      delay(1);
#endif
    } else {
#ifdef ESP_PLATFORM
      syncBurstCount = 0;
#endif
      delay(5);
    }
  }
}

// Recover only after a missing MAC ACK. A lost application response alone
// does not justify a higher-power channel scan.
void recoverReportChannel(lil::protocol::TelemetryPacket& packet,
                          sensor::ExchangeResult& exchange) {
  if (exchange.configReceived || exchange.delivered) return;
  const auto originalMode = packet.payload.operatingMode;
  packet.payload.operatingMode =
      lil::protocol::SensorOperatingMode::kChannelRecovery;
  const uint8_t recoveryChannelCount =
      rtcState.fullChannelRecoveryPending
          ? 12
          : kRecoveryChannelsPerReport;
  // Spend the full-scan allowance once, even if the station is offline.
  rtcState.fullChannelRecoveryPending = false;
  for (uint8_t index = 0; index < recoveryChannelCount; ++index) {
    const uint8_t recoveryChannel =
        takeNextRecoveryChannel(runtimeConfig.wifiChannel);
    auto recovery = espNowTransport.exchangeLpChannel(
        packet, runtimeConfig, recoveryChannel, true);
    if (recovery.configReceived || recovery.delivered) {
      exchange = recovery;
      if (!recovery.configReceived) runtimeConfig.wifiChannel = recoveryChannel;
      break;
    }
  }
  packet.payload.operatingMode = originalMode;
}

[[gnu::noinline]] [[noreturn]] void runCcs811Mode(sensor::BatteryReading battery) {
  uint32_t lastReport = millis();
  uint32_t lastBattery = lastReport;
  uint32_t lastOta = lastReport - 30000UL;
  uint8_t consecutiveReadFailures = 0;
  constexpr uint32_t kRecoveryCooldownMs = 20UL * 60 * 1000;
  uint32_t lastReinit = lastReport - kRecoveryCooldownMs;
  bool firstReport = true;
  const auto refreshBattery = [&] {
    battery = adcReader.readBattery(runtimeConfig.batteryCalibrationFactor);
    lastBattery = millis();
    if constexpr (SENSOR_LOW_BATTERY_PAUSE_MV > 0) {
      if (batteryProtectionRequired(battery)) {
        rtcState.batteryPaused = true;
        environmentalSensor.end();
        espNowTransport.end();
        reportBatteryAndSleep(battery);
      }
    }
  };
  constexpr uint32_t batteryIntervalMs = SENSOR_LOW_BATTERY_PAUSE_MV > 0 ? 10000UL : 60000UL;
  for (;;) {
    if (millis() - lastBattery >= batteryIntervalMs) refreshBattery();
    const uint32_t intervalMs = runtimeConfig.sleepSeconds * 1000UL;
    const bool modeConfigured = environmentalSensor.setCcs811Interval(runtimeConfig.sleepSeconds);
    const uint32_t reportStart = millis();
    if (firstReport || reportStart - lastReport >= intervalMs) {
      firstReport = false;
      lastReport = reportStart;
      auto reading = modeConfigured ? environmentalSensor.readContinuous() : sensor::EnvironmentalReading{};
      if (!modeConfigured) reading.sensorType = lil::protocol::EnvironmentalSensorType::kCcs811;
      const bool ccsMaxResistanceOnly =
          !reading.valid &&
          reading.extended.airQuality.status != 0U &&
          reading.extended.airQuality.errorId == 0x08U;
      if (!reading.valid && !ccsMaxResistanceOnly) {
        // Give a restarted heater a full conditioning window. A persistent
        // electrical fault must not cause a power cycle every six seconds.
        if (consecutiveReadFailures < 6) ++consecutiveReadFailures;
        if (consecutiveReadFailures == 6 && millis() - lastReinit >= kRecoveryCooldownMs) {
          lastReinit = millis();
          consecutiveReadFailures = 0;
          environmentalSensor.begin(powerController,
                                    lil::protocol::EnvironmentalSensorType::kCcs811,
                                    runtimeConfig.temperatureOffsetC);
        }
      } else {
        consecutiveReadFailures = 0;
      }
      if (millis() - lastBattery >= 5000UL) refreshBattery();
      ++rtcState.sequence;
      auto packet = makeTelemetryPacket(
          reading, battery, lil::protocol::SensorOperatingMode::kContinuousPrecision);
      if (espNowTransport.begin()) {
        WCH_RADIO_BENCHMARK_BEGIN();
        auto exchange = espNowTransport.exchange(packet, runtimeConfig, sensor::otaBootPending());
        recoverReportChannel(packet, exchange);
        if (exchange.delivered && !exchange.configReceived) configStore.saveIfChanged(runtimeConfig);
        WCH_RADIO_BENCHMARK_FINISH(true, packet, exchange);
        if (exchange.configReceived) {
          rtcState.lastStationRssi = exchange.stationRssi;
          sensor::confirmOtaBootAfterContact();
          if ((exchange.config.flags & lil::protocol::kFactoryReset) != 0) {
            // A successful factory reset enters deep sleep inside applyStationConfig.
            applyStationConfig(exchange.config);
            espNowTransport.end();
            continue;
          }
          const auto previousType = runtimeConfig.environmentalSensorType;
          applyStationConfig(exchange.config);
          if (!runtimeConfig.provisioned ||
              (runtimeConfig.environmentalSensorType != previousType &&
               runtimeConfig.environmentalSensorType !=
                   lil::protocol::EnvironmentalSensorType::kAutoDetect &&
               runtimeConfig.environmentalSensorType !=
                   lil::protocol::EnvironmentalSensorType::kCcs811)) {
            environmentalSensor.end();
            espNowTransport.end();
            esp_restart();
          }
          const bool stationOtaHint =
              (exchange.config.flags & lil::protocol::kStationOtaHintSupported) != 0;
          const bool otaNeeded = !stationOtaHint ||
              (exchange.config.flags & lil::protocol::kOtaCheckRequested) != 0 ||
              sensor::otaAttemptPending();
          if (otaNeeded && (sensor::otaBootPending() || millis() - lastOta >= 30000UL)) {
            lastOta = millis();
            const auto batteryBeforeOta = battery;
            sensor::checkOta(espNowTransport, runtimeConfig, adcReader, battery);
            if (battery.valid != batteryBeforeOta.valid ||
                battery.millivolts != batteryBeforeOta.millivolts) {
              lastBattery = millis();
            }
            if constexpr (SENSOR_LOW_BATTERY_PAUSE_MV > 0) {
              if (batteryProtectionRequired(battery)) {
                environmentalSensor.end();
                espNowTransport.end();
                reportBatteryAndSleep(battery);
              }
            }
          }
        }
        espNowTransport.end();
      }
    }
    // Wi-Fi is off here. Latch the rail during timer Light-sleep and wake for
    // the earlier of the next report and the independent V4 battery check.
    const uint32_t reportMs = runtimeConfig.sleepSeconds * 1000UL;
    const uint32_t afterWork = millis();
    const uint32_t untilReport = reportMs - min<uint32_t>(afterWork - lastReport, reportMs);
    const uint32_t untilBattery = batteryIntervalMs -
        min<uint32_t>(afterWork - lastBattery, batteryIntervalMs);
    const uint32_t waitMs = min<uint32_t>(untilReport, untilBattery);
    if (waitMs) sensor::lowPowerSensorWaitUs(waitMs * 1000UL);
  }
}

[[gnu::noinline]] [[noreturn]] void reportAndDeepSleep(
    const sensor::EnvironmentalReading& environment,
    sensor::BatteryReading battery, bool reportDue, bool discoveryMode,
    bool otaPending) {
  const bool energySavingMode = !discoveryMode;
  const bool bme680Active =
      lil::protocol::isBoschGasSensor(environment.sensorType);
  sensor::ExchangeResult exchange{};
  // BME680 still wakes internally every five minutes to maintain BSEC/IAQ,
  // but once provisioned it must transmit strictly at the configured report
  // interval. Calibration must not silently increase the radio cadence.
  if (reportDue && discoveryMode) {
    sensor::lowPowerSensorWaitUs((esp_random() % 121U) * 1000U);
  }
  bool measurementChanged = false;
  if (reportDue && espNowTransport.begin()) {
    auto packet = makeTelemetryPacket(
        environment, battery,
        discoveryMode ? lil::protocol::SensorOperatingMode::kDiscovery
                      : lil::protocol::SensorOperatingMode::kEnergySaving);
    WCH_RADIO_BENCHMARK_BEGIN();
    const bool slowDiscovery = discoveryMode && logicalNowMs() - rtcState.discoveryStartedMs >= lil::power::kInitialDiscoveryMs;
    exchange = espNowTransport.exchange(packet, runtimeConfig, otaPending, false, slowDiscovery);
    if (discoveryMode && rtcState.acknowledgedResetRevision && exchange.configReceived &&
        (exchange.config.flags & lil::protocol::kFactoryReset) &&
        exchange.config.revision == rtcState.acknowledgedResetRevision &&
        memcmp(exchange.config.stationMac, rtcState.resetStationMac, 6) == 0) {
      // The station repeated the command in response to this wake's discovery.
      // A fresh sequence also keeps the two packets distinct in its duplicate filter.
      packet.header.sequence = ++rtcState.sequence;
      packet.payload.appliedConfigRevision = rtcState.acknowledgedResetRevision;
      const auto reply = espNowTransport.acknowledgeReset(packet, exchange.config);
      if (reply.configReceived) exchange = reply;
    }
    if (energySavingMode) recoverReportChannel(packet, exchange);
    WCH_RADIO_BENCHMARK_FINISH(true, packet, exchange);
    if (exchange.configReceived) {
      rtcState.lastStationRssi = exchange.stationRssi;
      // Confirm an OTA trial boot on proven station contact even if the station
      // deprovisions or factory-resets the sensor before checkOta() runs.
      sensor::confirmOtaBootAfterContact();
      // Persist station config / honor factory reset before starting OTA so
      // an interrupted update or reboot cannot lose updated settings.
      measurementChanged = applyStationConfig(exchange.config);
    }
    const bool stationOtaHint =
        (exchange.config.flags & lil::protocol::kStationOtaHintSupported) != 0;
    const bool otaNeeded = !stationOtaHint ||
        (exchange.config.flags & lil::protocol::kOtaCheckRequested) != 0 ||
        sensor::otaAttemptPending();
    if (otaNeeded && exchange.configReceived && exchange.config.provisioned &&
        sensor::hasStationAssignment(runtimeConfig) &&
        runtimeConfig.revision == exchange.config.revision &&
        memcmp(runtimeConfig.stationMac, exchange.config.stationMac, 6) == 0) {
      // Use the confirmed station/channel for the pull-based OTA exchange.
      sensor::checkOta(espNowTransport, runtimeConfig, adcReader, battery);
      if constexpr (SENSOR_LOW_BATTERY_PAUSE_MV > 0) {
        if (batteryProtectionRequired(battery)) {
          espNowTransport.end();
          reportBatteryAndSleep(battery);
        }
      }
    }
    espNowTransport.end();
    if (exchange.delivered && !exchange.configReceived) {
      configStore.saveIfChanged(runtimeConfig);
    }
  }

  // A failed paired exchange still starts a fresh configured interval, so
  // BSEC maintenance wakes cannot silently raise the radio cadence.
  if (exchange.configReceived || (reportDue && energySavingMode)) {
    rtcState.lastReportLogicalMs = logicalNowMs();
    rtcState.hasAttemptedReport = true;
  }

  const bool energySavingModeAfterExchange =
      operatingMode(runtimeConfig) == OperatingMode::kEnergySaving;
  const bool useBme680Cadence =
      lil::protocol::isBoschGasSensor(runtimeConfig.environmentalSensorType) ||
      (runtimeConfig.environmentalSensorType ==
           lil::protocol::EnvironmentalSensorType::kAutoDetect &&
       bme680Active);
  uint32_t sleepSeconds =
      useBme680Cadence
          ? environmentalSensor.bme680RecommendedSleepSeconds(300UL)
          : runtimeConfig.sleepSeconds;
  if (measurementChanged) {
    // Reprobe a changed type (including auto detection) and invalidate cached
    // discovery readings promptly, rather than waiting the previous interval.
    sleepSeconds = 1;
    rtcState.hasPairingSnapshot = false;
    rtcState.discoveryStartedMs = logicalNowMs();
    rtcState.pairingMeasurementMs = rtcState.discoveryStartedMs;
  } else if (rtcState.sensorRecoveryPending) {
    sleepSeconds = kSensorRecoverySleepSeconds;
  } else if (!energySavingModeAfterExchange) {
    const uint64_t now = logicalNowMs();
    sleepSeconds = lil::power::discoverySleepForAgeMs(now - rtcState.discoveryStartedMs,
                                                    SENSOR_STORAGE_DISCOVERY_MAX_SECONDS);
    if (sleepSeconds > 10) {
      const bool invited = exchange.configReceived && !exchange.config.provisioned &&
                           (exchange.config.flags & lil::protocol::kEnrollmentActive);
      if (invited && (!rtcState.assistedWindowStartedMs || now - rtcState.assistedWindowStartedMs >= kAssistedCooldownMs)) {
        rtcState.assistedWindowStartedMs = now;
        rtcState.assistedWakesRemaining = kAssistedWakeBudget;
      }
      // Missing a reply never refills the budget or extends the 45 s window.
      if (now - rtcState.assistedWindowStartedMs < kAssistedWindowMs && rtcState.assistedWakesRemaining) {
        --rtcState.assistedWakesRemaining;
        sleepSeconds = 10;
      }
    }
  }
  if (!discoveryMode) rtcState.hasPairingSnapshot = false;
  if (energySavingModeAfterExchange && !measurementChanged) {
    rtcState.discoveryStartedMs = logicalNowMs();
    if (!rtcState.sensorRecoveryPending) {
      sleepSeconds = lil::power::scheduledSleepSeconds(
          rtcState.hasAttemptedReport, rtcState.discoveryStartedMs,
          rtcState.lastReportLogicalMs + uint64_t(runtimeConfig.sleepSeconds) * 1000,
          sleepSeconds);
    }
    environmentalSensor.prepareForDeepSleep(sleepSeconds,
                                             environment.sensorType);
  }
  const uint32_t sleepPhaseMs = rtcState.initialSleepPhaseApplied
                                    ? 0
                                    : rtcState.initialSleepPhaseMs;
  rtcState.initialSleepPhaseApplied = true;
  sensor::finishOtaBootGuard();
  sensor::SleepController::deepSleep(sleepSeconds, powerController,
                                     sleepPhaseMs);
}

}  // namespace

void setup() {
  sensor::beginOtaBootGuard();
  sensor::beginDiagnosticLogging();
  initializeRtcState();

  if (!configStore.begin()) {
    powerController.begin();
    sensor::finishOtaBootGuard();
    sensor::SleepController::deepSleep(sensor::kHardware.pcbVersion == 4 ?
        kBatteryProtectionSleepSeconds : 60, powerController);
  }
  if (configStore.firmwareChanged()) {
    SENSOR_LOG_PRINTLN(
        "[SETUP] New firmware image: retaining pairing and calibration");
  }
  runtimeConfig = configStore.load();
  OperatingMode startupMode = operatingMode(runtimeConfig);
  if (rtcStateInitializedThisBoot &&
      startupMode == OperatingMode::kEnergySaving) {
    // A cold boot may happen in the middle of captive-portal commissioning.
    // Keep one complete recovery available until a changed channel is found.
    rtcState.fullChannelRecoveryPending = true;
  }

  powerController.begin();
  adcReader.begin(powerController);

  sensor::BatteryReading preflightBattery{};
  if constexpr (SENSOR_LOW_BATTERY_PAUSE_MV > 0) {
    preflightBattery = adcReader.readBattery(runtimeConfig.batteryCalibrationFactor);
    if (batteryProtectionRequired(preflightBattery)) reportBatteryAndSleep(preflightBattery);
    rtcState.batteryPaused = false;
  }
  const bool otaPending = sensor::otaBootPending();
  if (rtcStateInitializedThisBoot && !otaPending &&
      startupMode == OperatingMode::kEnergySaving && releaseAssignmentWithButton()) {
    startupMode = OperatingMode::kDiscovery;
  }
  sensor::BatteryReading battery{};
  const bool energySavingMode =
      startupMode == OperatingMode::kEnergySaving;
  const bool discoveryMode = !energySavingMode;
  const bool sensorRecoveryWake = rtcState.sensorRecoveryPending;
  bool reportDue =
      otaPending || sensorRecoveryWake || discoveryMode || lil::power::reportDue(
          rtcState.hasAttemptedReport, logicalNowMs(),
          rtcState.lastReportLogicalMs, runtimeConfig.sleepSeconds);
  const bool pairingMeasurementDue =
      discoveryMode &&
      (!rtcState.hasPairingSnapshot ||
       logicalNowMs() - rtcState.pairingMeasurementMs >=
           uint64_t(kPairingMeasurementSeconds) * 1000);
  const bool measurementDue = sensorRecoveryWake || !discoveryMode || pairingMeasurementDue;
  // Overlap divider settling with the conversion only on reporting wakes.
  const bool batteryStarted = measurementDue && reportDue && !preflightBattery.valid;
  if (batteryStarted) adcReader.startBatteryMeasurement();
  const auto reportBattery = [&] {
    if (preflightBattery.valid) return preflightBattery;
    const float calibration = runtimeConfig.batteryCalibrationFactor;
    return batteryStarted ? adcReader.finishBatteryMeasurement(calibration)
                          : adcReader.readBattery(calibration);
  };
  using Type = lil::protocol::EnvironmentalSensorType;
  const bool sensorStarted = measurementDue && environmentalSensor.begin(
      powerController, runtimeConfig.environmentalSensorType, runtimeConfig.temperatureOffsetC,
      energySavingMode ? sensor::EnvironmentalSensor::StartMode::PairedWake
                       : sensor::EnvironmentalSensor::StartMode::Discovery);
  const auto startupType = sensorStarted ? environmentalSensor.detectedType() : Type::kAutoDetect;
  if (energySavingMode && startupType == Type::kCcs811) {
    rtcState.lastSensorType = startupType;
    rtcState.sensorRecoveryPending = false;
    rtcState.sensorStartAttemptsRemaining = kSensorStartAttempts;
    runCcs811Mode(reportBattery());
  }
  const bool continuousLive = energySavingMode && lil::protocol::isLiveSensor(startupType);
  const bool identityOnly = continuousLive || startupType == Type::kMax30102;
  auto environment = [&]() -> sensor::EnvironmentalReading {
    if (!measurementDue) return rtcState.cachedEnvironment;
    // Discovery must never start the optical LEDs.
    if (identityOnly) return {};
    return reportDue ? environmentalSensor.readForReport(runtimeConfig.temperatureOffsetC)
                     : environmentalSensor.readMaintenance();
  }();
  if (measurementDue) {
    if (identityOnly) {
      environment.valid = true;
      environment.sensorType = startupType;
    }
    // A responding one-shot sensor (BME280, BMP280, or extended I2C sensor)
    // can still fail its conversion (bus fault, reset or stuck status). Only a
    // valid sample replenishes its retry budget. BSEC maintenance and SW2-only
    // sensors can legitimately produce no sample.
    const auto detected = environmentalSensor.detectedType();
    const bool oneShotReadFailed = sensorStarted && !environment.valid &&
        (detected == lil::protocol::EnvironmentalSensorType::kBme280 ||
         detected == lil::protocol::EnvironmentalSensorType::kBmp280 ||
         lil::protocol::hasExtendedPayload(detected));
    if (sensorStarted) {
      rtcState.lastSensorType = detected;
    }
    if (sensorStarted && !oneShotReadFailed) {
      rtcState.sensorRecoveryPending = false;
      rtcState.sensorStartAttemptsRemaining = kSensorStartAttempts;
    } else if (rtcState.sensorStartAttemptsRemaining > 0) {
      --rtcState.sensorStartAttemptsRemaining;
      rtcState.sensorRecoveryPending = rtcState.sensorStartAttemptsRemaining > 0;
      // Report failed initialization/conversion and each retry promptly,
      // including BME680 maintenance wakes that normally leave the radio off.
      reportDue = true;
    }
    environmentalSensor.end();
    // Preserve the original report timing when a long BME680 conversion
    // crosses the configured deadline, and coalesce a fresh BSEC ULP cycle
    // with an imminent report deadline (<= 15 s) to avoid a second wake.
    if (!reportDue) {
      const uint64_t nowMs = logicalNowMs();
      const uint64_t coalesceMs =
          (energySavingMode && !sensorRecoveryWake &&
           lil::protocol::isBoschGasSensor(detected) &&
           environment.valid && !environment.bme680RawFallback)
              ? kBme680ReportCoalesceMs
              : 0ULL;
      reportDue = lil::power::reportDue(
          rtcState.hasAttemptedReport, nowMs + coalesceMs,
          rtcState.lastReportLogicalMs, runtimeConfig.sleepSeconds);
    }
    if (reportDue || continuousLive) battery = reportBattery();
    if (continuousLive) runLiveMode(battery);
    if (discoveryMode) {
      rtcState.cachedEnvironment = environment;
      rtcState.cachedBattery = battery;
      rtcState.hasPairingSnapshot = true;
      rtcState.pairingMeasurementMs = logicalNowMs();
    }
  } else {
    battery = preflightBattery.valid ? preflightBattery : rtcState.cachedBattery;
  }

  reportAndDeepSleep(environment, battery, reportDue, discoveryMode, otaPending);
}

void loop() {}
