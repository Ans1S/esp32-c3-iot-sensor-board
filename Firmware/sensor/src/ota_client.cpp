#include "ota_client.h"
#include "espnow_transport.h"
#include "hardware_profile.h"
#include "low_power_wait.h"
#include "power_options.h"
#include <Preferences.h>
#include <esp_app_desc.h>
#include <esp_attr.h>
#include <esp_ota_ops.h>
#include <esp_random.h>
#ifdef ESP_PLATFORM
#include <esp_sleep.h>
#endif
#include <esp_timer.h>
#include <mbedtls/sha256.h>
#include <memory>
#include <new>

// Arduino otherwise accepts the new application before setup() can test it.
extern "C" bool verifyRollbackLater() { return true; }
namespace sensor {
namespace {
#pragma pack(push, 1)
struct FirmwareIdentity { char magic[8]; uint32_t release; uint8_t pcb; uint8_t protocol; char version[24]; };
#pragma pack(pop)
// Volatile reads keep this identity in the application image for the packager.
volatile FirmwareIdentity firmwareIdentity{{'W','C','H','F','W','0','1',0},
    lil::ota::kRelease, PCB_VERSION, lil::protocol::kVersion, WCH_FIRMWARE_VERSION};
constexpr uint32_t kSessionMs = 10UL * 60UL * 1000UL;
constexpr uint32_t kCheckpointBytes = 16384;
bool pendingBoot = false;
esp_timer_handle_t bootTimer = nullptr;
bool confirmTrialBoot(uint32_t attempted) {
  if (attempted != lil::ota::kRelease || esp_ota_mark_app_valid_cancel_rollback() != ESP_OK)
    return false;
  pendingBoot = false;
  if (bootTimer) {
    esp_timer_stop(bootTimer);
    esp_timer_delete(bootTimer);
    bootTimer = nullptr;
  }
  return true;
}
struct Checkpoint {
  uint32_t magic = 0;
  uint32_t offset = 0;
  lil::ota::Manifest manifest{};
  uint8_t prefixHash[32]{};
  uint32_t crc = 0;
};
constexpr uint32_t kCheckpointMagic = 0x3150434f;
constexpr uint32_t kRtcOtaCacheSignature = 0x4F544132UL;  // "OTA2"
struct RtcOtaCache {
  uint32_t signature = 0;
  uint8_t firmwareSha[32]{};
  uint32_t attempted = 0;
  bool attemptedKnown = false;
  bool bootConfirmed = false;
};
RTC_DATA_ATTR RtcOtaCache rtcOtaCache{};

bool rtcOtaCacheMatchesApp() {
  const esp_app_desc_t* desc = esp_app_get_description();
  return desc != nullptr && rtcOtaCache.signature == kRtcOtaCacheSignature &&
         memcmp(rtcOtaCache.firmwareSha, desc->app_elf_sha256,
                sizeof(rtcOtaCache.firmwareSha)) == 0;
}

void initRtcOtaCache(bool confirmed) {
  const esp_app_desc_t* desc = esp_app_get_description();
  if (!desc) return;
  rtcOtaCache.signature = 0;
  memcpy(rtcOtaCache.firmwareSha, desc->app_elf_sha256,
         sizeof(rtcOtaCache.firmwareSha));
  rtcOtaCache.attempted = 0;
  rtcOtaCache.attemptedKnown = false;
  rtcOtaCache.bootConfirmed = confirmed;
  rtcOtaCache.signature = kRtcOtaCacheSignature;
}
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
bool saveCheckpoint(Preferences& p, Checkpoint& c, mbedtls_sha256_context& hash) {
  mbedtls_sha256_context copy;
  mbedtls_sha256_init(&copy);
  mbedtls_sha256_clone(&copy, &hash);
  const bool ok = mbedtls_sha256_finish(&copy, c.prefixHash) == 0;
  mbedtls_sha256_free(&copy);
  if (!ok) return false;
  c.crc = lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&c), offsetof(Checkpoint, crc));
  return p.putBytes("checkpoint", &c, sizeof(c)) == sizeof(c);
}
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
bool verifyResumePrefix(const esp_partition_t* target, uint32_t prefixBytes,
                        const uint8_t expectedHash[32], uint8_t* sectorBuffer,
                        mbedtls_sha256_context& hash) {
  CpuBoostGuard cpuBoost;
  for (uint32_t offset = 0; offset < prefixBytes;) {
    const size_t size = min(size_t(lil::ota::kSectorSize), static_cast<size_t>(prefixBytes - offset));
    if (esp_partition_read(target, offset, sectorBuffer, size) != ESP_OK ||
        mbedtls_sha256_update(&hash, sectorBuffer, size) != 0) {
      return false;
    }
    offset += size;
    delay(1);
  }
  mbedtls_sha256_context copy;
  mbedtls_sha256_init(&copy);
  mbedtls_sha256_clone(&copy, &hash);
  uint8_t digest[32];
  const bool matched =
      mbedtls_sha256_finish(&copy, digest) == 0 && memcmp(digest, expectedHash, 32) == 0;
  mbedtls_sha256_free(&copy);
  return matched;
}
}
void beginOtaBootGuard() {
#ifdef ESP_PLATFORM
  // finishOtaBootGuard() forbids entering deep sleep with an unconfirmed
  // trial image, so a timer deep-sleep wake with matching ELF SHA cannot be
  // PENDING_VERIFY; skip the otadata flash read on warm wakes.
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER &&
      rtcOtaCacheMatchesApp() && rtcOtaCache.bootConfirmed) {
    pendingBoot = false;
    return;
  }
#endif
  esp_ota_img_states_t state;
  pendingBoot = esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
                state == ESP_OTA_IMG_PENDING_VERIFY;
  if (!rtcOtaCacheMatchesApp()) {
    initRtcOtaCache(!pendingBoot);
  } else if (!pendingBoot) {
    rtcOtaCache.bootConfirmed = true;
  }
  if (!pendingBoot) return;
  esp_timer_create_args_t args{};
  args.callback = [](void*) { esp_restart(); }; // Bootloader rolls back an unconfirmed image.
  args.name = "ota-boot-guard";
  if (esp_timer_create(&args, &bootTimer) != ESP_OK ||
      esp_timer_start_once(bootTimer, 60000000) != ESP_OK) esp_restart();
}
void finishOtaBootGuard() {
  // Never enter deep sleep with an untested image. No station contact means
  // that remote manageability has not been proven during this trial boot.
  if (pendingBoot) {
    esp_ota_mark_app_invalid_rollback_and_reboot();
  }
}
bool otaBootPending() { return pendingBoot; }
bool otaAttemptPending() {
  if (pendingBoot) return true;
  if (!rtcOtaCacheMatchesApp()) return true;
  return !rtcOtaCache.attemptedKnown || rtcOtaCache.attempted != 0;
}
bool confirmOtaBootAfterContact() {
  if (!pendingBoot) return true;
  Preferences prefs;
  if (prefs.begin("ota_sensor", true) && confirmTrialBoot(prefs.getUInt("attempted", 0))) {
    if (rtcOtaCacheMatchesApp()) rtcOtaCache.bootConfirmed = true;
    return true;
  }
  return false;
}
void checkOta(EspNowTransport& radio, const SensorRuntimeConfig& config,
              AdcReader& adc, BatteryReading& battery) {
  using namespace lil::ota;
  // Board-specific inclusive OTA limits, in millivolts.
  const uint16_t minimumUpdateMv = kHardware.pcbVersion == 4 ? 2800 : 3350;
  if (!config.provisioned || !config.stationKnown) return;
  Preferences prefs;
  if (!prefs.begin("ota_sensor", false)) return;
  const uint32_t attempted = prefs.getUInt("attempted", 0);
  if (rtcOtaCacheMatchesApp()) {
    rtcOtaCache.attempted = attempted;
    rtcOtaCache.attemptedKnown = true;
  }
  State bootState = attempted && attempted != kRelease ? State::RolledBack : State::Success;
  if (pendingBoot && !confirmTrialBoot(attempted)) return;
  // Never start a pull on a stale channel after a failed link transition.
  if (!radio.configureLink(config.wifiChannel, config.txPowerQuarterDbm)) return;
  struct OtaPackets {
    Packet q;
    Packet r;
    Manifest manifest;
  };
  std::unique_ptr<OtaPackets> packets(new (std::nothrow) OtaPackets);
  if (!packets) return;
  Packet& q = packets->q;
  Packet& r = packets->r;
  Manifest& manifest = packets->manifest;
  auto nextNonce = []() -> uint32_t {
    const uint32_t value = esp_random();
    return value == 0 ? 1U : value;
  };
  uint32_t nonce = nextNonce();
  uint32_t sequence = esp_random();
  auto exchange = [&](size_t payloadSize = sizeof(Payload)) {
    q.payload.nonce = nonce;
    lil::protocol::finalizePacket(&q, sizeof(lil::protocol::PacketHeader) + payloadSize,
                                  kMessageType, ++sequence, payloadSize);
    return radio.otaExchange(config.stationMac, q, r);
  };
  auto status = [&](State state, uint32_t offset, Failure failure = Failure::None) {
    q.payload = {}; q.payload.op = Op::Status; q.payload.state = state; q.payload.offset = offset;
    if (failure != Failure::None) { q.payload.size = 1; q.payload.data[0] = static_cast<uint8_t>(failure); }
    return exchange();
  };
  auto sendHello = [&]() {
    Identity identity{};
    identity.release = firmwareIdentity.release; identity.pcb = firmwareIdentity.pcb;
    identity.protocol = lil::protocol::kVersion; identity.batteryMv = battery.millivolts;
    memcpy(identity.version, kVersion, sizeof(kVersion));
    memcpy(identity.build, esp_app_get_description()->app_elf_sha256, sizeof(identity.build));
    q.payload = {};
    q.payload.op = Op::Hello; q.payload.state = bootState; q.payload.size = sizeof(identity);
    memcpy(q.payload.data, &identity, sizeof(identity));
    return exchange();
  };
  if (!sendHello()) return;
  if (r.payload.op == Op::Idle) {
    if (attempted) prefs.remove("attempted");
    if (rtcOtaCacheMatchesApp()) {
      rtcOtaCache.attempted = 0;
      rtcOtaCache.attemptedKnown = true;
    }
  }
  if (r.payload.op != Op::Offer || r.payload.size != sizeof(Manifest)) return;
  const size_t readPayloadSize = r.payload.offset & kOfferCompactRead ?
      kCompactReadPayloadSize : sizeof(Payload);
  const bool useLargeBlocks = (r.payload.offset & kOfferLargeBlock) != 0 &&
                              (r.payload.offset & kOfferCompactRead) != 0;
  memcpy(&manifest, r.payload.data, sizeof(manifest));
  const esp_partition_t* target = esp_ota_get_next_update_partition(nullptr);
  // Reject structurally invalid, mismatched, older, unallocated or low-battery
  // offers before spending CPU/energy on ECDSA-P256 signature verification.
  if (!validManifest(manifest)) { status(State::Rejected, 0, Failure::ManifestInvalid); return; }
  if (manifest.pcb != kHardware.pcbVersion || manifest.protocol != lil::protocol::kVersion) {
    status(State::Rejected, 0, Failure::HardwareMismatch); return;
  }
  if (manifest.release <= kRelease) { status(State::Rejected, 0, Failure::NotNewer); return; }
  if (!target || target->size < manifest.imageSize ||
      uint64_t(target->address) + target->size > ESP.getFlashChipSize()) {
    status(State::Rejected, 0, Failure::SlotUnavailable); return;
  }
  if (!battery.valid || battery.millivolts < minimumUpdateMv) { status(State::LowBattery, 0, Failure::LowBattery); return; }
  if (!verifyManifest(manifest)) { status(State::Rejected, 0, Failure::ManifestInvalid); return; }

  struct TransferScratch {
    Checkpoint checkpoint{};
    mbedtls_sha256_context hash{};
  };
  std::unique_ptr<TransferScratch> scratch(new (std::nothrow) TransferScratch{});
  // Reuse the existing sector buffer for prefix verification and transfer.
  // Only flushed bytes enter the hash or checkpoint; a lost tail is retried.
  std::unique_ptr<uint8_t[]> writeBuffer(new (std::nothrow) uint8_t[kSectorSize]);
  if (!scratch || !writeBuffer) {
    status(State::Paused, 0, Failure::FlashBegin);
    return;
  }
  Checkpoint& checkpoint = scratch->checkpoint;
  mbedtls_sha256_context& hash = scratch->hash;
  bool resume = prefs.getBytes("checkpoint", &checkpoint, sizeof(checkpoint)) == sizeof(checkpoint) &&
    checkpoint.magic == kCheckpointMagic &&
    checkpoint.crc == lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&checkpoint), offsetof(Checkpoint, crc)) &&
    !memcmp(&checkpoint.manifest, &manifest, sizeof(manifest)) &&
    checkpoint.offset < manifest.imageSize && checkpoint.offset % kCheckpointBytes == 0;
  mbedtls_sha256_init(&hash);
  auto startHash = [&]() {
    if (mbedtls_sha256_starts(&hash, 0) == 0) return true;
    mbedtls_sha256_free(&hash);
    status(State::Paused, 0, Failure::FlashBegin);
    return false;
  };
  if (!startHash()) return;
  if (resume) {
    resume = verifyResumePrefix(target, checkpoint.offset, checkpoint.prefixHash,
                                writeBuffer.get(), hash);
    if (!resume && !startHash()) return;
  }
  uint32_t buffered = 0;
  esp_ota_handle_t handle = 0;
  esp_err_t error;
  if (resume) {
    const size_t end = (manifest.imageSize + 4095) & ~4095U;
    error = esp_partition_erase_range(target, checkpoint.offset, end - checkpoint.offset);
    if (error == ESP_OK) error = esp_ota_resume(target, 0, checkpoint.offset, &handle);
  } else {
    // saveCheckpoint fills prefixHash and crc before writing the structure.
    checkpoint.magic = kCheckpointMagic;
    checkpoint.offset = 0;
    checkpoint.manifest = manifest;
#ifdef OTA_WITH_SEQUENTIAL_WRITES
    error = esp_ota_begin(target, OTA_WITH_SEQUENTIAL_WRITES, &handle);
#else
    error = esp_ota_begin(target, manifest.imageSize, &handle);
#endif
  }
  if (error != ESP_OK) {
    mbedtls_sha256_free(&hash);
    status(State::Paused, resume ? checkpoint.offset : 0, Failure::FlashBegin);
    return;
  }
  const uint32_t started = millis();
  uint32_t offset = checkpoint.offset;
  uint32_t durableOffset = checkpoint.offset;
  bool ok = true;
  State interruption = State::Paused;
  Failure interruptionFailure = Failure::Transport;
  std::unique_ptr<LargePacket> largeResp;
  if (useLargeBlocks) {
    largeResp.reset(new (std::nothrow) LargePacket);
  }
  uint32_t blockSize = largeResp ? static_cast<uint32_t>(kLargeBlockSize)
                                 : static_cast<uint32_t>(kBlockSize);
  // Allow one bounded re-handshake if the station restarted mid-transfer and
  // reset its volatile session nonce while the same job remains staged in NVS.
  uint8_t rehandshakesRemaining = 1;
  auto tryRehandshake = [&]() -> bool {
    if (rehandshakesRemaining == 0) return false;
    --rehandshakesRemaining;
    const uint32_t previousNonce = nonce;
    nonce = nextNonce();
    if (nonce == previousNonce) nonce = previousNonce == UINT32_MAX ? 1U : previousNonce + 1U;
    if (!sendHello() || r.payload.op != Op::Offer || r.payload.size != sizeof(Manifest) ||
        memcmp(r.payload.data, &manifest, sizeof(manifest)) != 0) {
      return false;
    }
    q.payload = {};
    q.payload.op = Op::Read;
    return true;
  };
  struct AdcMeasurementGuard {
    AdcReader& adc;
    bool active = false;
    ~AdcMeasurementGuard() {
      if (active) adc.cancelBatteryMeasurement();
    }
  } adcGuard{adc, false};
  q.payload = {};
  q.payload.op = Op::Read;
  while (offset < manifest.imageSize && millis() - started < kSessionMs) {
    q.payload.offset = offset;
    q.payload.size = largeResp ? static_cast<uint16_t>(kLargeBlockSize) : 0U;
    const uint32_t expectedBytes = min(blockSize, manifest.imageSize - offset);
    const uint8_t* blockData = nullptr;
    if (largeResp) {
      q.payload.nonce = nonce;
      lil::protocol::finalizePacket(&q, sizeof(lil::protocol::PacketHeader) + readPayloadSize,
                                    kMessageType, ++sequence, readPayloadSize);
      const bool exchanged = radio.otaExchangeLarge(config.stationMac, q, *largeResp);
      if (exchanged && largeResp->payload.op == Op::Data &&
          largeResp->payload.offset == offset &&
          largeResp->payload.size == expectedBytes) {
        blockData = largeResp->payload.data;
      } else if (exchanged && largeResp->payload.op == Op::Idle) {
        if (tryRehandshake()) continue;
        ok = false; break;
      } else {
        // Fall back mid-session from 1024-byte ESP-NOW v2 frames to standard
        // 192-byte blocks on RF loss so weak links finish in the same wake.
        largeResp.reset();
        blockSize = static_cast<uint32_t>(kBlockSize);
        // The next Read overwrites offset and size. The request data remains zero.
        continue;
      }
    } else {
      const bool exchanged = exchange(readPayloadSize);
      if (!exchanged) { ok = false; break; }
      if (r.payload.op == Op::Idle) {
        if (tryRehandshake()) continue;
        ok = false; break;
      }
      if (r.payload.op != Op::Data || r.payload.offset != offset ||
          r.payload.size != expectedBytes) {
        ok = false; break;
      }
      blockData = r.payload.data;
    }
    // Assemble full 4 KiB flash sectors from incoming OTA response blocks.
    // The final short sector is flushed before verification as well.
    uint32_t consumed = 0;
    while (consumed < expectedBytes) {
      const uint32_t count = min(expectedBytes - consumed,
                                 static_cast<uint32_t>(kSectorSize) - buffered);
      memcpy(writeBuffer.get() + buffered, blockData + consumed, count);
      buffered += count; offset += count; consumed += count;
      if (buffered == kSectorSize || offset == manifest.imageSize) {
        if (esp_ota_write(handle, writeBuffer.get(), buffered) != ESP_OK ||
            mbedtls_sha256_update(&hash, writeBuffer.get(), buffered) != 0) {
          interruptionFailure = Failure::FlashWrite; ok = false; break;
        }
        buffered = 0;
        if (offset % kCheckpointBytes == 0 && offset < manifest.imageSize) {
          checkpoint.offset = offset;
          if (!saveCheckpoint(prefs, checkpoint, hash)) {
            interruptionFailure = Failure::FlashWrite; ok = false; break;
          }
          durableOffset = offset;
        }
        // Radio waits already yield between packets. Yield explicitly only
        // after a flash sector, rather than adding a delay to every packet.
        delay(1);
      }
    }
    if (!ok) break;
    // Start V4 ADC divider settling ahead of the 64 KiB battery check so the
    // 100 ms RC wait overlaps OTA block transfers instead of stalling the radio.
    const uint32_t blockRem = offset % 65536;
    if (blockRem >= 65536 - 2 * kSectorSize && blockRem < 65536 - 2 * kSectorSize + blockSize) {
      adc.startBatteryMeasurement();
      adcGuard.active = true;
    }
    if (blockRem < blockSize) {
      adcGuard.active = false;
      battery = adc.finishBatteryMeasurement(config.batteryCalibrationFactor);
      if (!battery.valid || battery.millivolts < minimumUpdateMv) {
        interruption = State::LowBattery; ok = false; break;
      }
    }
  }
  if (!ok || offset != manifest.imageSize) {
    if (ok && offset != manifest.imageSize) interruptionFailure = Failure::SessionTimeout;
    if (interruption == State::LowBattery) interruptionFailure = Failure::LowBattery;
    esp_ota_abort(handle); mbedtls_sha256_free(&hash);
#if SENSOR_LOW_BATTERY_PAUSE_MV > 0
    // Let the caller shut down and enter protection sleep without spending
    // another multi-retry radio window at an unsafe or invalid voltage.
    if (!battery.valid || battery.millivolts < SENSOR_LOW_BATTERY_PAUSE_MV) return;
#endif
    status(interruption, durableOffset, interruptionFailure); return;
  }
  status(State::Verifying, offset);
  uint8_t digest[32];
  ok = mbedtls_sha256_finish(&hash, digest) == 0 && !memcmp(digest, manifest.sha256, 32);
  mbedtls_sha256_free(&hash);
  if (!ok) { esp_ota_abort(handle); prefs.remove("checkpoint"); status(State::Rejected, offset, Failure::DigestMismatch); return; }
  if (esp_ota_end(handle) != ESP_OK) { prefs.remove("checkpoint"); status(State::Rejected, offset, Failure::ImageValidation); return; }
  // Persist the attempted release before selecting it, allowing the old image
  // to report a bootloader rollback after a crash or failed communication test.
  if (prefs.putUInt("attempted", manifest.release) != sizeof(uint32_t)) {
    status(State::Rejected, offset, Failure::BootSelection); return;
  }
  rtcOtaCache.signature = 0;
  if (esp_ota_set_boot_partition(target) != ESP_OK) {
    prefs.remove("attempted");
    status(State::Rejected, offset, Failure::BootSelection); return;
  }
  prefs.remove("checkpoint");
  status(State::Rebooting, offset);
  prefs.end();
  ESP.restart();
}
}
