#include "ota_service.h"
#include "identity_text.h"
#include "sensor_timing.h"
#ifdef ESP_PLATFORM
#include <esp_heap_caps.h>
#include <esp_timer.h>
#endif
#include <mbedtls/sha256.h>
#include <new>

namespace station {
OtaService otaService;
namespace {
constexpr uint32_t kJobMagic = 0x31424f4a;
uint64_t monotonicNowMs() {
#ifdef ESP_PLATFORM
  return lil::timing::signedUsToMs(esp_timer_get_time());
#else
  return static_cast<uint64_t>(millis());
#endif
}
struct Lock {
  SemaphoreHandle_t mutex;
  bool held;
  explicit Lock(SemaphoreHandle_t m, TickType_t wait = portMAX_DELAY) : mutex(m), held(m && xSemaphoreTake(m, wait) == pdTRUE) {}
  ~Lock() { if (held) xSemaphoreGive(mutex); }
};
bool active(lil::ota::State s) {
  using S = lil::ota::State;
  return s != S::Success && s != S::Cancelled && s != S::Rejected && s != S::RolledBack;
}
}
void OtaService::clearReadCache() {
#ifdef ESP_PLATFORM
  if (readCache_) {
    if (readCachePsram_) heap_caps_free(readCache_);
    else delete[] readCache_;
    readCache_ = nullptr;
  }
  readCacheCapacity_ = 0;
  readCachePsram_ = false;
#else
  readCache_.reset();
#endif
  readCacheBytes_ = 0;
}
void OtaService::resetTransfer() {
  clearReadCache();
  activeNonce_ = 0;
  hasActiveNonce_ = false;
  lastRequestMs_ = 0;
}
bool OtaService::begin() {
  resetTransfer();
  mutex_ = xSemaphoreCreateMutex();
  partition_ = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
      static_cast<esp_partition_subtype_t>(0x40), "ota_store");
  if (!mutex_ || !preferences_.begin("ota_station", false)) return false;
  if (preferences_.getBytes("nodes", nodes_, sizeof(nodes_)) != sizeof(nodes_)) {
    for (auto& node : nodes_) node = Node{};
  } else {
    // Reject malformed stored versions before JSON or String conversion.
    for (auto& node : nodes_)
      if (node.identity.release && !lil::ota::validIdentity(node.identity)) node = Node{};
  }
  if (preferences_.getBytes("job", &job_, sizeof(job_)) != sizeof(job_) ||
      job_.magic != kJobMagic || !lil::ota::verifyManifest(job_.manifest)) job_ = Job{};
  return partition_ != nullptr;
}
bool OtaService::save(const Job& job) {
  return preferences_.putBytes("job", &job, sizeof(job)) == sizeof(job);
}
const OtaService::Node* OtaService::findReportedNode(const uint8_t mac[6]) const {
  if (!mac) return nullptr;
  for (const auto& node : nodes_) {
    if (node.identity.release && !memcmp(mac, node.mac, sizeof(node.mac))) return &node;
  }
  return nullptr;
}
bool OtaService::startUpload(const uint8_t mac[6], String& error) {
  Lock lock(mutex_);
  if (!lock.held) { error = "OTA service unavailable"; return false; }
  if (!partition_) { error = "OTA staging partition missing; install the station base image by USB"; return false; }
  if (uploading_.load(std::memory_order_acquire) || (job_.magic == kJobMagic && active(job_.state))) {
    error = "Cancel or finish the existing update first"; return false;
  }
  if (!findReportedNode(mac)) {
    error = "Node has not reported OTA support; install the sensor base image by USB first";
    return false;
  }
  // Invalidate the staged package durably before changing the current job.
  static constexpr Job empty{};
  if (!save(empty)) { error = "Cannot persist update state"; return false; }
  job_ = empty;
  resetTransfer();
  memcpy(job_.mac, mac, 6);
  uploading_.store(true, std::memory_order_release);
  uploadFailed_ = false;
  written_ = erased_ = 0;
  return true;
}
bool OtaService::upload(const uint8_t* bytes, size_t size) {
  Lock lock(mutex_);
  if (!lock.held) return false;
  const size_t capacity = partition_ ? min(size_t(partition_->size), sizeof(lil::ota::Manifest) + size_t(lil::ota::kSlotSize)) : 0;
  if (!uploading_.load(std::memory_order_acquire) || uploadFailed_ || (!bytes && size) ||
      written_ > capacity || size > capacity - written_) {
    uploadFailed_ = true; return false;
  }
  if (!size) return true;
  const uint32_t end = written_ + size;
  while (erased_ < end) {
    if (erased_ > partition_->size || partition_->size - erased_ < 4096U ||
        esp_partition_erase_range(partition_, erased_, 4096) != ESP_OK) {
      uploadFailed_ = true; return false;
    }
    erased_ += 4096;
  }
  if (esp_partition_write(partition_, written_, bytes, size) != ESP_OK) { uploadFailed_ = true; return false; }
  written_ = end;
  return true;
}
static bool hashPartitionImage(const esp_partition_t* partition,
                               uint32_t imageSize, uint8_t* buffer,
                               size_t chunkSize, const uint8_t expected[32]) {
  mbedtls_sha256_context hash;
  mbedtls_sha256_init(&hash);
  bool ok = mbedtls_sha256_starts(&hash, 0) == 0;
  uint8_t digest[32];
  uint32_t sinceYield = 0;
  for (uint32_t offset = 0; ok && offset < imageSize;) {
    const size_t count = min(chunkSize, static_cast<size_t>(imageSize - offset));
    ok = esp_partition_read(partition, sizeof(lil::ota::Manifest) + offset, buffer, count) == ESP_OK &&
         mbedtls_sha256_update(&hash, buffer, count) == 0;
    offset += count;
    sinceYield += count;
    if (sinceYield >= 65536U) {
      sinceYield = 0;
      delay(1);
    }
  }
  ok = ok && mbedtls_sha256_finish(&hash, digest) == 0 && !memcmp(digest, expected, 32);
  mbedtls_sha256_free(&hash);
  return ok;
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
static bool hashPartitionImageWithStackFallback(const esp_partition_t* partition,
                                                uint32_t imageSize,
                                                const uint8_t expected[32]) {
  uint8_t stackBuffer[512];
  return hashPartitionImage(partition, imageSize, stackBuffer, sizeof(stackBuffer), expected);
}

bool OtaService::finishUpload(String& error) {
  Lock lock(mutex_);
  if (!lock.held) { error = "OTA service unavailable."; return false; }
  if (!uploading_.load(std::memory_order_acquire)) { error = "No firmware upload is active."; return false; }
  // Keep uploading_ asserted throughout flash read and SHA-256 verification so
  // radio pull requests decline immediately without waiting on mutex_.
  struct ClearUpload {
    std::atomic<bool>& flag;
    Job& job;
    ~ClearUpload() {
      if (job.magic != kJobMagic) job = Job{};
      flag.store(false, std::memory_order_release);
    }
  } clearUpload{uploading_, job_};
  if (uploadFailed_) { error = "The package could not be written to station storage."; return false; }
  if (written_ < sizeof(job_.manifest)) { error = "The selected file is incomplete and contains no OTA manifest."; return false; }
  if (esp_partition_read(partition_, 0, &job_.manifest, sizeof(job_.manifest)) != ESP_OK) {
    error = "The station could not read the uploaded package from flash."; return false;
  }
  if (!lil::ota::validManifest(job_.manifest)) {
    error = "This is not a valid W-Charger sensor .ota package. Select the signed .ota file, not firmware.bin or a factory image."; return false;
  }
  if (written_ != sizeof(job_.manifest) + job_.manifest.imageSize) {
    error = "The firmware package is incomplete or contains unexpected trailing data."; return false;
  }
  if (!lil::ota::verifyManifest(job_.manifest)) {
    error = "The package signature is not trusted by this station. Build and sign it with this installation's OTA key."; return false;
  }
  const Node* selected = findReportedNode(job_.mac);
  if (!selected) {
    error = "The selected sensor has not reported OTA support. Install the 4.0.0 base firmware by USB first."; return false;
  }
  if (selected->identity.pcb != job_.manifest.pcb) {
    error = "Board mismatch: the selected sensor is PCB V" + String(selected->identity.pcb) +
            ", but the package targets PCB V" + String(job_.manifest.pcb) + ".";
    return false;
  }
  if (selected->identity.protocol != job_.manifest.protocol) {
    error = "Protocol mismatch: the package is incompatible with the selected sensor firmware.";
    return false;
  }
  if (selected->identity.release >= job_.manifest.release) {
    error = "No update available: the sensor already runs " + String(selected->identity.version) +
            " and the package contains " + String(job_.manifest.version) +
            ". Build a newer release before uploading it.";
    return false;
  }
#ifdef ESP_PLATFORM
  // Use a 4 KiB internal DMA-capable buffer so SPI flash reads and hardware
  // SHA-256 GDMA avoid double MSPI traffic through PSRAM.
  constexpr size_t kVerifyChunkSize = 4096;
  uint8_t* dmaBuf = static_cast<uint8_t*>(
      heap_caps_malloc(kVerifyChunkSize, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
  const bool ok = dmaBuf
      ? hashPartitionImage(partition_, job_.manifest.imageSize,
                           dmaBuf, kVerifyChunkSize, job_.manifest.sha256)
      : hashPartitionImageWithStackFallback(partition_, job_.manifest.imageSize,
                                            job_.manifest.sha256);
  if (dmaBuf) heap_caps_free(dmaBuf);
#else
  constexpr size_t kVerifyChunkSize = 8192;
  std::unique_ptr<uint8_t[]> chunkBuffer(new (std::nothrow) uint8_t[kVerifyChunkSize]);
  const bool ok = chunkBuffer
      ? hashPartitionImage(partition_, job_.manifest.imageSize,
                           chunkBuffer.get(), kVerifyChunkSize, job_.manifest.sha256)
      : hashPartitionImageWithStackFallback(partition_, job_.manifest.imageSize,
                                            job_.manifest.sha256);
#endif
  if (!ok) { error = "The uploaded firmware data does not match the signed SHA-256 digest. Upload the package again."; return false; }
  job_.magic = kJobMagic;
  job_.state = lil::ota::State::Waiting;
  job_.failure = lil::ota::Failure::None;
  job_.confirmed = 0;
  activeNonce_ = 0;
  hasActiveNonce_ = false;
  lastRequestMs_ = 0;
  if (!save()) { job_.magic = 0; error = "Cannot persist update job"; return false; }
  return true;
}
void OtaService::abortUpload() {
  Lock lock(mutex_);
  if (!lock.held) return;
  uploading_.store(false, std::memory_order_release); uploadFailed_ = true; written_ = erased_ = 0; clearReadCache();
}
bool OtaService::saveProgress(lil::ota::State state, lil::ota::Failure failure, uint32_t confirmed) {
  const auto previousState = job_.state;
  const auto previousFailure = job_.failure;
  const uint32_t previousConfirmed = job_.confirmed;
  if (state == previousState && failure == previousFailure && confirmed == previousConfirmed)
    return true;
  job_.state = state;
  job_.failure = failure;
  job_.confirmed = confirmed;
  if (save()) return true;
  job_.state = previousState;
  job_.failure = previousFailure;
  job_.confirmed = previousConfirmed;
  return false;
}

bool OtaService::cancel() {
  Lock lock(mutex_);
  if (!lock.held || uploading_.load(std::memory_order_acquire) || job_.magic != kJobMagic) return false;
  if (!saveProgress(lil::ota::State::Cancelled, job_.failure, job_.confirmed)) return false;
  resetTransfer();
  return true;
}
bool OtaService::forget(const uint8_t* mac) {
  Lock lock(mutex_);
  if (!lock.held || uploading_.load(std::memory_order_acquire)) return false;
  bool saved = true;
  if (!mac || !memcmp(job_.mac, mac, 6)) {
    job_ = Job{};
    saved = save();
    // Keep the target for a same-MAC retry, but leave the job inactive.
    if (!saved && mac) memcpy(job_.mac, mac, sizeof(job_.mac));
    resetTransfer();
  }
  for (auto& node : nodes_) if (!mac || !memcmp(node.mac, mac, 6)) node = Node{};
  return preferences_.putBytes("nodes", nodes_, sizeof(nodes_)) == sizeof(nodes_) && saved;
}
bool OtaService::readImage(uint32_t offset, uint8_t* output, size_t size) {
  // Called only with the job lock held and after the usual target/nonce checks.
  // A failed allocation or speculative read must retain the direct-read path.
#ifdef ESP_PLATFORM
  if (!readCache_) {
    readCache_ = static_cast<uint8_t*>(
        heap_caps_malloc(kPsramReadCacheSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (readCache_) {
      readCacheCapacity_ = kPsramReadCacheSize;
      readCachePsram_ = true;
    } else {
      readCache_ = new (std::nothrow) uint8_t[kReadCacheSize];
      readCacheCapacity_ = readCache_ ? kReadCacheSize : 0;
      readCachePsram_ = false;
    }
  }
  auto* cache = readCache_;
  const size_t capacity = readCacheCapacity_;
#else
  if (!readCache_) readCache_.reset(new (std::nothrow) uint8_t[kReadCacheSize]);
  auto* cache = readCache_.get();
  constexpr size_t capacity = kReadCacheSize;
#endif
  if (cache && capacity >= size) {
    bool hit = offset >= readCacheOffset_ && readCacheBytes_ >= size &&
        offset - readCacheOffset_ <= readCacheBytes_ - size;
    if (!hit) {
      readCacheBytes_ = 0;
      const size_t count = min(capacity, size_t(job_.manifest.imageSize - offset));
      if (esp_partition_read(partition_, sizeof(lil::ota::Manifest) + offset,
                             cache, count) == ESP_OK) {
        readCacheOffset_ = offset; readCacheBytes_ = count; hit = true;
      }
    }
    if (hit) { memcpy(output, cache + (offset - readCacheOffset_), size); return true; }
  }
  return esp_partition_read(partition_, sizeof(lil::ota::Manifest) + offset, output, size) == ESP_OK;
}
bool OtaService::needsHello(const uint8_t mac[6]) const {
  if (!mac || uploading_.load(std::memory_order_acquire)) return false;
  // Never block the high-priority ESP-NOW reply path; fall back conservatively
  // to requesting Hello if the web/upload path currently owns the OTA mutex.
  Lock lock(mutex_, 0);
  if (!lock.held) return true;
  if (job_.magic == kJobMagic && active(job_.state) &&
      memcmp(job_.mac, mac, 6) == 0) {
    return true;
  }
  return findReportedNode(mac) == nullptr;
}
bool OtaService::respond(const uint8_t mac[6], const lil::ota::Packet& request,
                        lil::ota::Packet& response) {
  using namespace lil::ota;
  // Upload erases and package verification must not stall normal telemetry.
  // Allow a brief bounded wait when no upload is active so short /api/ota web
  // polls cannot drop in-flight ESP-NOW OTA blocks.
  if (uploading_.load(std::memory_order_acquire)) return false;
#ifdef ESP_PLATFORM
  Lock lock(mutex_, pdMS_TO_TICKS(5));
#else
  Lock lock(mutex_, 0);
#endif
  if (!lock.held) return false;
  const auto& q = request.payload;
  auto& r = response.payload;
  const uint32_t nonce = q.nonce;
  const uint32_t offset = q.offset;
  r.nonce = nonce;
  r.offset = offset;
  r.state = State::Waiting;
  r.size = 0;
  r.op = Op::Idle;
  const bool target = job_.magic == kJobMagic && !memcmp(mac, job_.mac, 6);
  if (q.op == Op::Hello && q.size == sizeof(Identity)) {
    Identity identity;
    memcpy(&identity, q.data, sizeof(identity));
    if (!validIdentity(identity) || !identity.release) return false;
    Node* slot = nullptr;
    for (auto& n : nodes_) {
      if (!memcmp(n.mac, mac, 6)) { slot = &n; break; }
      if (!slot && !n.identity.release) slot = &n;
    }
    if (slot) {
      // Battery changes are live diagnostics, not reasons to wear NVS.
      const bool changed = slot->identity.release != identity.release ||
                           slot->identity.pcb != identity.pcb ||
                           strncmp(slot->identity.version, identity.version,
                                   sizeof(identity.version)) != 0 ||
                           memcmp(slot->identity.build, identity.build, 32) != 0;
      if (changed) {
        const Node previous = *slot;
        memcpy(slot->mac, mac, 6);
        slot->identity = identity;
        if (preferences_.putBytes("nodes", nodes_, sizeof(nodes_)) != sizeof(nodes_)) {
          *slot = previous;
          return false;
        }
      } else {
        slot->identity.batteryMv = identity.batteryMv;
      }
    }
    if (target && active(job_.state)) {
      hasActiveNonce_ = false;
      if (identity.pcb != job_.manifest.pcb) {
        if (!saveProgress(State::Rejected, Failure::HardwareMismatch, job_.confirmed)) return false;
      } else if (identity.release >= job_.manifest.release && q.state == State::Success) {
        if (!saveProgress(State::Success, Failure::None, job_.manifest.imageSize)) return false;
      } else if (q.state == State::RolledBack) {
        if (!saveProgress(State::RolledBack, Failure::TrialBootFailed, job_.confirmed)) return false;
      } else if (identity.release < job_.manifest.release) {
        activeNonce_ = nonce;
        hasActiveNonce_ = true;
        r.op = Op::Offer; r.size = sizeof(Manifest);
#ifdef ESP_PLATFORM
        r.offset = kOfferCompactRead | kOfferLargeBlock;
#else
        r.offset = kOfferCompactRead;
#endif
        memcpy(r.data, &job_.manifest, sizeof(Manifest));
      }
    }
  } else if (target && hasActiveNonce_ && nonce == activeNonce_ && active(job_.state) && !uploading_.load(std::memory_order_acquire) && partition_) {
    if (q.op == Op::Read && offset < job_.manifest.imageSize) {
      r.size = min(static_cast<uint32_t>(kBlockSize), job_.manifest.imageSize - offset);
      if (!readImage(offset, r.data, r.size)) return false;
      r.op = Op::Data;
      job_.confirmed = offset; // The next request confirms receipt of the previous block.
      job_.state = State::Transferring;
    } else if (q.op == Op::Status && (q.state == State::Verifying || q.state == State::Rebooting ||
               q.state == State::Paused || q.state == State::LowBattery || q.state == State::Rejected)) {
      const Failure failure = q.size == 1 ? static_cast<Failure>(q.data[0]) : Failure::None;
      const uint32_t confirmed = min(offset, job_.manifest.imageSize);
      if (!saveProgress(q.state, failure, confirmed)) return false;
      clearReadCache();
    }
  }
  if (target) {
    if (!active(job_.state)) clearReadCache();
    lastRequestMs_ = monotonicNowMs();
  }
  // Legacy responses cover the complete fixed-size payload, including unused bytes.
  if (r.size < sizeof(r.data)) memset(r.data + r.size, 0, sizeof(r.data) - r.size);
  lil::protocol::finalize(response, kMessageType, request.header.sequence);
  return true;
}

size_t OtaService::respondWire(const uint8_t mac[6],
                               const lil::ota::Packet& request,
                               uint8_t* wireOut, size_t wireCap) {
  using namespace lil::ota;
  if (!wireOut || !mac || wireCap < sizeof(Packet)) return 0;
  const auto& q = request.payload;
  if (q.op == Op::Read && q.size == kLargeBlockSize && wireCap >= sizeof(LargePacket)) {
    if (uploading_.load(std::memory_order_acquire)) return 0;
#ifdef ESP_PLATFORM
    Lock lock(mutex_, pdMS_TO_TICKS(5));
#else
    Lock lock(mutex_, 0);
#endif
    if (!lock.held) return 0;
    const uint32_t offset = q.offset;
    const uint32_t nonce = q.nonce;
    const uint32_t imageSize = job_.manifest.imageSize;
    if (job_.magic == kJobMagic && !memcmp(mac, job_.mac, 6) &&
        hasActiveNonce_ && nonce == activeNonce_ && active(job_.state) &&
        !uploading_.load(std::memory_order_acquire) && partition_ && offset < imageSize) {
      // Only the initialized prefix and the exact image bytes enter the CRC and wire.
      auto* large = new (wireOut) LargePacket;
      const uint16_t size = min(static_cast<uint32_t>(kLargeBlockSize), imageSize - offset);
      large->payload.nonce = nonce;
      large->payload.offset = offset;
      large->payload.op = Op::Data;
      large->payload.state = State::Waiting;
      large->payload.size = size;
      if (!readImage(offset, large->payload.data, size)) return 0;
      job_.confirmed = offset;
      job_.state = State::Transferring;
      lastRequestMs_ = monotonicNowMs();
      const size_t payloadLen = offsetof(LargePayload, data) + size;
      const size_t wireLen = sizeof(lil::protocol::PacketHeader) + payloadLen;
      lil::protocol::finalizePacket(large, wireLen, kMessageType,
                                    request.header.sequence, payloadLen);
      return wireLen;
    }
  }
  auto* response = new (wireOut) Packet;
  return respond(mac, request, *response) ? sizeof(Packet) : 0;
}

void OtaService::json(JsonObject output) {
  Lock lock(mutex_);
  if (!lock.held) {
    output["available"] = false;
    output["uploading"] = false;
    return;
  }
  output["available"] = partition_ != nullptr;
  output["uploading"] = uploading_.load(std::memory_order_acquire);
  JsonArray nodes = output["nodes"].to<JsonArray>();
  char macBuf[18];
  for (const auto& n : nodes_) {
    const uint32_t release = n.identity.release;
    if (!release) continue;
    JsonObject node = nodes.add<JsonObject>();
    formatMacText(n.mac, macBuf);
    node["mac"] = macBuf; node["pcb"] = n.identity.pcb;
    // A const array would be treated as a static literal including padding.
    node["version"] = static_cast<const char*>(n.identity.version);
    node["release"] = release;
    char build[17];
    formatBuildPrefix(n.identity.build, build);
    node["build"] = build;
  }
  if (job_.magic == kJobMagic) {
    formatMacText(job_.mac, macBuf);
    output["mac"] = macBuf; output["targetVersion"] = static_cast<const char*>(job_.manifest.version);
    auto state = job_.state;
    if (state == lil::ota::State::Transferring) {
      const uint64_t nowMs = monotonicNowMs();
      if (nowMs >= lastRequestMs_ && nowMs - lastRequestMs_ > 15000ULL)
        state = lil::ota::State::Paused;
    }
    output["state"] = lil::ota::stateName(state);
    output["reason"] = lil::ota::failureName(job_.failure);
    output["bytes"] = job_.confirmed; output["total"] = uint32_t(job_.manifest.imageSize);
  }
}
}
