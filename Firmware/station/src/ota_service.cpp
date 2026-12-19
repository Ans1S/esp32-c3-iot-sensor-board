#include "ota_service.h"
#include "identity_text.h"
#include "sensor_timing.h"
#ifdef ESP_PLATFORM
#include <esp_heap_caps.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <miniz.h>
#endif
#include <mbedtls/sha256.h>
#include <algorithm>
#include <new>

namespace station {
OtaService otaService;

namespace {
constexpr uint32_t kSlotHeaderMagic = 0x5332544FUL;   // "OT2S"
constexpr uint16_t kSlotFormatChunked = 2;
constexpr uint32_t kPersistedStateMagic = 0x324C534FUL;  // "OSL2"
constexpr uint32_t kPersistedStateVersion = 1;
constexpr uint64_t kTransferLeaseTimeoutMs = 5000ULL;
constexpr uint64_t kPausedDisplayTimeoutMs = 15000ULL;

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
  explicit Lock(SemaphoreHandle_t m, TickType_t wait = portMAX_DELAY)
      : mutex(m), held(m && xSemaphoreTake(m, wait) == pdTRUE) {}
  ~Lock() {
    if (held) xSemaphoreGive(mutex);
  }
};

void* allocBuffer(size_t bytes, bool& usedPsram, bool preferPsram = true) {
  usedPsram = false;
#ifdef ESP_PLATFORM
  if (preferPsram) {
    void* p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p) {
      usedPsram = true;
      return p;
    }
  }
  return heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
#else
  (void)preferPsram;
  return new (std::nothrow) uint8_t[bytes];
#endif
}

void freeBuffer(void* ptr, bool usedPsram) {
  if (!ptr) return;
#ifdef ESP_PLATFORM
  (void)usedPsram;
  heap_caps_free(ptr);
#else
  (void)usedPsram;
  delete[] static_cast<uint8_t*>(ptr);
#endif
}

#ifndef ESP_PLATFORM
// Compact deterministic LZ77 codec for host unit tests so host verification
// exercises both compressed and raw chunk storage paths, corrupt-chunk detection
// and full 1.25 MiB slot sizing inside an 896 KiB half-slot.
size_t hostLzCompress(const uint8_t* src, size_t srcLen, uint8_t* dst, size_t dstCap) {
  constexpr size_t kWindow = 1024;
  constexpr size_t kMinMatch = 3;
  constexpr size_t kMaxMatch = 34;
  size_t i = 0, out = 0, litStart = 0;
  auto flushLits = [&](size_t end) -> bool {
    while (litStart < end) {
      const size_t n = std::min<size_t>(128, end - litStart);
      if (out + 1 + n > dstCap) return false;
      dst[out++] = static_cast<uint8_t>(n - 1);
      memcpy(dst + out, src + litStart, n);
      out += n;
      litStart += n;
    }
    return true;
  };
  while (i < srcLen) {
    size_t bestLen = 0, bestDist = 0;
    if (i + kMinMatch <= srcLen) {
      const size_t minPos = i > kWindow ? i - kWindow : 0;
      const uint8_t b0 = src[i], b1 = src[i + 1], b2 = src[i + 2];
      // Fast bounded search over recent bytes.
      size_t probes = 0;
      for (size_t pos = i; pos > minPos && probes < 256; --pos) {
        const size_t p = pos - 1;
        if (src[p] == b0 && src[p + 1] == b1 && src[p + 2] == b2) {
          ++probes;
          size_t len = 3;
          const size_t limit = std::min(kMaxMatch, srcLen - i);
          while (len < limit && src[p + len] == src[i + len]) ++len;
          if (len > bestLen) {
            bestLen = len;
            bestDist = i - p;
            if (len == kMaxMatch) break;
          }
        }
      }
    }
    if (bestLen >= kMinMatch) {
      if (!flushLits(i)) return 0;
      if (out + 2 > dstCap) return 0;
      const uint32_t d = static_cast<uint32_t>(bestDist - 1);
      const uint32_t l = static_cast<uint32_t>(bestLen - kMinMatch);
      dst[out++] = static_cast<uint8_t>(0x80U | (l << 2U) | ((d >> 8U) & 0x03U));
      dst[out++] = static_cast<uint8_t>(d & 0xFFU);
      i += bestLen;
      litStart = i;
    } else {
      ++i;
    }
  }
  if (!flushLits(srcLen)) return 0;
  return out + 16 < srcLen ? out : 0;
}

bool hostLzDecompress(const uint8_t* src, size_t srcLen, uint8_t* dst, size_t expectedLen) {
  size_t in = 0, out = 0;
  while (in < srcLen) {
    const uint8_t tok = src[in++];
    if ((tok & 0x80U) == 0U) {
      const size_t n = size_t(tok & 0x7FU) + 1U;
      if (in + n > srcLen || out + n > expectedLen) return false;
      memcpy(dst + out, src + in, n);
      in += n;
      out += n;
    } else {
      if (in >= srcLen) return false;
      const size_t len = size_t((tok >> 2U) & 0x1FU) + 3U;
      const size_t dist = ((size_t(tok & 0x03U) << 8U) | src[in++]) + 1U;
      if (dist > out || out + len > expectedLen) return false;
      for (size_t k = 0; k < len; ++k) {
        dst[out] = dst[out - dist];
        ++out;
      }
    }
  }
  return out == expectedLen;
}
#endif

size_t compressChunkData(const uint8_t* raw, size_t rawLen, uint8_t* outBuf,
                         size_t outCap, void* compressorState) {
  if (!raw || !outBuf || rawLen == 0 || outCap < rawLen) return 0;
#ifdef ESP_PLATFORM
  if (!compressorState) return 0;
  auto* comp = static_cast<tdefl_compressor*>(compressorState);
  // Fast greedy raw-DEFLATE via ESP32-S3 hardware Mask ROM (0 flash cost).
  if (tdefl_init(comp, nullptr, nullptr, TDEFL_GREEDY_PARSING_FLAG | 16) != TDEFL_STATUS_OKAY) {
    return 0;
  }
  size_t inPos = 0, outPos = 0;
  tdefl_status st = TDEFL_STATUS_OKAY;
  while (st == TDEFL_STATUS_OKAY) {
    size_t inAvail = rawLen - inPos;
    size_t outAvail = outCap - outPos;
    st = tdefl_compress(comp, raw + inPos, &inAvail, outBuf + outPos, &outAvail, TDEFL_FINISH);
    inPos += inAvail;
    outPos += outAvail;
    if (st == TDEFL_STATUS_OKAY && outPos >= outCap) return 0;
  }
  if (st != TDEFL_STATUS_DONE || inPos != rawLen || outPos == 0 || outPos + 16 >= rawLen) {
    return 0;
  }
  return outPos;
#else
  (void)compressorState;
  return hostLzCompress(raw, rawLen, outBuf, outCap);
#endif
}

bool decompressChunkData(const uint8_t* comp, size_t compLen, uint8_t* rawOut,
                         size_t expectedRawLen, void* decompressorState) {
  if (!comp || !rawOut || compLen == 0 || expectedRawLen == 0) return false;
#ifdef ESP_PLATFORM
  if (!decompressorState) return false;
  auto* decomp = static_cast<tinfl_decompressor*>(decompressorState);
  tinfl_init(decomp);
  size_t inBytes = compLen;
  size_t outBytes = expectedRawLen;
  const tinfl_status st = tinfl_decompress(
      decomp, comp, &inBytes, rawOut, rawOut, &outBytes,
      TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
  return st == TINFL_STATUS_DONE && inBytes == compLen && outBytes == expectedRawLen;
#else
  (void)decompressorState;
  return hostLzDecompress(comp, compLen, rawOut, expectedRawLen);
#endif
}

bool stateTerminal(lil::ota::State s) {
  using S = lil::ota::State;
  return s == S::Success || s == S::Cancelled || s == S::Rejected || s == S::RolledBack;
}

bool validPersistedStateEnum(uint8_t value) {
  return value <= static_cast<uint8_t>(lil::ota::State::Cancelled);
}

bool validPersistedFailureEnum(uint8_t value) {
  return value <= static_cast<uint8_t>(lil::ota::Failure::SessionTimeout);
}
}  // namespace

uint32_t OtaService::slotBaseOffset(size_t slotIndex) const {
  if (!partition_ || slotIndex >= kSlotCount) return 0;
  const uint32_t half = (partition_->size / 2U) & ~4095U;
  return slotIndex == 0 ? 0U : half;
}

uint32_t OtaService::slotCapacityBytes(size_t slotIndex) const {
  if (!partition_ || slotIndex >= kSlotCount) return 0;
  const uint32_t half = (partition_->size / 2U) & ~4095U;
  if (slotIndex == 0) return half;
  return (partition_->size - half) & ~4095U;
}

bool OtaService::validSlotHeader(const SlotHeader& h, size_t slotIndex) const {
  if (h.magic != kSlotHeaderMagic || h.format != kSlotFormatChunked ||
      h.chunkSize != kChunkBytes) {
    return false;
  }
  const uint32_t expectedCrc =
      lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&h), offsetof(SlotHeader, headerCrc));
  if (h.headerCrc != expectedCrc) return false;
  if (!lil::ota::validManifest(h.manifest)) return false;
  if (pcbToSlot(h.manifest.pcb) != static_cast<int>(slotIndex)) return false;
  const uint32_t expectedChunks =
      (h.manifest.imageSize + kChunkBytes - 1U) / kChunkBytes;
  if (expectedChunks == 0 || expectedChunks > kMaxChunks || h.chunkCount != expectedChunks) {
    return false;
  }
  const uint32_t cap = slotCapacityBytes(slotIndex);
  uint32_t totalRaw = 0;
  uint32_t cursor = lil::ota::kSectorSize;
  for (uint32_t i = 0; i < h.chunkCount; ++i) {
    const auto& c = h.chunks[i];
    const uint32_t expectedRaw =
        std::min<uint32_t>(kChunkBytes, h.manifest.imageSize - totalRaw);
    if (c.rawSize != expectedRaw || c.storedSize == 0 || c.storedSize > c.rawSize ||
        c.flashOffset < cursor || c.flashOffset > cap ||
        c.storedSize > cap - c.flashOffset) {
      return false;
    }
    cursor = c.flashOffset + c.storedSize;
    totalRaw += c.rawSize;
  }
  return totalRaw == h.manifest.imageSize;
}

bool OtaService::loadSlotHeaderFromFlash(size_t slotIndex, SlotHeader& out) const {
  if (!partition_ || slotIndex >= kSlotCount || slotCapacityBytes(slotIndex) < 2U * lil::ota::kSectorSize) {
    return false;
  }
  if (esp_partition_read(partition_, slotBaseOffset(slotIndex), &out, sizeof(out)) != ESP_OK) {
    return false;
  }
  return validSlotHeader(out, slotIndex) && lil::ota::verifyManifest(out.manifest);
}

void OtaService::clearReadCache(bool waitForPrefetch) {
  freeBuffer(readCache_, readCachePsram_);
  readCache_ = nullptr;
  readCachePsram_ = false;
  freeBuffer(compressedReadBuf_, compressedReadPsram_);
  compressedReadBuf_ = nullptr;
  compressedReadPsram_ = false;
  freeBuffer(decompressor_, decompressorPsram_);
  decompressor_ = nullptr;
  decompressorPsram_ = false;
  cachedSlot_ = kSlotCount;
  cachedChunkIndex_ = UINT32_MAX;
  cachedChunkRawSize_ = 0;
#ifdef ESP_PLATFORM
  prefetchReqSlot_ = kSlotCount;
  prefetchReqChunk_ = UINT32_MAX;
  if (prefetchMutex_) {
    // Lock order is strictly mutex_ -> prefetchMutex_. prefetchTaskLoop() never
    // acquires mutex_ while holding prefetchMutex_, so waiting here is deadlock-free
    // and guarantees no concurrent flash read overlaps a slot erase.
    const TickType_t wait = waitForPrefetch ? portMAX_DELAY : 0;
    if (xSemaphoreTake(prefetchMutex_, wait) == pdTRUE) {
      prefetchSlot_ = kSlotCount;
      prefetchChunkIndex_ = UINT32_MAX;
      prefetchGeneration_ = 0;
      prefetchRawSize_ = 0;
      xSemaphoreGive(prefetchMutex_);
    }
  }
#else
  (void)waitForPrefetch;
#endif
}

void OtaService::freeUploadBuffers() {
  for (size_t i = 0; i < 2; ++i) {
    freeBuffer(uploadChunkBuf_[i], uploadChunkPsram_[i]);
    uploadChunkBuf_[i] = nullptr;
    uploadChunkPsram_[i] = false;
  }
  uploadActiveBuf_ = 0;
  uploadChunkUsed_ = 0;
  freeBuffer(uploadCompressedBuf_, uploadCompressedPsram_);
  uploadCompressedBuf_ = nullptr;
  uploadCompressedPsram_ = false;
  freeBuffer(uploadCompressor_, uploadCompressorPsram_);
  uploadCompressor_ = nullptr;
  uploadCompressorPsram_ = false;
}

void OtaService::resetTransferState(size_t slotIndex, bool waitForPrefetch) {
  if (slotIndex < kSlotCount) {
    slotGeneration_[slotIndex].fetch_add(1U, std::memory_order_acq_rel);
  } else {
    for (size_t s = 0; s < kSlotCount; ++s) {
      slotGeneration_[s].fetch_add(1U, std::memory_order_acq_rel);
    }
  }
  if (waitForPrefetch || cachedSlot_ == slotIndex || slotIndex >= kSlotCount) {
    clearReadCache(waitForPrefetch);
  }
  for (size_t i = 0; i < 19; ++i) {
    if (slotIndex >= kSlotCount ||
        pcbToSlot(nodes_[i].identity.pcb) == static_cast<int>(slotIndex)) {
      progress_[i].activeNonce = 0;
      progress_[i].hasActiveNonce = false;
      progress_[i].lastRequestMs = 0;
    }
  }
}

bool OtaService::begin() {
  clearReadCache(false);
  freeUploadBuffers();
  for (size_t s = 0; s < kSlotCount; ++s) {
    slots_[s] = Slot{};
    slotGeneration_[s].store(1U, std::memory_order_release);
  }
  for (auto& n : nodes_) n = Node{};
  for (auto& p : progress_) p = NodeProgress{};
  if (!mutex_) mutex_ = xSemaphoreCreateMutex();
#ifdef ESP_PLATFORM
  if (!prefetchMutex_) prefetchMutex_ = xSemaphoreCreateMutex();
  if (!uploadWorkSem_) uploadWorkSem_ = xSemaphoreCreateBinary();
  if (!uploadDoneSem_) uploadDoneSem_ = xSemaphoreCreateBinary();
#endif
  partition_ = esp_partition_find_first(
      ESP_PARTITION_TYPE_DATA, static_cast<esp_partition_subtype_t>(0x40), "ota_store");
  if (!mutex_ ||
#ifdef ESP_PLATFORM
      !prefetchMutex_ || !uploadWorkSem_ || !uploadDoneSem_ ||
#endif
      !preferences_.begin("ota_station", false)) return false;

  if (preferences_.getBytes("nodes", nodes_, sizeof(nodes_)) != sizeof(nodes_)) {
    for (auto& node : nodes_) node = Node{};
  } else {
    for (auto& node : nodes_) {
      if (node.identity.release && !lil::ota::validIdentity(node.identity)) {
        node = Node{};
      }
    }
  }

  // Keep large boot-only deserialization buffers off the setup() task stack.
  union BootScratch {
    SlotHeader header;
    PersistedState persisted;
    BootScratch() {}
  };
  std::unique_ptr<BootScratch> scratch(new (std::nothrow) BootScratch);
  if (!scratch) return false;

  for (size_t s = 0; s < kSlotCount; ++s) {
    scratch->header = SlotHeader{};
    if (loadSlotHeaderFromFlash(s, scratch->header)) {
      slots_[s].hasPackage = true;
      slots_[s].header = scratch->header;
    }
  }

  scratch->persisted = PersistedState{};
  const bool stateOk =
      preferences_.getBytes("slots2", &scratch->persisted, sizeof(PersistedState)) == sizeof(PersistedState) &&
      scratch->persisted.magic == kPersistedStateMagic &&
      scratch->persisted.version == kPersistedStateVersion &&
      scratch->persisted.crc == lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&scratch->persisted),
                                                     offsetof(PersistedState, crc));
  if (stateOk) {
    for (size_t s = 0; s < kSlotCount; ++s) {
      if (slots_[s].hasPackage &&
          scratch->persisted.controls[s].release == slots_[s].header.manifest.release) {
        slots_[s].control = scratch->persisted.controls[s];
      }
    }
    for (size_t i = 0; i < 19; ++i) {
      const auto& ps = scratch->persisted.nodes[i];
      if (!ps.targetRelease && !ps.failedRelease) continue;
      const int idx = findReportedNodeIndex(ps.mac);
      if (idx < 0) continue;
      auto& p = progress_[idx];
      p.targetRelease = ps.targetRelease;
      p.failedRelease = ps.failedRelease;
      p.confirmed = ps.confirmed;
      p.state = validPersistedStateEnum(ps.state)
                    ? static_cast<lil::ota::State>(ps.state)
                    : lil::ota::State::Waiting;
      p.failure = validPersistedFailureEnum(ps.failure)
                      ? static_cast<lil::ota::Failure>(ps.failure)
                      : lil::ota::Failure::None;
      // After a station restart, a previously transferring node resumes cleanly
      // via a fresh Op::Hello handshake rather than holding a stale nonce.
      if (p.state == lil::ota::State::Transferring) {
        p.state = lil::ota::State::Paused;
      }
    }
  }
  return partition_ != nullptr;
}

bool OtaService::saveState() {
  PersistedState persisted{};
  persisted.magic = kPersistedStateMagic;
  persisted.version = kPersistedStateVersion;
  for (size_t s = 0; s < kSlotCount; ++s) {
    persisted.controls[s] = slots_[s].hasPackage ? slots_[s].control : SlotControl{};
  }
  for (size_t i = 0; i < 19; ++i) {
    if (!nodes_[i].identity.release) continue;
    auto& dst = persisted.nodes[i];
    memcpy(dst.mac, nodes_[i].mac, 6);
    dst.targetRelease = progress_[i].targetRelease;
    dst.failedRelease = progress_[i].failedRelease;
    dst.confirmed = progress_[i].confirmed;
    dst.state = static_cast<uint8_t>(progress_[i].state);
    dst.failure = static_cast<uint8_t>(progress_[i].failure);
  }
  persisted.crc = lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&persisted),
                                       offsetof(PersistedState, crc));
  return preferences_.putBytes("slots2", &persisted, sizeof(persisted)) == sizeof(persisted);
}

int OtaService::findReportedNodeIndex(const uint8_t mac[6]) const {
  if (!mac) return -1;
  for (size_t i = 0; i < 19; ++i) {
    if (nodes_[i].identity.release && !memcmp(mac, nodes_[i].mac, 6)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

const OtaService::Node* OtaService::findReportedNode(const uint8_t mac[6]) const {
  const int idx = findReportedNodeIndex(mac);
  return idx >= 0 ? &nodes_[idx] : nullptr;
}

bool OtaService::nodeEligibleForSlot(size_t nodeIndex, size_t slotIndex) const {
  if (nodeIndex >= 19 || slotIndex >= kSlotCount) return false;
  const auto& slot = slots_[slotIndex];
  const auto& node = nodes_[nodeIndex];
  const auto& prog = progress_[nodeIndex];
  if (!slot.hasPackage || !slot.control.active || !node.identity.release) return false;
  if (node.identity.pcb != slot.header.manifest.pcb) return false;
  if (node.identity.protocol != slot.header.manifest.protocol) return false;
  if (node.identity.release >= slot.header.manifest.release) return false;
  if (slot.control.singleTarget && memcmp(node.mac, slot.control.targetMac, 6) != 0) {
    return false;
  }
  if (prog.failedRelease == slot.header.manifest.release) return false;
  if (prog.targetRelease == slot.header.manifest.release &&
      prog.state == lil::ota::State::Cancelled) {
    return false;
  }
  return true;
}

bool OtaService::anotherNodeTransferring(size_t nodeIndex, uint64_t nowMs) const {
  for (size_t i = 0; i < 19; ++i) {
    if (i == nodeIndex) continue;
    const auto& p = progress_[i];
    if (p.state == lil::ota::State::Transferring && p.hasActiveNonce &&
        nowMs >= p.lastRequestMs && nowMs - p.lastRequestMs <= kTransferLeaseTimeoutMs) {
      return true;
    }
  }
  return false;
}

bool OtaService::saveNodeProgress(size_t nodeIndex, uint32_t targetRelease,
                                  lil::ota::State state, lil::ota::Failure failure,
                                  uint32_t confirmed, bool markFailedRelease) {
  if (nodeIndex >= 19) return false;
  auto& p = progress_[nodeIndex];
  const uint32_t nextFailed = markFailedRelease ? targetRelease : p.failedRelease;
  if (p.targetRelease == targetRelease && p.state == state &&
      p.failure == failure && p.confirmed == confirmed && p.failedRelease == nextFailed) {
    return true;
  }
  const NodeProgress previous = p;
  p.targetRelease = targetRelease;
  p.state = state;
  p.failure = failure;
  p.confirmed = confirmed;
  p.failedRelease = nextFailed;
  if (saveState()) return true;
  p = previous;
  return false;
}

bool OtaService::startUpload(const uint8_t* mac, String& error) {
  Lock lock(mutex_);
  if (!lock.held) {
    error = "OTA service unavailable";
    return false;
  }
  if (!partition_ || slotCapacityBytes(0) < 2U * lil::ota::kSectorSize ||
      slotCapacityBytes(1) < 2U * lil::ota::kSectorSize) {
    error = "OTA staging partition missing; install the station base image by USB";
    return false;
  }
  if (uploading_.load(std::memory_order_acquire)) {
    error = "Another firmware upload is already in progress";
    return false;
  }
  if (mac != nullptr) {
    if (!findReportedNode(mac)) {
      error = "Node has not reported OTA support; install the sensor base image by USB first";
      return false;
    }
    uploadSingleTarget_ = true;
    memcpy(uploadTargetMac_, mac, 6);
  } else {
    uploadSingleTarget_ = false;
    memset(uploadTargetMac_, 0, 6);
  }
  uploadManifestBytes_ = 0;
  uploadManifestParsed_ = false;
  uploadSlotIndex_ = kSlotCount;
  uploadHeader_ = SlotHeader{};
  uploadImageBytesReceived_ = 0;
  uploadFlashWriteOffset_ = 0;
  uploadFlashErased_ = 0;
  uploadActiveBuf_ = 0;
  uploadChunkUsed_ = 0;
#ifdef ESP_PLATFORM
  uploadWorkerInFlight_ = false;
  uploadWorkerOk_ = true;
  uploadWorkerError_ = nullptr;
  if (uploadDoneSem_) (void)xSemaphoreTake(uploadDoneSem_, 0);
#endif
  uploadFailed_ = false;
  uploadErrorDetail_ = "";
  uploading_.store(true, std::memory_order_release);
  return true;
}

String OtaService::uploadError() const {
  Lock lock(mutex_);
  return lock.held ? uploadErrorDetail_ : String();
}

#ifdef ESP_PLATFORM
void OtaService::uploadWorkerEntry(void* context) {
  static_cast<OtaService*>(context)->uploadWorkerLoop();
}

bool OtaService::ensureUploadWorker() {
  if (uploadWorkerTask_) return true;
  if (!uploadWorkSem_ || !uploadDoneSem_) return false;
  // Core 0, priority 2: strictly below lwIP tiT (18), espnow-gateway (19),
  // sys_evt (20), and wifi (23) so idle Core 0 cycles compress and flash
  // chunks in parallel with Core 1 HTTP reception without impacting radio/TCP.
  // ROM tdefl_compress allocates ~4.4 KiB of Huffman/radix-sort arrays on the
  // stack, so give ota-stage 8192 B (matching loopTask).
  if (xTaskCreatePinnedToCore(uploadWorkerEntry, "ota-stage", 8192, this, 2,
                              &uploadWorkerTask_, 0) != pdPASS) {
    uploadWorkerTask_ = nullptr;
    return false;
  }
  return true;
}

bool OtaService::waitForUploadWorker() {
  if (!uploadWorkerInFlight_) return true;
  while (xSemaphoreTake(uploadDoneSem_, pdMS_TO_TICKS(1000)) != pdTRUE) {
    (void)esp_task_wdt_reset();
  }
  uploadWorkerInFlight_ = false;
  if (!uploadWorkerOk_ && uploadWorkerError_) {
    uploadErrorDetail_ = uploadWorkerError_;
    uploadWorkerError_ = nullptr;
  }
  return uploadWorkerOk_;
}

void OtaService::uploadWorkerLoop() {
  for (;;) {
    if (xSemaphoreTake(uploadWorkSem_, portMAX_DELAY) == pdTRUE) {
      const char* err = nullptr;
      uploadWorkerOk_ = flushUploadChunk(uploadChunkBuf_[uploadWorkerBufIdx_],
                                         uploadWorkerBytes_, err);
      uploadWorkerError_ = err;
      xSemaphoreGive(uploadDoneSem_);
    }
  }
}
#endif

bool OtaService::flushUploadChunk(const uint8_t* rawBuf, size_t rawLen, const char*& errorMsg) {
  if (!rawBuf || !rawLen || uploadSlotIndex_ >= kSlotCount) return true;
  if (uploadHeader_.chunkCount >= kMaxChunks) {
    errorMsg = "Firmware image exceeds maximum sensor OTA slot size.";
    return false;
  }
  size_t writeLen = rawLen;
  const uint8_t* writePtr = rawBuf;
  if (uploadCompressedBuf_) {
    const size_t compLen = compressChunkData(
        rawBuf, rawLen, uploadCompressedBuf_, kChunkBytes, uploadCompressor_);
    if (compLen > 0 && compLen < rawLen) {
      writeLen = compLen;
      writePtr = uploadCompressedBuf_;
    }
  }
  const uint32_t slotBase = slotBaseOffset(uploadSlotIndex_);
  const uint32_t slotCap = slotCapacityBytes(uploadSlotIndex_);
  if (uploadFlashWriteOffset_ > slotCap || writeLen > slotCap - uploadFlashWriteOffset_) {
    errorMsg = "Compressed firmware exceeds the 896 KiB per-PCB staging slot.";
    return false;
  }
  const uint32_t endOffset = uploadFlashWriteOffset_ + static_cast<uint32_t>(writeLen);
  while (uploadFlashErased_ < endOffset) {
    if (uploadFlashErased_ > slotCap || slotCap - uploadFlashErased_ < lil::ota::kSectorSize ||
        esp_partition_erase_range(partition_, slotBase + uploadFlashErased_,
                                  lil::ota::kSectorSize) != ESP_OK) {
      errorMsg = "The station could not erase OTA flash storage.";
      return false;
    }
    uploadFlashErased_ += lil::ota::kSectorSize;
  }
  if (esp_partition_write(partition_, slotBase + uploadFlashWriteOffset_,
                          writePtr, writeLen) != ESP_OK) {
    errorMsg = "The package could not be written to station storage.";
    return false;
  }
  auto& entry = uploadHeader_.chunks[uploadHeader_.chunkCount++];
  entry.flashOffset = uploadFlashWriteOffset_;
  entry.storedSize = static_cast<uint16_t>(writeLen);
  entry.rawSize = static_cast<uint16_t>(rawLen);
  uploadHeader_.compressedBytes += static_cast<uint32_t>(writeLen);
  uploadFlashWriteOffset_ = endOffset;
#ifdef ESP_PLATFORM
  delay(1);
#endif
  return true;
}

bool OtaService::prepareUploadSlot() {
  memcpy(&uploadHeader_.manifest, uploadManifestBuf_, sizeof(lil::ota::Manifest));
  if (!lil::ota::validManifest(uploadHeader_.manifest)) {
    uploadErrorDetail_ =
        "This is not a valid W-Charger sensor .ota package. Select the signed .ota file, not firmware.bin or a factory image.";
    return false;
  }
  if (!lil::ota::verifyManifest(uploadHeader_.manifest)) {
    uploadErrorDetail_ =
        "The package signature is not trusted by this station. Build and sign it with this installation's OTA key.";
    return false;
  }
  const int slot = pcbToSlot(uploadHeader_.manifest.pcb);
  if (slot < 0) {
    uploadErrorDetail_ = "Unsupported sensor PCB revision in package.";
    return false;
  }
  if (uploadSingleTarget_) {
    const Node* selected = findReportedNode(uploadTargetMac_);
    if (!selected) {
      uploadErrorDetail_ =
          "The selected sensor has not reported OTA support. Install the base firmware by USB first.";
      return false;
    }
    if (selected->identity.pcb != uploadHeader_.manifest.pcb) {
      uploadErrorDetail_ = "Board mismatch: the selected sensor is PCB V" +
                           String(selected->identity.pcb) +
                           ", but the package targets PCB V" +
                           String(uploadHeader_.manifest.pcb) + ".";
      return false;
    }
    if (selected->identity.protocol != uploadHeader_.manifest.protocol) {
      uploadErrorDetail_ =
          "Protocol mismatch: the package is incompatible with the selected sensor firmware.";
      return false;
    }
    if (selected->identity.release >= uploadHeader_.manifest.release) {
      uploadErrorDetail_ = "No update available: the sensor already runs " +
                           String(selected->identity.version) +
                           " and the package contains " +
                           String(uploadHeader_.manifest.version) +
                           ". Build a newer release before uploading it.";
      return false;
    }
  }

  uploadSlotIndex_ = static_cast<size_t>(slot);
  uploadActiveBuf_ = 0;
  uploadChunkBuf_[0] = static_cast<uint8_t*>(
      allocBuffer(kChunkBytes, uploadChunkPsram_[0], true));
  if (!uploadChunkBuf_[0]) {
    uploadErrorDetail_ = "Temporary OTA staging memory unavailable.";
    return false;
  }
#ifdef ESP_PLATFORM
  // Allocate a second 32 KiB PSRAM ping-pong buffer for dual-core pipelining.
  uploadChunkBuf_[1] = static_cast<uint8_t*>(
      heap_caps_malloc(kChunkBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  uploadChunkPsram_[1] = uploadChunkBuf_[1] != nullptr;
  if (uploadChunkBuf_[1]) (void)ensureUploadWorker();
  // Keep the 164 KiB ROM tdefl state in PSRAM so internal DRAM stays untouched.
  // Only allocate the 32 KiB compressed output buffer if the compressor succeeded.
  uploadCompressor_ = heap_caps_malloc(
      sizeof(tdefl_compressor), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uploadCompressorPsram_ = uploadCompressor_ != nullptr;
  if (uploadCompressor_) {
    uploadCompressedBuf_ = static_cast<uint8_t*>(
        allocBuffer(kChunkBytes, uploadCompressedPsram_, true));
  }
#else
  uploadCompressedBuf_ = static_cast<uint8_t*>(
      allocBuffer(kChunkBytes, uploadCompressedPsram_, true));
#endif
  // Only invalidate THIS PCB's slot now that the signature & target passed.
  // The other PCB revision's staged package stays untouched on flash!
  std::unique_ptr<Slot> previousSlot(new (std::nothrow) Slot(slots_[uploadSlotIndex_]));
  if (!previousSlot) {
    freeUploadBuffers();
    uploadErrorDetail_ = "Temporary OTA staging memory unavailable.";
    return false;
  }
  slots_[uploadSlotIndex_] = Slot{};
  if (!saveState()) {
    slots_[uploadSlotIndex_] = *previousSlot;
    freeUploadBuffers();
    uploadErrorDetail_ = "Cannot persist update state.";
    return false;
  }
  // Wait for any in-flight Core 1 prefetch before erasing flash sectors.
  resetTransferState(uploadSlotIndex_, true);
  if (esp_partition_erase_range(partition_, slotBaseOffset(uploadSlotIndex_),
                                lil::ota::kSectorSize) != ESP_OK) {
    freeUploadBuffers();
    uploadErrorDetail_ = "The station could not prepare OTA flash storage.";
    return false;
  }
  uploadFlashErased_ = lil::ota::kSectorSize;
  uploadFlashWriteOffset_ = lil::ota::kSectorSize;
  uploadHeader_.magic = kSlotHeaderMagic;
  uploadHeader_.format = kSlotFormatChunked;
  uploadHeader_.chunkSize = kChunkBytes;
  uploadHeader_.chunkCount = 0;
  uploadHeader_.flags = 0;
  uploadHeader_.compressedBytes = 0;
  uploadManifestParsed_ = true;
  return true;
}

bool OtaService::upload(const uint8_t* bytes, size_t size) {
  Lock lock(mutex_);
  if (!lock.held) return false;
  if (!uploading_.load(std::memory_order_acquire) || uploadFailed_ || (!bytes && size)) {
    uploadFailed_ = true;
    return false;
  }
  if (!size) return true;

  size_t pos = 0;
  if (!uploadManifestParsed_) {
    const size_t need = sizeof(uploadManifestBuf_) - uploadManifestBytes_;
    const size_t take = std::min(need, size);
    memcpy(uploadManifestBuf_ + uploadManifestBytes_, bytes, take);
    uploadManifestBytes_ += take;
    pos += take;
    if (uploadManifestBytes_ < sizeof(uploadManifestBuf_)) return true;
    if (!prepareUploadSlot()) {
      uploadFailed_ = true;
      return false;
    }
  }

  const uint32_t expectedSize = uploadHeader_.manifest.imageSize;
  const size_t remaining = size - pos;
  if (uploadImageBytesReceived_ > expectedSize ||
      remaining > expectedSize - uploadImageBytesReceived_) {
#ifdef ESP_PLATFORM
    (void)waitForUploadWorker();
#endif
    uploadErrorDetail_ =
        "The firmware package is incomplete or contains unexpected trailing data.";
    uploadFailed_ = true;
    return false;
  }

  while (pos < size) {
    const size_t space = kChunkBytes - uploadChunkUsed_;
    const size_t take = std::min(space, size - pos);
    memcpy(uploadChunkBuf_[uploadActiveBuf_] + uploadChunkUsed_, bytes + pos, take);
    uploadChunkUsed_ += take;
    uploadImageBytesReceived_ += static_cast<uint32_t>(take);
    pos += take;
    if (uploadChunkUsed_ == kChunkBytes) {
#ifdef ESP_PLATFORM
      if (uploadChunkBuf_[1] && uploadWorkerTask_) {
        if (!waitForUploadWorker()) {
          uploadFailed_ = true;
          return false;
        }
        uploadWorkerBufIdx_ = uploadActiveBuf_;
        uploadWorkerBytes_ = uploadChunkUsed_;
        uploadWorkerError_ = nullptr;
        uploadWorkerInFlight_ = true;
        uploadActiveBuf_ ^= 1U;
        uploadChunkUsed_ = 0;
        xSemaphoreGive(uploadWorkSem_);
        continue;
      }
#endif
      const char* err = nullptr;
      const bool ok = flushUploadChunk(uploadChunkBuf_[uploadActiveBuf_], uploadChunkUsed_, err);
      uploadChunkUsed_ = 0;
      if (!ok) {
        if (err) uploadErrorDetail_ = err;
        uploadFailed_ = true;
        return false;
      }
    }
  }
  return true;
}

bool OtaService::verifyStagedSlot(size_t slotIndex, const SlotHeader& header) {
  if (!partition_ || !validSlotHeader(header, slotIndex)) return false;
  bool rawPsram = false, compPsram = false, decPsram = false;
  uint8_t* rawBuf = static_cast<uint8_t*>(allocBuffer(kChunkBytes, rawPsram, true));
  uint8_t* compBuf = static_cast<uint8_t*>(allocBuffer(kChunkBytes, compPsram, true));
  void* decState = nullptr;
#ifdef ESP_PLATFORM
  decState = allocBuffer(sizeof(tinfl_decompressor), decPsram, true);
#endif
  struct Cleanup {
    uint8_t* r; bool rp;
    uint8_t* c; bool cp;
    void* d; bool dp;
    ~Cleanup() {
      freeBuffer(r, rp);
      freeBuffer(c, cp);
      freeBuffer(d, dp);
    }
  } cleanup{rawBuf, rawPsram, compBuf, compPsram, decState, decPsram};

  if (!rawBuf || !compBuf) return false;
#ifdef ESP_PLATFORM
  if (!decState) return false;
#endif

  mbedtls_sha256_context hash;
  mbedtls_sha256_init(&hash);
  bool ok = mbedtls_sha256_starts(&hash, 0) == 0;
  const uint32_t slotBase = slotBaseOffset(slotIndex);
  uint32_t sinceYield = 0;

  for (uint32_t i = 0; ok && i < header.chunkCount; ++i) {
    const auto& c = header.chunks[i];
    if (c.storedSize == c.rawSize) {
      ok = esp_partition_read(partition_, slotBase + c.flashOffset, rawBuf, c.rawSize) == ESP_OK;
    } else {
      ok = esp_partition_read(partition_, slotBase + c.flashOffset, compBuf, c.storedSize) == ESP_OK &&
           decompressChunkData(compBuf, c.storedSize, rawBuf, c.rawSize, decState);
    }
    if (ok) {
      ok = mbedtls_sha256_update(&hash, rawBuf, c.rawSize) == 0;
    }
    sinceYield += c.rawSize;
    if (sinceYield >= 65536U) {
      sinceYield = 0;
#ifdef ESP_PLATFORM
      delay(1);
#endif
    }
  }
  uint8_t digest[32];
  ok = ok && mbedtls_sha256_finish(&hash, digest) == 0 &&
       memcmp(digest, header.manifest.sha256, 32) == 0;
  mbedtls_sha256_free(&hash);
  return ok;
}

bool OtaService::finishUpload(String& error) {
  Lock lock(mutex_);
  if (!lock.held) {
    error = "OTA service unavailable.";
    return false;
  }
  if (!uploading_.load(std::memory_order_acquire)) {
    error = "No firmware upload is active.";
    return false;
  }
  struct ClearUpload {
    OtaService& self;
    ~ClearUpload() {
#ifdef ESP_PLATFORM
      (void)self.waitForUploadWorker();
#endif
      self.freeUploadBuffers();
      self.uploading_.store(false, std::memory_order_release);
    }
  } clearUpload{*this};

#ifdef ESP_PLATFORM
  if (!waitForUploadWorker()) {
    uploadFailed_ = true;
  }
#endif
  if (uploadFailed_) {
    error = uploadErrorDetail_.length() ? uploadErrorDetail_
                                        : String("The package could not be written to station storage.");
    return false;
  }
  if (!uploadManifestParsed_) {
    error = "The selected file is incomplete and contains no OTA manifest.";
    return false;
  }
  if (uploadImageBytesReceived_ != uploadHeader_.manifest.imageSize) {
    error = "The firmware package is incomplete or contains unexpected trailing data.";
    return false;
  }
  if (uploadChunkUsed_ > 0) {
    const char* err = nullptr;
    const bool flushed = flushUploadChunk(uploadChunkBuf_[uploadActiveBuf_], uploadChunkUsed_, err);
    uploadChunkUsed_ = 0;
    if (!flushed) {
      if (err) uploadErrorDetail_ = err;
      error = uploadErrorDetail_.length() ? uploadErrorDetail_
                                          : String("The package could not be written to station storage.");
      return false;
    }
  }
  // Free the compressor state before flash readback verification.
  freeUploadBuffers();

  uploadHeader_.headerCrc = lil::protocol::crc32(
      reinterpret_cast<const uint8_t*>(&uploadHeader_), offsetof(SlotHeader, headerCrc));
  if (!lil::ota::verifyManifest(uploadHeader_.manifest)) {
    error = "The package signature is not trusted by this station. Build and sign it with this installation's OTA key.";
    return false;
  }
  if (!verifyStagedSlot(uploadSlotIndex_, uploadHeader_)) {
    error = "The uploaded firmware data does not match the signed SHA-256 digest. Upload the package again.";
    return false;
  }

  // Atomic flash commit: write the verified SlotHeader to Sector 0.
  if (esp_partition_write(partition_, slotBaseOffset(uploadSlotIndex_),
                          &uploadHeader_, sizeof(uploadHeader_)) != ESP_OK) {
    error = "The station could not finalize the firmware staging slot.";
    return false;
  }

  std::unique_ptr<NodeProgress[]> prevProgress(new (std::nothrow) NodeProgress[19]);
  if (!prevProgress) {
    (void)esp_partition_erase_range(partition_, slotBaseOffset(uploadSlotIndex_),
                                    lil::ota::kSectorSize);
    error = "Temporary OTA staging memory unavailable.";
    return false;
  }
  for (size_t i = 0; i < 19; ++i) prevProgress[i] = progress_[i];

  auto& slot = slots_[uploadSlotIndex_];
  slot.hasPackage = true;
  slot.header = uploadHeader_;
  slot.control.active = true;
  slot.control.singleTarget = uploadSingleTarget_;
  slot.control.release = uploadHeader_.manifest.release;
  memcpy(slot.control.targetMac, uploadTargetMac_, 6);
  slotGeneration_[uploadSlotIndex_].fetch_add(1U, std::memory_order_acq_rel);

  // Reset per-node progress for nodes targeted by this newly staged package.
  for (size_t i = 0; i < 19; ++i) {
    if (!nodes_[i].identity.release) continue;
    if (pcbToSlot(nodes_[i].identity.pcb) != static_cast<int>(uploadSlotIndex_)) continue;
    if (uploadSingleTarget_ && memcmp(nodes_[i].mac, uploadTargetMac_, 6) != 0) continue;
    auto& p = progress_[i];
    p.activeNonce = 0;
    p.hasActiveNonce = false;
    p.lastRequestMs = 0;
    if (nodes_[i].identity.release < slot.header.manifest.release) {
      p.targetRelease = slot.header.manifest.release;
      p.state = lil::ota::State::Waiting;
      p.failure = lil::ota::Failure::None;
      p.confirmed = 0;
      p.failedRelease = 0;
    }
  }

  if (!saveState()) {
    slot = Slot{};
    slotGeneration_[uploadSlotIndex_].fetch_add(1U, std::memory_order_acq_rel);
    for (size_t i = 0; i < 19; ++i) progress_[i] = prevProgress[i];
    (void)esp_partition_erase_range(partition_, slotBaseOffset(uploadSlotIndex_),
                                    lil::ota::kSectorSize);
    error = "Cannot persist update job";
    return false;
  }
  return true;
}

void OtaService::abortUpload() {
  Lock lock(mutex_);
  if (!lock.held) return;
#ifdef ESP_PLATFORM
  (void)waitForUploadWorker();
#endif
  freeUploadBuffers();
  uploadFailed_ = true;
  uploadManifestBytes_ = 0;
  uploadManifestParsed_ = false;
  uploading_.store(false, std::memory_order_release);
}

bool OtaService::cancel(uint8_t pcbFilter) {
  Lock lock(mutex_);
  if (!lock.held || uploading_.load(std::memory_order_acquire)) return false;
  if (pcbFilter != 0 && pcbFilter != 3 && pcbFilter != 4) return false;

  struct CancelBackup {
    SlotControl controls[kSlotCount];
    NodeProgress progress[19];
  };
  std::unique_ptr<CancelBackup> backup(new (std::nothrow) CancelBackup);
  if (!backup) return false;

  bool anyChanged = false;
  for (size_t s = 0; s < kSlotCount; ++s) backup->controls[s] = slots_[s].control;
  for (size_t i = 0; i < 19; ++i) backup->progress[i] = progress_[i];

  for (size_t s = 0; s < kSlotCount; ++s) {
    if (pcbFilter != 0 && pcbToSlot(pcbFilter) != static_cast<int>(s)) continue;
    if (!slots_[s].hasPackage || !slots_[s].control.active) continue;
    slots_[s].control.active = false;
    anyChanged = true;
    const uint32_t rel = slots_[s].header.manifest.release;
    for (size_t i = 0; i < 19; ++i) {
      if (!nodes_[i].identity.release) continue;
      if (pcbToSlot(nodes_[i].identity.pcb) != static_cast<int>(s)) continue;
      if (slots_[s].control.singleTarget &&
          memcmp(nodes_[i].mac, slots_[s].control.targetMac, 6) != 0) {
        continue;
      }
      if (nodes_[i].identity.release < rel && !stateTerminal(progress_[i].state)) {
        progress_[i].targetRelease = rel;
        progress_[i].state = lil::ota::State::Cancelled;
      }
      progress_[i].hasActiveNonce = false;
      progress_[i].activeNonce = 0;
    }
  }
  if (!anyChanged) return false;
  if (!saveState()) {
    for (size_t s = 0; s < kSlotCount; ++s) slots_[s].control = backup->controls[s];
    for (size_t i = 0; i < 19; ++i) progress_[i] = backup->progress[i];
    return false;
  }
  if (pcbFilter == 0) {
    for (size_t s = 0; s < kSlotCount; ++s) {
      slotGeneration_[s].fetch_add(1U, std::memory_order_acq_rel);
    }
    clearReadCache(false);
  } else {
    const size_t s = static_cast<size_t>(pcbToSlot(pcbFilter));
    slotGeneration_[s].fetch_add(1U, std::memory_order_acq_rel);
    if (cachedSlot_ == s) clearReadCache(false);
  }
  return true;
}

bool OtaService::retryNode(const uint8_t mac[6]) {
  Lock lock(mutex_);
  if (!lock.held || uploading_.load(std::memory_order_acquire) || !mac) return false;
  const int idx = findReportedNodeIndex(mac);
  if (idx < 0) return false;
  const int slotIdx = pcbToSlot(nodes_[idx].identity.pcb);
  if (slotIdx < 0 || !slots_[slotIdx].hasPackage) return false;
  const uint32_t rel = slots_[slotIdx].header.manifest.release;
  if (nodes_[idx].identity.release >= rel) return false;
  if (slots_[slotIdx].control.singleTarget &&
      memcmp(slots_[slotIdx].control.targetMac, mac, 6) != 0) {
    return false;
  }
  const NodeProgress previous = progress_[idx];
  const SlotControl prevCtrl = slots_[slotIdx].control;
  slots_[slotIdx].control.active = true;
  progress_[idx].targetRelease = rel;
  progress_[idx].failedRelease = 0;
  progress_[idx].state = lil::ota::State::Waiting;
  progress_[idx].failure = lil::ota::Failure::None;
  progress_[idx].confirmed = 0;
  progress_[idx].hasActiveNonce = false;
  if (!saveState()) {
    progress_[idx] = previous;
    slots_[slotIdx].control = prevCtrl;
    return false;
  }
  return true;
}

bool OtaService::forget(const uint8_t* mac) {
  Lock lock(mutex_);
  if (!lock.held || uploading_.load(std::memory_order_acquire)) return false;
  // Keep the ~3 KiB rollback snapshot off the 8 KiB HTTP/loopTask stack.
  struct ForgetBackup {
    Slot slots[kSlotCount];
    Node nodes[19];
    NodeProgress progress[19];
  };
  std::unique_ptr<ForgetBackup> backup(new (std::nothrow) ForgetBackup);
  if (!backup) return false;
  for (size_t s = 0; s < kSlotCount; ++s) backup->slots[s] = slots_[s];
  for (size_t i = 0; i < 19; ++i) {
    backup->nodes[i] = nodes_[i];
    backup->progress[i] = progress_[i];
  }

  if (!mac) {
    for (size_t s = 0; s < kSlotCount; ++s) {
      slots_[s] = Slot{};
    }
    for (size_t i = 0; i < 19; ++i) {
      nodes_[i] = Node{};
      progress_[i] = NodeProgress{};
    }
  } else {
    for (size_t s = 0; s < kSlotCount; ++s) {
      if (slots_[s].hasPackage && slots_[s].control.singleTarget &&
          memcmp(slots_[s].control.targetMac, mac, 6) == 0) {
        slots_[s].control.active = false;
      }
    }
    for (size_t i = 0; i < 19; ++i) {
      if (!memcmp(nodes_[i].mac, mac, 6)) {
        nodes_[i] = Node{};
        progress_[i] = NodeProgress{};
      }
    }
  }
  const bool savedState = saveState();
  const bool savedNodes =
      savedState && preferences_.putBytes("nodes", nodes_, sizeof(nodes_)) == sizeof(nodes_);
  if (!savedNodes) {
    for (size_t s = 0; s < kSlotCount; ++s) slots_[s] = backup->slots[s];
    for (size_t i = 0; i < 19; ++i) {
      nodes_[i] = backup->nodes[i];
      progress_[i] = backup->progress[i];
    }
    if (savedState) (void)saveState();
    return false;
  }
  if (!mac) {
    for (size_t s = 0; s < kSlotCount; ++s) {
      slotGeneration_[s].fetch_add(1U, std::memory_order_acq_rel);
    }
    // Wait for any active Core 1 prefetch before erasing flash headers.
    clearReadCache(true);
    for (size_t s = 0; s < kSlotCount; ++s) {
      if (partition_ && slotCapacityBytes(s) >= lil::ota::kSectorSize) {
        (void)esp_partition_erase_range(partition_, slotBaseOffset(s), lil::ota::kSectorSize);
      }
    }
  }
  return true;
}

#ifdef ESP_PLATFORM
void OtaService::prefetchTaskEntry(void* context) {
  static_cast<OtaService*>(context)->prefetchTaskLoop();
}

void OtaService::scheduleChunkPrefetch(size_t slotIndex, uint32_t nextChunkIndex) {
  if (!prefetchMutex_ || slotIndex >= kSlotCount || !slots_[slotIndex].hasPackage ||
      nextChunkIndex >= slots_[slotIndex].header.chunkCount) {
    return;
  }
  if (!prefetchTask_) {
    if (xTaskCreatePinnedToCore(prefetchTaskEntry, "ota-prefetch", 6144, this, 3,
                                &prefetchTask_, 1) != pdPASS) {
      prefetchTask_ = nullptr;
      return;
    }
  }
  prefetchReqSlot_ = slotIndex;
  prefetchReqChunk_ = nextChunkIndex;
  xTaskNotifyGive(prefetchTask_);
}

void OtaService::prefetchTaskLoop() {
  for (;;) {
    const uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10000));
    if (notified == 0) {
      if (xSemaphoreTake(prefetchMutex_, pdMS_TO_TICKS(50)) == pdTRUE) {
        freeBuffer(prefetchBuf_, prefetchBufPsram_);
        prefetchBuf_ = nullptr;
        prefetchBufPsram_ = false;
        freeBuffer(prefetchCompBuf_, prefetchCompPsram_);
        prefetchCompBuf_ = nullptr;
        prefetchCompPsram_ = false;
        freeBuffer(prefetchDecomp_, prefetchDecompPsram_);
        prefetchDecomp_ = nullptr;
        prefetchDecompPsram_ = false;
        prefetchSlot_ = kSlotCount;
        prefetchChunkIndex_ = UINT32_MAX;
        prefetchGeneration_ = 0;
        prefetchRawSize_ = 0;
        xSemaphoreGive(prefetchMutex_);
      }
      continue;
    }

    size_t reqSlot = kSlotCount;
    uint32_t reqChunk = UINT32_MAX;
    ChunkEntry chunk{};
    uint32_t flashAddr = 0;
    uint32_t reqGen = 0;
    {
      Lock lock(mutex_, pdMS_TO_TICKS(50));
      if (!lock.held || uploading_.load(std::memory_order_acquire)) continue;
      reqSlot = prefetchReqSlot_;
      reqChunk = prefetchReqChunk_;
      if (reqSlot >= kSlotCount || !slots_[reqSlot].hasPackage || !partition_) continue;
      const auto& header = slots_[reqSlot].header;
      if (reqChunk >= header.chunkCount) continue;
      if (cachedSlot_ == reqSlot && cachedChunkIndex_ == reqChunk) continue;
      chunk = header.chunks[reqChunk];
      flashAddr = slotBaseOffset(reqSlot) + chunk.flashOffset;
      reqGen = slotGeneration_[reqSlot].load(std::memory_order_acquire);
    }

    // Never acquire mutex_ while holding prefetchMutex_; atomic slotGeneration_
    // and uploading_ validate currency lock-free without ABBA inversion.
    if (xSemaphoreTake(prefetchMutex_, pdMS_TO_TICKS(50)) != pdTRUE) continue;
    if (uploading_.load(std::memory_order_acquire) ||
        slotGeneration_[reqSlot].load(std::memory_order_acquire) != reqGen) {
      prefetchSlot_ = kSlotCount;
      prefetchChunkIndex_ = UINT32_MAX;
      prefetchGeneration_ = 0;
      prefetchRawSize_ = 0;
      xSemaphoreGive(prefetchMutex_);
      continue;
    }
    if (prefetchSlot_ == reqSlot && prefetchChunkIndex_ == reqChunk &&
        prefetchGeneration_ == reqGen && prefetchBuf_) {
      xSemaphoreGive(prefetchMutex_);
      continue;
    }
    if (!prefetchBuf_) {
      prefetchBuf_ = static_cast<uint8_t*>(
          heap_caps_malloc(kChunkBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
      prefetchBufPsram_ = prefetchBuf_ != nullptr;
    }
    bool ok = prefetchBuf_ != nullptr;
    if (ok) {
      if (chunk.storedSize == chunk.rawSize) {
        ok = esp_partition_read(partition_, flashAddr, prefetchBuf_, chunk.rawSize) == ESP_OK;
      } else {
        if (!prefetchCompBuf_) {
          prefetchCompBuf_ = static_cast<uint8_t*>(
              heap_caps_malloc(kChunkBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
          prefetchCompPsram_ = prefetchCompBuf_ != nullptr;
        }
        if (!prefetchDecomp_) {
          prefetchDecomp_ = heap_caps_malloc(
              sizeof(tinfl_decompressor), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
          prefetchDecompPsram_ = prefetchDecomp_ != nullptr;
        }
        ok = prefetchCompBuf_ && prefetchDecomp_ &&
             esp_partition_read(partition_, flashAddr, prefetchCompBuf_, chunk.storedSize) == ESP_OK &&
             decompressChunkData(prefetchCompBuf_, chunk.storedSize, prefetchBuf_,
                                 chunk.rawSize, prefetchDecomp_);
      }
    }
    if (ok && !uploading_.load(std::memory_order_acquire) &&
        slotGeneration_[reqSlot].load(std::memory_order_acquire) == reqGen) {
      prefetchSlot_ = reqSlot;
      prefetchChunkIndex_ = reqChunk;
      prefetchGeneration_ = reqGen;
      prefetchRawSize_ = chunk.rawSize;
    } else {
      prefetchSlot_ = kSlotCount;
      prefetchChunkIndex_ = UINT32_MAX;
      prefetchGeneration_ = 0;
      prefetchRawSize_ = 0;
    }
    xSemaphoreGive(prefetchMutex_);
  }
}
#endif

bool OtaService::loadChunkToCache(size_t slotIndex, uint32_t chunkIndex) {
  if (cachedSlot_ == slotIndex && cachedChunkIndex_ == chunkIndex && readCache_) {
    return true;
  }
  if (!partition_ || slotIndex >= kSlotCount || !slots_[slotIndex].hasPackage) return false;
  const auto& header = slots_[slotIndex].header;
  if (chunkIndex >= header.chunkCount) return false;

#ifdef ESP_PLATFORM
  const uint32_t gen = slotGeneration_[slotIndex].load(std::memory_order_acquire);
  if (prefetchMutex_ && xSemaphoreTake(prefetchMutex_, 0) == pdTRUE) {
    if (prefetchSlot_ == slotIndex && prefetchChunkIndex_ == chunkIndex &&
        prefetchGeneration_ == gen && prefetchBuf_) {
      std::swap(readCache_, prefetchBuf_);
      std::swap(readCachePsram_, prefetchBufPsram_);
      cachedSlot_ = slotIndex;
      cachedChunkIndex_ = chunkIndex;
      cachedChunkRawSize_ = prefetchRawSize_;
      prefetchSlot_ = kSlotCount;
      prefetchChunkIndex_ = UINT32_MAX;
      prefetchGeneration_ = 0;
      prefetchRawSize_ = 0;
      xSemaphoreGive(prefetchMutex_);
      scheduleChunkPrefetch(slotIndex, chunkIndex + 1U);
      return true;
    }
    xSemaphoreGive(prefetchMutex_);
  }
#endif

  if (!readCache_) {
    readCache_ = static_cast<uint8_t*>(allocBuffer(kChunkBytes, readCachePsram_, true));
    if (!readCache_) return false;
  }
  const auto& chunk = header.chunks[chunkIndex];
  const uint32_t flashAddr = slotBaseOffset(slotIndex) + chunk.flashOffset;
  if (chunk.storedSize == chunk.rawSize) {
    if (esp_partition_read(partition_, flashAddr, readCache_, chunk.rawSize) != ESP_OK) {
      cachedSlot_ = kSlotCount;
      cachedChunkIndex_ = UINT32_MAX;
      return false;
    }
  } else {
    if (!compressedReadBuf_) {
      compressedReadBuf_ = static_cast<uint8_t*>(
          allocBuffer(kChunkBytes, compressedReadPsram_, true));
      if (!compressedReadBuf_) return false;
    }
#ifdef ESP_PLATFORM
    if (!decompressor_) {
      decompressor_ = allocBuffer(sizeof(tinfl_decompressor), decompressorPsram_, true);
      if (!decompressor_) return false;
    }
#endif
    if (esp_partition_read(partition_, flashAddr, compressedReadBuf_, chunk.storedSize) != ESP_OK ||
        !decompressChunkData(compressedReadBuf_, chunk.storedSize, readCache_,
                             chunk.rawSize, decompressor_)) {
      cachedSlot_ = kSlotCount;
      cachedChunkIndex_ = UINT32_MAX;
      return false;
    }
  }
  cachedSlot_ = slotIndex;
  cachedChunkIndex_ = chunkIndex;
  cachedChunkRawSize_ = chunk.rawSize;
#ifdef ESP_PLATFORM
  scheduleChunkPrefetch(slotIndex, chunkIndex + 1U);
#endif
  return true;
}

bool OtaService::readImage(size_t slotIndex, uint32_t offset, uint8_t* output, size_t size) {
  if (slotIndex >= kSlotCount || !slots_[slotIndex].hasPackage || !output) return false;
  const auto& header = slots_[slotIndex].header;
  const uint32_t imageSize = header.manifest.imageSize;
  if (offset > imageSize || size > imageSize - offset) return false;
  uint32_t cursor = offset;
  size_t remaining = size;
  uint8_t* dst = output;
  while (remaining > 0) {
    const uint32_t chunkIdx = cursor >> 15;
    const uint32_t inChunk = cursor & (kChunkBytes - 1U);
    if (chunkIdx >= header.chunkCount) return false;
    if (loadChunkToCache(slotIndex, chunkIdx)) {
      if (inChunk >= cachedChunkRawSize_) return false;
      const size_t take = std::min<size_t>(remaining, cachedChunkRawSize_ - inChunk);
      memcpy(dst, readCache_ + inChunk, take);
      dst += take;
      cursor += static_cast<uint32_t>(take);
      remaining -= take;
    } else {
      // Uncompressed fallback if RAM cache allocation fails under memory pressure.
      const auto& chunk = header.chunks[chunkIdx];
      if (chunk.storedSize != chunk.rawSize || inChunk >= chunk.rawSize) return false;
      const size_t take = std::min<size_t>(remaining, chunk.rawSize - inChunk);
      if (esp_partition_read(partition_,
                             slotBaseOffset(slotIndex) + chunk.flashOffset + inChunk,
                             dst, take) != ESP_OK) {
        return false;
      }
      dst += take;
      cursor += static_cast<uint32_t>(take);
      remaining -= take;
    }
  }
  return true;
}

bool OtaService::needsHello(const uint8_t mac[6]) const {
  if (!mac || uploading_.load(std::memory_order_acquire)) return false;
  Lock lock(mutex_, 0);
  if (!lock.held) return true;
  const int idx = findReportedNodeIndex(mac);
  if (idx < 0) return true;
  const int slotIdx = pcbToSlot(nodes_[idx].identity.pcb);
  if (slotIdx < 0 || !nodeEligibleForSlot(static_cast<size_t>(idx), static_cast<size_t>(slotIdx))) {
    return false;
  }
  return !anotherNodeTransferring(static_cast<size_t>(idx), monotonicNowMs());
}

bool OtaService::respond(const uint8_t mac[6], const lil::ota::Packet& request,
                         lil::ota::Packet& response) {
  using namespace lil::ota;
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
  const uint64_t nowMs = monotonicNowMs();

  if (q.op == Op::Hello && q.size == sizeof(Identity)) {
    Identity identity;
    memcpy(&identity, q.data, sizeof(identity));
    if (!validIdentity(identity) || !identity.release) return false;

    int nodeIdx = -1;
    for (size_t i = 0; i < 19; ++i) {
      if (nodes_[i].identity.release && !memcmp(nodes_[i].mac, mac, 6)) {
        nodeIdx = static_cast<int>(i);
        break;
      }
      if (nodeIdx < 0 && !nodes_[i].identity.release) {
        nodeIdx = static_cast<int>(i);
      }
    }
    if (nodeIdx >= 0) {
      auto& slot = nodes_[nodeIdx];
      const bool changed = slot.identity.release != identity.release ||
                           slot.identity.pcb != identity.pcb ||
                           strncmp(slot.identity.version, identity.version,
                                   sizeof(identity.version)) != 0 ||
                           memcmp(slot.identity.build, identity.build, 32) != 0;
      if (changed) {
        const Node previous = slot;
        memcpy(slot.mac, mac, 6);
        slot.identity = identity;
        if (preferences_.putBytes("nodes", nodes_, sizeof(nodes_)) != sizeof(nodes_)) {
          slot = previous;
          return false;
        }
      } else {
        slot.identity.batteryMv = identity.batteryMv;
      }

      const size_t nIdx = static_cast<size_t>(nodeIdx);
      progress_[nIdx].hasActiveNonce = false;
      progress_[nIdx].lastRequestMs = nowMs;

      // Handle explicit single-target mismatch if a slot targeted this MAC with another PCB.
      for (size_t s = 0; s < kSlotCount; ++s) {
        if (slots_[s].hasPackage && slots_[s].control.active &&
            slots_[s].control.singleTarget &&
            memcmp(slots_[s].control.targetMac, mac, 6) == 0 &&
            slots_[s].header.manifest.pcb != identity.pcb) {
          if (!saveNodeProgress(nIdx, slots_[s].header.manifest.release,
                                State::Rejected, Failure::HardwareMismatch,
                                progress_[nIdx].confirmed, true)) {
            return false;
          }
        }
      }

      const int sIdx = pcbToSlot(identity.pcb);
      if (sIdx >= 0 && slots_[sIdx].hasPackage && slots_[sIdx].control.active) {
        const auto& pkgSlot = slots_[sIdx];
        const uint32_t pkgRel = pkgSlot.header.manifest.release;
        const bool targeted = !pkgSlot.control.singleTarget ||
                              memcmp(pkgSlot.control.targetMac, mac, 6) == 0;
        if (targeted) {
          if (q.state == State::RolledBack &&
              progress_[nIdx].targetRelease == pkgRel &&
              progress_[nIdx].state != State::Waiting) {
            if (!saveNodeProgress(nIdx, pkgRel, State::RolledBack,
                                  Failure::TrialBootFailed, progress_[nIdx].confirmed,
                                  true)) {
              return false;
            }
          } else if (identity.release >= pkgRel && q.state == State::Success) {
            if (!saveNodeProgress(nIdx, pkgRel, State::Success, Failure::None,
                                  pkgSlot.header.manifest.imageSize, false)) {
              return false;
            }
          } else if (nodeEligibleForSlot(nIdx, static_cast<size_t>(sIdx)) &&
                     !anotherNodeTransferring(nIdx, nowMs)) {
            progress_[nIdx].targetRelease = pkgRel;
            progress_[nIdx].activeNonce = nonce;
            progress_[nIdx].hasActiveNonce = true;
            progress_[nIdx].lastRequestMs = nowMs;
            r.op = Op::Offer;
            r.size = sizeof(Manifest);
#ifdef ESP_PLATFORM
            r.offset = kOfferCompactRead | kOfferLargeBlock;
#else
            r.offset = kOfferCompactRead;
#endif
            memcpy(r.data, &pkgSlot.header.manifest, sizeof(Manifest));
          }
        }
      }
    }
  } else {
    const int nodeIdx = findReportedNodeIndex(mac);
    if (nodeIdx >= 0 && partition_) {
      const size_t nIdx = static_cast<size_t>(nodeIdx);
      const int sIdx = pcbToSlot(nodes_[nIdx].identity.pcb);
      if (sIdx >= 0 && nodeEligibleForSlot(nIdx, static_cast<size_t>(sIdx)) &&
          progress_[nIdx].hasActiveNonce && progress_[nIdx].activeNonce == nonce) {
        const auto& pkgSlot = slots_[sIdx];
        const uint32_t imageSize = pkgSlot.header.manifest.imageSize;
        if (q.op == Op::Read && offset < imageSize) {
          r.size = std::min<uint32_t>(static_cast<uint32_t>(kBlockSize), imageSize - offset);
          if (!readImage(static_cast<size_t>(sIdx), offset, r.data, r.size)) return false;
          r.op = Op::Data;
          progress_[nIdx].confirmed = offset;
          progress_[nIdx].state = State::Transferring;
          progress_[nIdx].failure = Failure::None;
          progress_[nIdx].targetRelease = pkgSlot.header.manifest.release;
          progress_[nIdx].lastRequestMs = nowMs;
        } else if (q.op == Op::Status &&
                   (q.state == State::Verifying || q.state == State::Rebooting ||
                    q.state == State::Paused || q.state == State::LowBattery ||
                    q.state == State::Rejected)) {
          const Failure failure =
              (q.size == 1 && validPersistedFailureEnum(q.data[0]))
                  ? static_cast<Failure>(q.data[0])
                  : Failure::None;
          const uint32_t confirmed = std::min(offset, imageSize);
          const bool failedRel = q.state == State::Rejected;
          if (!saveNodeProgress(nIdx, pkgSlot.header.manifest.release,
                                q.state, failure, confirmed, failedRel)) {
            return false;
          }
          // Keep activeNonce during Verifying so the subsequent Rebooting status
          // report correlates cleanly; state != Transferring already releases
          // the radio lease for other waiting nodes.
          if (q.state != State::Verifying) {
            progress_[nIdx].hasActiveNonce = false;
          }
          progress_[nIdx].lastRequestMs = nowMs;
          if (!anotherNodeTransferring(nIdx, nowMs)) clearReadCache();
        }
      }
    }
  }

  if (r.size < sizeof(r.data)) memset(r.data + r.size, 0, sizeof(r.data) - r.size);
  lil::protocol::finalize(response, kMessageType, request.header.sequence);
  return true;
}

size_t OtaService::respondWire(const uint8_t mac[6], const lil::ota::Packet& request,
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
    const int nodeIdx = findReportedNodeIndex(mac);
    if (nodeIdx >= 0 && partition_) {
      const size_t nIdx = static_cast<size_t>(nodeIdx);
      const int sIdx = pcbToSlot(nodes_[nIdx].identity.pcb);
      if (sIdx >= 0 && nodeEligibleForSlot(nIdx, static_cast<size_t>(sIdx)) &&
          progress_[nIdx].hasActiveNonce && progress_[nIdx].activeNonce == q.nonce) {
        const auto& pkgSlot = slots_[sIdx];
        const uint32_t imageSize = pkgSlot.header.manifest.imageSize;
        const uint32_t offset = q.offset;
        if (offset < imageSize) {
          auto* large = new (wireOut) LargePacket;
          const uint16_t size = static_cast<uint16_t>(
              std::min<uint32_t>(static_cast<uint32_t>(kLargeBlockSize), imageSize - offset));
          large->payload.nonce = q.nonce;
          large->payload.offset = offset;
          large->payload.op = Op::Data;
          large->payload.state = State::Waiting;
          large->payload.size = size;
          if (!readImage(static_cast<size_t>(sIdx), offset, large->payload.data, size)) {
            return 0;
          }
          progress_[nIdx].confirmed = offset;
          progress_[nIdx].state = State::Transferring;
          progress_[nIdx].failure = Failure::None;
          progress_[nIdx].targetRelease = pkgSlot.header.manifest.release;
          progress_[nIdx].lastRequestMs = monotonicNowMs();
          const size_t payloadLen = offsetof(LargePayload, data) + size;
          const size_t wireLen = sizeof(lil::protocol::PacketHeader) + payloadLen;
          lil::protocol::finalizePacket(large, wireLen, kMessageType,
                                        request.header.sequence, payloadLen);
          return wireLen;
        }
      }
    }
  }
  auto* response = new (wireOut) Packet;
  return respond(mac, request, *response) ? sizeof(Packet) : 0;
}

OtaService::NodeEffectiveStatus OtaService::computeNodeStatus(
    size_t i, int sIdx, uint64_t nowMs) const {
  NodeEffectiveStatus out{};
  if (sIdx < 0 || !slots_[sIdx].hasPackage) return out;
  const auto& slot = slots_[sIdx];
  const auto& node = nodes_[i];
  const auto& prog = progress_[i];
  const uint32_t rel = slot.header.manifest.release;
  if (slot.control.singleTarget && memcmp(slot.control.targetMac, node.mac, 6) != 0) {
    return out;
  }
  out.hasStatus = true;
  out.targetVersion = static_cast<const char*>(slot.header.manifest.version);
  out.targetRelease = rel;
  out.total = slot.header.manifest.imageSize;
  if (node.identity.release >= rel) {
    out.state = lil::ota::State::Success;
    out.bytes = out.total;
    return out;
  }
  if (prog.targetRelease == rel) {
    out.state = prog.state;
    out.failure = prog.failure;
    out.bytes = prog.confirmed;
    if (out.state == lil::ota::State::Transferring &&
        nowMs >= prog.lastRequestMs && nowMs - prog.lastRequestMs > kPausedDisplayTimeoutMs) {
      out.state = lil::ota::State::Paused;
    }
    if (!slot.control.active && !stateTerminal(out.state)) {
      out.state = lil::ota::State::Cancelled;
    }
  } else {
    out.state = slot.control.active ? lil::ota::State::Waiting : lil::ota::State::Cancelled;
  }
  return out;
}

void OtaService::json(JsonObject output) {
  Lock lock(mutex_);
  if (!lock.held) {
    output["available"] = false;
    output["uploading"] = false;
    return;
  }
  const uint64_t nowMs = monotonicNowMs();
  output["available"] = partition_ != nullptr;
  output["uploading"] = uploading_.load(std::memory_order_acquire);
  output["dualSlot"] = true;

  JsonArray packages = output["packages"].to<JsonArray>();
  char macBuf[18];
  for (size_t s = 0; s < kSlotCount; ++s) {
    JsonObject pkg = packages.add<JsonObject>();
    const uint8_t pcb = s == 0 ? 3 : 4;
    pkg["pcb"] = pcb;
    pkg["staged"] = slots_[s].hasPackage;
    pkg["slotCapacity"] = slotCapacityBytes(s);
    if (!slots_[s].hasPackage) {
      pkg["active"] = false;
      continue;
    }
    const auto& slot = slots_[s];
    pkg["active"] = slot.control.active;
    pkg["mode"] = slot.control.singleTarget ? "single" : "fleet";
    if (slot.control.singleTarget) {
      formatMacText(slot.control.targetMac, macBuf);
      pkg["targetMac"] = macBuf;
    } else {
      pkg["targetMac"] = "";
    }
    pkg["version"] = static_cast<const char*>(slot.header.manifest.version);
    pkg["release"] = uint32_t(slot.header.manifest.release);
    pkg["size"] = uint32_t(slot.header.manifest.imageSize);
    pkg["compressedSize"] = uint32_t(slot.header.compressedBytes);
    uint32_t eligible = 0, updated = 0, pending = 0, transferring = 0, failed = 0;
    for (size_t i = 0; i < 19; ++i) {
      if (!nodes_[i].identity.release || nodes_[i].identity.pcb != pcb) continue;
      const auto ns = computeNodeStatus(i, static_cast<int>(s), nowMs);
      if (!ns.hasStatus) continue;
      ++eligible;
      using S = lil::ota::State;
      if (ns.state == S::Success) ++updated;
      else if (ns.state == S::Transferring || ns.state == S::Verifying || ns.state == S::Rebooting) ++transferring;
      else if (ns.state == S::Rejected || ns.state == S::RolledBack || ns.state == S::LowBattery) ++failed;
      else if (ns.state == S::Waiting || ns.state == S::Paused) ++pending;
    }
    pkg["eligible"] = eligible;
    pkg["updated"] = updated;
    pkg["pending"] = pending;
    pkg["transferring"] = transferring;
    pkg["failed"] = failed;
  }

  JsonArray nodes = output["nodes"].to<JsonArray>();
  int summaryIdx = -1;
  int summaryScore = -1;
  NodeEffectiveStatus summaryStatus{};

  for (size_t i = 0; i < 19; ++i) {
    const auto& n = nodes_[i];
    const uint32_t release = n.identity.release;
    if (!release) continue;
    JsonObject node = nodes.add<JsonObject>();
    formatMacText(n.mac, macBuf);
    node["mac"] = macBuf;
    node["pcb"] = n.identity.pcb;
    node["version"] = static_cast<const char*>(n.identity.version);
    node["release"] = release;
    char build[17];
    formatBuildPrefix(n.identity.build, build);
    node["build"] = build;

    const auto ns = computeNodeStatus(i, pcbToSlot(n.identity.pcb), nowMs);
    if (ns.hasStatus) {
      node["targetVersion"] = ns.targetVersion;
      node["targetRelease"] = ns.targetRelease;
      node["state"] = lil::ota::stateName(ns.state);
      node["reason"] = lil::ota::failureName(ns.failure);
      node["bytes"] = ns.bytes;
      node["total"] = ns.total;
      node["retryable"] = ns.state == lil::ota::State::RolledBack ||
                          ns.state == lil::ota::State::Rejected ||
                          ns.state == lil::ota::State::Cancelled;
      using S = lil::ota::State;
      const int score = ns.state == S::Transferring ? 5 :
                        (ns.state == S::Verifying || ns.state == S::Rebooting) ? 4 :
                        (ns.state == S::Paused || ns.state == S::LowBattery) ? 3 :
                        ns.state == S::Waiting ? 2 :
                        (ns.state == S::Rejected || ns.state == S::RolledBack) ? 1 : 0;
      if (score > summaryScore) {
        summaryScore = score;
        summaryIdx = static_cast<int>(i);
        summaryStatus = ns;
      }
    }
  }

  // Retain top-level summary fields for backwards compatibility.
  if (summaryIdx >= 0) {
    formatMacText(nodes_[summaryIdx].mac, macBuf);
    output["mac"] = macBuf;
    output["targetVersion"] = summaryStatus.targetVersion;
    output["state"] = lil::ota::stateName(summaryStatus.state);
    output["reason"] = lil::ota::failureName(summaryStatus.failure);
    output["bytes"] = summaryStatus.bytes;
    output["total"] = summaryStatus.total;
  }
}
}  // namespace station
