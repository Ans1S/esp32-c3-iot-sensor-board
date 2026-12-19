#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <atomic>
#include <esp_partition.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <memory>
#include "ota_protocol.h"

namespace station {
class OtaService {
 public:
  static constexpr size_t kSlotCount = 2;  // 0 = PCB V3, 1 = PCB V4
  static constexpr uint32_t kChunkBytes = 32768U;
  static constexpr size_t kMaxChunks =
      (lil::ota::kSlotSize + kChunkBytes - 1U) / kChunkBytes;

  bool begin();
  // Stage a package targeting a specific MAC (mac != nullptr) or all matching
  // PCB V3/V4 nodes automatically (mac == nullptr, fleet rollout).
  bool startUpload(const uint8_t* mac, String& error);
  bool upload(const uint8_t* bytes, size_t size);
  bool finishUpload(String& error);
  void abortUpload();
  String uploadError() const;
  // pcbFilter: 0 = cancel all active slots, 3 = cancel V3 only, 4 = cancel V4 only.
  bool cancel(uint8_t pcbFilter = 0);
  bool retryNode(const uint8_t mac[6]);
  bool forget(const uint8_t* mac = nullptr);
  bool respond(const uint8_t mac[6], const lil::ota::Packet& request,
               lil::ota::Packet& response);
  size_t respondWire(const uint8_t mac[6], const lil::ota::Packet& request,
                     uint8_t* wireOut, size_t wireCap);
  // Non-blocking hint for telemetry replies: returns true when an active OTA
  // package applies to this node (and radio is free for it) or the station has
  // not yet recorded the node's firmware identity.
  bool needsHello(const uint8_t mac[6]) const;
  void json(JsonObject output);

 private:
  struct ChunkEntry {
    uint32_t flashOffset = 0;  // Relative to slot base (>= 4096)
    uint16_t storedSize = 0;   // == rawSize => raw, < rawSize => compressed
    uint16_t rawSize = 0;      // 1..kChunkBytes
  };
  struct SlotHeader {
    uint32_t magic = 0;
    uint16_t format = 0;
    uint16_t chunkSize = 0;
    uint16_t chunkCount = 0;
    uint16_t flags = 0;
    uint32_t compressedBytes = 0;
    lil::ota::Manifest manifest{};
    ChunkEntry chunks[kMaxChunks]{};
    uint32_t headerCrc = 0;
  };
  static_assert(sizeof(SlotHeader) <= lil::ota::kSectorSize,
                "SlotHeader must fit inside sector 0");
  struct SlotControl {
    bool active = false;
    bool singleTarget = false;
    uint8_t targetMac[6]{};
    uint32_t release = 0;
  };
  struct Slot {
    bool hasPackage = false;
    SlotHeader header{};
    SlotControl control{};
  };
  struct Node {
    uint8_t mac[6]{};
    lil::ota::Identity identity{};
  };
  struct NodeProgress {
    uint32_t targetRelease = 0;
    uint32_t confirmed = 0;
    uint32_t failedRelease = 0;
    lil::ota::State state = lil::ota::State::Waiting;
    lil::ota::Failure failure = lil::ota::Failure::None;
    uint32_t activeNonce = 0;
    bool hasActiveNonce = false;
    uint64_t lastRequestMs = 0;
  };
  struct PersistedNodeStatus {
    uint8_t mac[6]{};
    uint32_t targetRelease = 0;
    uint32_t failedRelease = 0;
    uint32_t confirmed = 0;
    uint8_t state = 0;
    uint8_t failure = 0;
    uint8_t reserved[2]{};
  };
  struct PersistedState {
    uint32_t magic = 0;
    uint32_t version = 0;
    SlotControl controls[kSlotCount]{};
    PersistedNodeStatus nodes[19]{};
    uint32_t crc = 0;
  };

  static int pcbToSlot(uint8_t pcb) { return pcb == 3 ? 0 : (pcb == 4 ? 1 : -1); }
  uint32_t slotBaseOffset(size_t slotIndex) const;
  uint32_t slotCapacityBytes(size_t slotIndex) const;
  bool loadSlotHeaderFromFlash(size_t slotIndex, SlotHeader& out) const;
  bool validSlotHeader(const SlotHeader& header, size_t slotIndex) const;
  int findReportedNodeIndex(const uint8_t mac[6]) const;
  const Node* findReportedNode(const uint8_t mac[6]) const;
  bool nodeEligibleForSlot(size_t nodeIndex, size_t slotIndex) const;
  bool anotherNodeTransferring(size_t nodeIndex, uint64_t nowMs) const;
  bool saveState();
  bool saveNodeProgress(size_t nodeIndex, uint32_t targetRelease,
                        lil::ota::State state, lil::ota::Failure failure,
                        uint32_t confirmed, bool markFailedRelease = false);
  bool readImage(size_t slotIndex, uint32_t offset, uint8_t* output, size_t size);
  bool loadChunkToCache(size_t slotIndex, uint32_t chunkIndex);
#ifdef ESP_PLATFORM
  void scheduleChunkPrefetch(size_t slotIndex, uint32_t nextChunkIndex);
  static void prefetchTaskEntry(void* context);
  void prefetchTaskLoop();
#endif
  bool verifyStagedSlot(size_t slotIndex, const SlotHeader& header);
  [[gnu::noinline]] bool prepareUploadSlot();
  bool flushUploadChunk(const uint8_t* rawBuf, size_t rawLen, const char*& errorMsg);
#ifdef ESP_PLATFORM
  bool ensureUploadWorker();
  bool waitForUploadWorker();
  static void uploadWorkerEntry(void* context);
  void uploadWorkerLoop();
#endif
  struct NodeEffectiveStatus {
    bool hasStatus = false;
    uint32_t bytes = 0;
    uint32_t total = 0;
    uint32_t targetRelease = 0;
    const char* targetVersion = "";
    lil::ota::State state = lil::ota::State::Waiting;
    lil::ota::Failure failure = lil::ota::Failure::None;
  };
  [[gnu::noinline]] NodeEffectiveStatus computeNodeStatus(size_t nodeIndex, int slotIndex,
                                                          uint64_t nowMs) const;
  void freeUploadBuffers();
  void resetTransferState(size_t slotIndex, bool waitForPrefetch = false);
  void clearReadCache(bool waitForPrefetch = false);

  Slot slots_[kSlotCount]{};
  std::atomic<uint32_t> slotGeneration_[kSlotCount]{};
  Node nodes_[19]{};
  NodeProgress progress_[19]{};

  // Serving cache: holds one decompressed 32 KiB chunk (plus decompression scratch).
  uint8_t* readCache_ = nullptr;
  bool readCachePsram_ = false;
  uint8_t* compressedReadBuf_ = nullptr;
  bool compressedReadPsram_ = false;
  void* decompressor_ = nullptr;
  bool decompressorPsram_ = false;
  size_t cachedSlot_ = kSlotCount;
  uint32_t cachedChunkIndex_ = UINT32_MAX;
  uint16_t cachedChunkRawSize_ = 0;
#ifdef ESP_PLATFORM
  // Core 1 background prefetch cache so Core 0 (espnow-gateway, prio 19) serves
  // sequential OTA chunks without blocking lwIP on flash reads or DEFLATE.
  SemaphoreHandle_t prefetchMutex_ = nullptr;
  TaskHandle_t prefetchTask_ = nullptr;
  uint8_t* prefetchBuf_ = nullptr;
  bool prefetchBufPsram_ = false;
  uint8_t* prefetchCompBuf_ = nullptr;
  bool prefetchCompPsram_ = false;
  void* prefetchDecomp_ = nullptr;
  bool prefetchDecompPsram_ = false;
  size_t prefetchSlot_ = kSlotCount;
  uint32_t prefetchChunkIndex_ = UINT32_MAX;
  uint32_t prefetchGeneration_ = 0;
  uint16_t prefetchRawSize_ = 0;
  size_t prefetchReqSlot_ = kSlotCount;
  uint32_t prefetchReqChunk_ = UINT32_MAX;
#endif

  // Upload staging state (allocated only while uploading_ is true).
  SemaphoreHandle_t mutex_ = nullptr;
  Preferences preferences_;
  const esp_partition_t* partition_ = nullptr;
  std::atomic<bool> uploading_{false};
  bool uploadFailed_ = false;
  bool uploadSingleTarget_ = false;
  uint8_t uploadTargetMac_[6]{};
  uint8_t uploadManifestBuf_[sizeof(lil::ota::Manifest)]{};
  size_t uploadManifestBytes_ = 0;
  bool uploadManifestParsed_ = false;
  size_t uploadSlotIndex_ = kSlotCount;
  SlotHeader uploadHeader_{};
  uint32_t uploadImageBytesReceived_ = 0;
  uint32_t uploadFlashWriteOffset_ = 0;
  uint32_t uploadFlashErased_ = 0;
  uint8_t* uploadChunkBuf_[2]{};
  bool uploadChunkPsram_[2]{};
  size_t uploadActiveBuf_ = 0;
  size_t uploadChunkUsed_ = 0;
  uint8_t* uploadCompressedBuf_ = nullptr;
  bool uploadCompressedPsram_ = false;
  void* uploadCompressor_ = nullptr;
  bool uploadCompressorPsram_ = false;
#ifdef ESP_PLATFORM
  // Core 0 low-priority (prio 2, below lwIP tiT 18 / espnow-gateway 19) worker
  // compresses and flashes ping-pong 32 KiB chunks in parallel with Core 1 HTTP RX.
  SemaphoreHandle_t uploadWorkSem_ = nullptr;
  SemaphoreHandle_t uploadDoneSem_ = nullptr;
  TaskHandle_t uploadWorkerTask_ = nullptr;
  bool uploadWorkerInFlight_ = false;
  bool uploadWorkerOk_ = true;
  const char* uploadWorkerError_ = nullptr;
  size_t uploadWorkerBufIdx_ = 0;
  size_t uploadWorkerBytes_ = 0;
#endif
  String uploadErrorDetail_;
};
extern OtaService otaService;
}  // namespace station
