#pragma once
#include <Arduino.h>
#include <array>
#include "app_config.h"
#include "recording_protocol.h"
#include "filesystem_guard.h"
#include "sparkline_cache.h"

namespace station {
#pragma pack(push, 1)
struct alignas(4) HistorySample {
  uint32_t timestamp = 0;
  uint16_t capabilities = 0;
  int16_t temperatureCentiC = 0;
  uint16_t humidityCentiPercent = 0;
  uint16_t pressureDeciHpa = 0;
  uint16_t iaqDeci = 0;
  uint32_t gasResistanceOhms = 0;
  uint16_t batteryMillivolts = 0;
  uint8_t iaqAccuracy = 0;
  uint8_t sensorType = 0;
  uint8_t pcbVersion = 0;
  int16_t accelerationMilliG[3]{};
  int16_t angularRateDeciDps[3]{};
  uint16_t peakAccelerationMilliG = 0;
  uint16_t peakAngularRateDeciDps = 0;
  uint8_t motionOverrun = 0;
};
#pragma pack(pop)

struct NormalHistoryPoint {
  uint32_t timestamp = 0;
  alignas(4) lil::protocol::TelemetryPayload telemetry{};
};
struct NormalHistoryInfo {
  uint32_t revision = 0, points = 0, durablePoints = 0, pendingPoints = 0;
  uint32_t oldest = 0, newest = 0, capacityPoints = 0, intervalSeconds = 0;
  uint32_t dropped = 0;
  bool available = false, writeFailed = false;
};

// Small append-only files form an adaptive ring. No complete history is kept
// in RAM, and only normal-history pages may be recycled to recover space.
class PagedHistory {
 public:
  static constexpr size_t kPageBytes = 4096, kHeaderBytes = 64;
  static constexpr size_t kMaxPages = 256;
  static constexpr size_t kReserveBytes = 256U * 1024U;
  static constexpr uint32_t kFlushMs = 30000;
  bool begin(bool mounted);
  void resetForFactory();
  void configure(const SensorConfig* configs, size_t count);
  void setLegacyBytes(size_t bytes);
  bool appendLegacy(const uint8_t mac[6], const HistorySample& sample, uint32_t intervalSeconds);
  bool append(const uint8_t mac[6], uint32_t timestamp,
              const lil::protocol::TelemetryPayload& telemetry, uint32_t intervalSeconds,
              bool batchImport = false);
  bool flush(const uint8_t mac[6]);
  void flushDue();
  void flushAll();
  bool reserveForArchive();
  bool clear(const uint8_t mac[6]);
  NormalHistoryInfo info(const uint8_t mac[6]);
  // Only the returned prefix is valid. An unused slot may hold a filtered row.
  size_t read(const uint8_t mac[6], uint32_t after, uint32_t until,
              uint32_t oldest, NormalHistoryPoint* output, size_t capacity,
              bool& stale, bool& readError);
  // Zero-DOM binary streaming fast path ("WCH2", format=bin-v2).
  // Releases mutex_ before invoking emit so slow TCP writes never block
  // telemetry persistence or ESP-NOW replies. limit==0 streams the full range.
  struct BinaryStreamResult {
    bool ok = false;
    bool stale = false;
    bool readError = false;
    uint32_t count = 0;
    uint32_t nextAfter = 0;
  };
  using BinaryChunkEmitter = bool (*)(const uint8_t* bytes, size_t size, void* context);
  BinaryStreamResult streamBinary(const uint8_t mac[6], uint32_t after, uint32_t until,
                                  uint32_t oldest, uint32_t limit,
                                  uint8_t* scratchBuf, size_t scratchCap,
                                  BinaryChunkEmitter emit, void* emitContext);
  size_t encodeSparklines(uint8_t* out, size_t capacity,
                          const uint8_t (*filterMacs)[6] = nullptr,
                          size_t filterCount = 0);
 private:
  struct Page {
    uint8_t mac[6]{};
    uint32_t generation = 0, first = 0, last = 0, interval = 0;
    uint16_t count = 0, width = 0;
    uint8_t kind = 0;
  };
  struct Node {
    uint8_t mac[6]{};
    bool enabled = false, writeFailed = false;
    uint8_t kind = 0;
    bool durableStale = true;
    uint16_t width = 0, pending = 0, bufferBytes = 0;
    uint8_t* buffer = nullptr;
    uint32_t interval = 0, startedMs = 0, revision = 1, lastTimestamp = 0, dropped = 0;
    uint32_t durablePoints = 0, durableOldest = 0, durableNewest = 0;
  };
  int nodeIndex(const uint8_t mac[6]) const;
  size_t quotaPages();
  size_t pagesFor(const uint8_t mac[6]) const;
  size_t largestHistoryVictim(size_t excludeIndex = kMaxPages) const;
  bool removePageFile(const Page& page);
  bool erasePage(size_t index);
  bool makeSpace(const uint8_t mac[6]);
  size_t cachedFreeBytes();
  bool flushNode(Node& node);
  static void includeDurable(Node& node, const Page& page, size_t points);
  void rebuildDurable(Node& node) const;
  NormalHistoryInfo infoLocked(Node& node) const;
  SparklineCache* ensureSparklineCache();
  void hydrateSparklineLocked(const uint8_t mac[6]);
  std::array<Page, kMaxPages> pages_{};
  std::array<Node, kMaxSensors> nodes_{};
  size_t pageCount_ = 0;
  size_t legacyBytes_ = 0;
#ifdef ESP_PLATFORM
  // 256 slots (1.03 MiB in 8 MiB PSRAM) match kMaxPages 1:1 with zero aliasing.
  static constexpr size_t kPageCacheSlots = 256;
  static constexpr size_t kPageDataBytes = kPageBytes - kHeaderBytes;
  struct PageCacheSlot {
    uint8_t mac[6]{};
    uint8_t kind = 0;
    bool valid = false;
    uint32_t generation = 0;
    uint16_t count = 0;
    uint16_t width = 0;
  };
  bool ensurePageCache();
  void clearPageCache();
  void invalidatePageCache(const uint8_t mac[6], uint32_t generation);
  const uint8_t* lookupPageCache(const Page& page) const;
  void storePageCache(const Page& page, const uint8_t* bytes, size_t totalBytes);
  void appendPageCache(const Page& page, uint16_t previousCount,
                       const uint8_t* bytes, size_t addedBytes);
  PageCacheSlot* pageCacheMeta_ = nullptr;
  uint8_t* pageCacheData_ = nullptr;
  size_t cachedFreeBytes_ = 0;
  uint32_t cachedSpaceEpoch_ = 0;
  bool cachedFreeBytesValid_ = false;
#endif
  size_t cachedQuota_ = 0, budgetPages_ = kMaxPages, flushCursor_ = 0;
  uint32_t generation_ = 0;
  SparklineCache* sparklines_ = nullptr;
  SemaphoreHandle_t mutex_ = nullptr;
  bool mounted_ = false;
};
extern PagedHistory pagedHistory;
}
