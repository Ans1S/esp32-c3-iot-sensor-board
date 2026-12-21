#include "paged_history.h"
#include "history_binary.h"
#include "sensor_registry.h"
#include "filesystem_guard.h"
#include "telemetry_validation.h"
#include <LittleFS.h>
#include <esp_heap_caps.h>
#ifdef ESP_PLATFORM
#include <esp_littlefs.h>
#endif
#include <sys/stat.h>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <new>
#include <type_traits>
#include <unistd.h>

#ifndef NORMAL_HISTORY_MOUNT_PATH
#define NORMAL_HISTORY_MOUNT_PATH "/littlefs"
#endif
namespace station {
PagedHistory pagedHistory;
namespace {
constexpr uint32_t kMagic = 0x32545348;
constexpr uint8_t kEnvironment = 1, kTemperature = 2, kMotion = 3, kExtended = 4;
constexpr uint16_t kMaxRowWidth = 64;
constexpr size_t kReadBatchBytes = 512;
constexpr size_t kHistoryFilenameLength = sizeof("hist2-000000000000-00000000.bin") - 1;
constexpr size_t kHistoryPathCapacity = sizeof(NORMAL_HISTORY_MOUNT_PATH) + 1 + kHistoryFilenameLength;
struct Header {
  uint32_t magic;
  uint16_t version, width;
  uint8_t mac[6];
  uint8_t kind, reservedByte;
  uint32_t generation, interval, crc;
  uint8_t reserved[36];
};
struct EnvironmentRow { HistorySample sample{}; uint32_t crc = 0; };
struct ExtendedRow {
  uint32_t timestamp = 0;
  uint16_t capabilities = 0, flags = 0, batteryMillivolts = 0;
  uint8_t sensorType = 0, pcbVersion = 0;
  lil::protocol::ExtendedReading extended{};
  uint32_t crc = 0;
};
static_assert(offsetof(Header, crc) == 24 && offsetof(EnvironmentRow, crc) == 40 &&
              offsetof(ExtendedRow, crc) == 36);
static_assert(sizeof(Header) == 64 && sizeof(EnvironmentRow) == 44 && sizeof(ExtendedRow) == 40);
struct Guard {
  SemaphoreHandle_t mutex;
  explicit Guard(SemaphoreHandle_t value) : mutex(value) { xSemaphoreTake(mutex, portMAX_DELAY); }
  ~Guard() { xSemaphoreGive(mutex); }
};
constexpr size_t readBatchRowsForWidth(uint16_t width) {
  switch (width) {
    case 32: return kReadBatchBytes / 32;
    case 40: return kReadBatchBytes / 40;
    case 44: return kReadBatchBytes / 44;
    case 64: return kReadBatchBytes / 64;
    default: return 0;
  }
}
constexpr size_t rowsPerPageForWidth(size_t dataBytes, uint16_t width) {
  switch (width) {
    case 32: return dataBytes / 32;
    case 40: return dataBytes / 40;
    case 44: return dataBytes / 44;
    case 64: return dataBytes / 64;
    default: return 0;
  }
}
class PageRows {
 public:
  PageRows(FILE* file, uint16_t width, size_t rows)
      : file_(file), remaining_(rows), width_(width),
        batchRows_(file ? readBatchRowsForWidth(width) : 0) {}

  const uint8_t* next() {
    if (offset_ == available_) {
      if (remaining_ == 0) return nullptr;
      const size_t requested = std::min(remaining_, batchRows_);
      available_ = fread(bytes_, width_, requested, file_);
      offset_ = 0;
      // Consume the complete prefix of a short batch without retrying a torn
      // row. The caller decides whether an early end is a read error.
      if (available_ != requested && !feof(file_)) failed_ = true;
      remaining_ = available_ == requested ? remaining_ - requested : 0;
      if (available_ == 0) return nullptr;
    }
    return bytes_ + offset_++ * width_;
  }

  bool failed() const { return failed_; }

 private:
  bool failed_ = false;
  FILE* file_;
  size_t remaining_, offset_ = 0, available_ = 0;
  uint16_t width_;
  const size_t batchRows_;
  uint8_t bytes_[kReadBatchBytes];
};
uint8_t kindFor(lil::protocol::EnvironmentalSensorType type) {
  return type == lil::protocol::EnvironmentalSensorType::kTmp117 ? kTemperature :
    type == lil::protocol::EnvironmentalSensorType::kLsm6dsox ? kMotion :
    lil::protocol::hasExtendedPayload(type) ? kExtended : kEnvironment;
}
uint16_t widthFor(uint8_t kind) {
  return kind == kEnvironment ? 44 : kind == kTemperature ? 32 :
    kind == kMotion ? kMaxRowWidth : kind == kExtended ? sizeof(ExtendedRow) : 0;
}
void pathFor(const uint8_t mac[6], uint32_t generation, char (&path)[kHistoryPathCapacity]) {
  static constexpr char kPrefix[] = NORMAL_HISTORY_MOUNT_PATH "/hist2-";
  static constexpr char kHex[] = "0123456789abcdef";
  char* p = path;
  memcpy(p, kPrefix, sizeof(kPrefix) - 1);
  p += sizeof(kPrefix) - 1;
  for (size_t i = 0; i < 6; ++i) {
    const uint8_t byte = mac[i];
    *p++ = kHex[byte >> 4];
    *p++ = kHex[byte & 0x0FU];
  }
  *p++ = '-';
  for (int shift = 28; shift >= 0; shift -= 4) {
    *p++ = kHex[(generation >> shift) & 0x0FUL];
  }
  memcpy(p, ".bin", 5);
}
bool validHeader(const Header& h) {
  return h.magic == kMagic && h.version == 1 && h.generation && h.interval && h.interval <= 86400 &&
    h.width == widthFor(h.kind) && h.width &&
    h.crc == lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&h), offsetof(Header, crc));
}
// Inline single-precision rounding avoids out-of-line libm lroundf/roundf
// calls on Xtensa LX7 while preserving half-away-from-zero semantics.
inline int32_t fastRoundI32(float v) {
  return static_cast<int32_t>(v >= 0.0F ? v + 0.5F : v - 0.5F);
}
uint16_t boundedU16(float value, float scale) {
  if (!std::isfinite(value) || value <= 0.0F) return 0;
  const float scaled = value * scale;
  if (scaled >= static_cast<float>(UINT16_MAX)) return UINT16_MAX;
  return static_cast<uint16_t>(scaled + 0.5F);
}
uint32_t boundedU32(float value) {
  if (!std::isfinite(value) || value <= 0.0F) return 0;
  // Largest exact IEEE-754 float strictly below 2^32 avoids float-to-uint32 UB.
  if (value >= 4294967040.0F) return UINT32_MAX;
  return static_cast<uint32_t>(value + 0.5F);
}
void encodeEnvironment(EnvironmentRow& row, uint32_t timestamp, const lil::protocol::TelemetryPayload& t) {
  auto& s = row.sample;
  s.timestamp = timestamp; s.capabilities = t.capabilities;
  if (t.flags & lil::protocol::kSensorReadFailed) s.capabilities &= lil::protocol::kBattery;
  if (t.flags & lil::protocol::kBatteryReadFailed) s.capabilities &= ~lil::protocol::kBattery;
  if (t.flags & lil::protocol::kBme680RawFallback) s.capabilities &= ~lil::protocol::kIaq;
  s.temperatureCentiC = std::isfinite(t.temperatureC)
                            ? static_cast<int16_t>(fastRoundI32(std::max(-32768.0F, std::min(32767.0F, t.temperatureC * 100.0F))))
                            : 0;
  s.humidityCentiPercent = boundedU16(t.humidityPercent, 100.0F);
  s.pressureDeciHpa = boundedU16(t.pressureHpa, 10.0F);
  s.iaqDeci = boundedU16(t.iaq, 10.0F);
  s.gasResistanceOhms = boundedU32(t.gasResistanceOhms);
  s.batteryMillivolts = t.batteryMillivolts; s.iaqAccuracy = t.iaqAccuracy;
  s.sensorType = static_cast<uint8_t>(t.sensorType); s.pcbVersion = t.pcbVersion;
  row.crc = lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&s),sizeof(s));
}
void encodeExtended(ExtendedRow& row, uint32_t timestamp, const lil::protocol::TelemetryPayload& t) {
  row.timestamp = timestamp;
  row.capabilities = t.capabilities;
  row.flags = t.flags;
  if (t.flags & lil::protocol::kSensorReadFailed) row.capabilities &= lil::protocol::kBattery;
  if (t.flags & lil::protocol::kBatteryReadFailed) row.capabilities &= ~lil::protocol::kBattery;
  row.batteryMillivolts = t.batteryMillivolts;
  row.sensorType = static_cast<uint8_t>(t.sensorType);
  row.pcbVersion = t.pcbVersion;
  row.extended = t.extended;
  row.crc = lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&row), offsetof(ExtendedRow, crc));
}
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2")]]
#endif
void decodeEnvironment(const HistorySample& s, lil::protocol::TelemetryPayload& t) {
  t.capabilities = s.capabilities;
  t.temperatureC = s.temperatureCentiC * 0.01F; t.humidityPercent = s.humidityCentiPercent * 0.01F;
  t.pressureHpa = s.pressureDeciHpa * 0.1F; t.iaq = s.iaqDeci * 0.1F;
  t.gasResistanceOhms = s.gasResistanceOhms; t.batteryMillivolts = s.batteryMillivolts;
  t.sensorType = static_cast<lil::protocol::EnvironmentalSensorType>(s.sensorType);
  t.pcbVersion = s.pcbVersion; t.iaqAccuracy = s.iaqAccuracy;
}
bool decode(const uint8_t* bytes, uint8_t kind, NormalHistoryPoint& point) {
  // Construct the decoded payload directly in its final slot, including V5 defaults.
  using Payload = lil::protocol::TelemetryPayload;
  static_assert(std::is_trivially_destructible_v<Payload>);
  if (kind == kEnvironment) {
    EnvironmentRow row; memcpy(&row,bytes,sizeof(row));
    if (row.crc != lil::protocol::crc32(bytes,sizeof(HistorySample))) return false;
    new (&point.telemetry) Payload{};
    point.timestamp = row.sample.timestamp;
    decodeEnvironment(row.sample, point.telemetry);
  } else if (kind == kExtended) {
    ExtendedRow row; memcpy(&row, bytes, sizeof(row));
    if (row.crc != lil::protocol::crc32(bytes, offsetof(ExtendedRow, crc))) return false;
    auto& t = *new (&point.telemetry) Payload{};
    point.timestamp = row.timestamp;
    t.capabilities = row.capabilities;
    t.flags = row.flags;
    t.batteryMillivolts = row.batteryMillivolts;
    t.sensorType = static_cast<lil::protocol::EnvironmentalSensorType>(row.sensorType);
    t.pcbVersion = row.pcbVersion;
    t.extended = row.extended;
  } else {
    lil::recording::Record record{}; memcpy(&record,bytes,widthFor(kind));
    if (!lil::recording::valid(record) || kindFor(record.type) != kind) return false;
    point.timestamp = record.sampleMs;
    new (&point.telemetry) Payload(lil::recording::decode(record));
  }
  return point.timestamp >= 1577836800UL && lil::protocol::validTelemetryValues(point.telemetry);
}
void filesystemSpace(size_t& total, size_t& used) {
#ifdef ESP_PLATFORM
  total = used = 0;
  if (esp_littlefs_info("spiffs", &total, &used) != ESP_OK) {
    total = LittleFS.totalBytes();
    used = LittleFS.usedBytes();
  }
#else
  total = LittleFS.totalBytes();
  used = LittleFS.usedBytes();
#endif
}
size_t rawFreeBytes() {
  size_t total = 0, used = 0;
  filesystemSpace(total, used);
  return total > used ? total - used : 0;
}
}

bool PagedHistory::begin(bool mounted) {
  mutex_ = xSemaphoreCreateMutex();
  if (!mutex_ || !initializeFilesystemLock()) return false;
  mounted_ = mounted;
  pageCount_ = 0;
  legacyBytes_ = 0;
  cachedQuota_ = 0;
  budgetPages_ = kMaxPages;
  flushCursor_ = 0;
  generation_ = 0;
  noteFilesystemMutation();
#ifdef ESP_PLATFORM
  cachedFreeBytesValid_ = false;
  clearPageCache();
#endif
  if (sparklines_) sparklines_->resetAll();
  if (!mounted_) return true;
  FilesystemGuard fs;
  DIR* directory=opendir(NORMAL_HISTORY_MOUNT_PATH);
  if (!directory) { mounted_=false; return true; }
#ifdef ESP_PLATFORM
  auto* bootPageBuf = static_cast<uint8_t*>(
      heap_caps_malloc(kPageDataBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
#endif
  char path[kHistoryPathCapacity] = NORMAL_HISTORY_MOUNT_PATH "/";
  NormalHistoryPoint point{};
  for (;;) {
    errno = 0;
    const auto* entry = readdir(directory);
    if (!entry) {
      if (errno) mounted_ = false;
      break;
    }
    if (strncmp(entry->d_name,"hist2-",6) || strlen(entry->d_name)!=kHistoryFilenameLength ||
        strcmp(entry->d_name+kHistoryFilenameLength-4,".bin")) continue;
    memcpy(path + sizeof(NORMAL_HISTORY_MOUNT_PATH), entry->d_name, kHistoryFilenameLength + 1);
    FILE* file = fopen(path, "rb");
    if (!file) { mounted_ = false; break; }
    Header h;
    // Separate a torn header at EOF from a transient I/O failure. On error
    // preserve the file and prevent writes from reusing its generation.
    const size_t headerBytes = fread(&h, 1, sizeof(h), file);
    if (ferror(file) || (headerBytes != sizeof(h) && !feof(file))) {
      fclose(file);
      mounted_ = false;
      break;
    }
    const bool headerOk = headerBytes == sizeof(h) && validHeader(h);
    char expected[kHistoryPathCapacity]; if (headerOk) pathFor(h.mac,h.generation,expected);
    if (!headerOk || strcmp(expected,path)) {
      fclose(file);
      ::remove(path);
      noteFilesystemMutation();
      continue;
    }
    generation_ = std::max(generation_, h.generation);
    if (pageCount_ == kMaxPages) { fclose(file); continue; }
    Page page{};
    memcpy(page.mac, h.mac, 6);
    page.generation = h.generation;
    page.interval = h.interval;
    page.width = h.width;
    page.kind = h.kind;
    const uint8_t* data = nullptr;
    size_t count = rowsPerPageForWidth(kPageBytes - kHeaderBytes, h.width);
#ifdef ESP_PLATFORM
    if (bootPageBuf) {
      const size_t got = fread(bootPageBuf, h.width, count, file);
      if (got < count && !feof(file)) mounted_ = false;
      count = got;
      data = bootPageBuf;
    }
#endif
    PageRows rows(data ? nullptr : file, h.width, count);
    while (page.count < count) {
      const auto* row = data ? data + page.count * h.width : rows.next();
      if (!row || !decode(row, h.kind, point) || point.timestamp <= page.last) break;
      if (!page.count) page.first = point.timestamp;
      page.last = point.timestamp;
      ++page.count;
    }
    if (rows.failed() || ferror(file)) mounted_ = false;
    fclose(file);
    if (!mounted_) break;
#ifdef ESP_PLATFORM
    if (data && page.count) storePageCache(page, data, size_t(page.count) * page.width);
#endif
    pages_[pageCount_++] = page;
    delay(1);
  }
#ifdef ESP_PLATFORM
  if (bootPageBuf) heap_caps_free(bootPageBuf);
#endif
  closedir(directory);
  if (!mounted_) {
    pageCount_ = 0;
    return true;  // Keep the station running without a partial history.
  }
  if (pageCount_ > 1)
    std::sort(pages_.begin(), pages_.begin() + pageCount_,
              [](const Page& a, const Page& b) { return a.generation < b.generation; });
  (void)quotaPages();
  return true;
}
void PagedHistory::resetForFactory() {
  if (!mutex_) return;
  Guard lock(mutex_);
  FilesystemGuard fs;
  for (auto& n : nodes_) {
    if (n.buffer) heap_caps_free(n.buffer);
    n = {};
  }
  for (auto& p : pages_) p = {};
  pageCount_ = 0;
  legacyBytes_ = 0;
  cachedQuota_ = 0;
  budgetPages_ = kMaxPages;
  flushCursor_ = 0;
  generation_ = 0;
  noteFilesystemMutation();
#ifdef ESP_PLATFORM
  cachedFreeBytesValid_ = false;
  clearPageCache();
#endif
  if (sparklines_) sparklines_->resetAll();
}
int PagedHistory::nodeIndex(const uint8_t mac[6]) const {
  for (size_t i=0;i<nodes_.size();++i) if(nodes_[i].enabled&&!memcmp(nodes_[i].mac,mac,6))return i;
  return -1;
}
void PagedHistory::configure(const SensorConfig* configs,size_t count) {
  if (!mutex_ || !configs) return;
  Guard lock(mutex_);
  // Configuration changes do not allocate or resize the persistent history.
  size_t active = 0;
  const size_t limit = std::min(count, nodes_.size());
  for (size_t i = 0; i < limit; ++i) {
    auto& n = nodes_[i];
    const auto& c = configs[i];
    const bool enabled = c.occupied && c.provisioned &&
        c.environmentalSensorType != lil::protocol::EnvironmentalSensorType::kMax30102;
    if (n.enabled && (!enabled || memcmp(n.mac, c.mac, sizeof(n.mac)))) {
      if (mounted_ && n.pending) (void)flushNode(n);
      if (n.buffer) heap_caps_free(n.buffer);
      n = {};
    }
    if (!enabled) continue;
    ++active;
    if (!n.enabled) {
      n.enabled = true;
      memcpy(n.mac, c.mac, sizeof(n.mac));
      n.interval = c.sleepSeconds;
      rebuildDurable(n);
      n.lastTimestamp = n.durableNewest;
    } else if (!n.pending && n.interval != c.sleepSeconds) {
      // Buffered rows keep their original interval until flushed.
      n.interval = c.sleepSeconds;
      if (++n.revision == 0) ++n.revision;
    }
  }
  // Partial updates leave the remaining slots unchanged.
  for (size_t i = limit; i < nodes_.size(); ++i) active += nodes_[i].enabled;
  cachedQuota_=active && budgetPages_ ? std::max<size_t>(1, budgetPages_/active) : 0;
}
size_t PagedHistory::quotaPages() {
  size_t active=0;for(const auto& n:nodes_)if(n.enabled)++active;
  if(!active)return 0;
  // Each history page is <= 4096 bytes and occupies one LittleFS block.
  const size_t historyBytes = pageCount_ * kPageBytes;
  size_t total = 0, used = 0;
  filesystemSpace(total, used);
  const size_t normalBytes=historyBytes+legacyBytes_;
  const size_t other=used>normalBytes?used-normalBytes:0;
  const size_t reserve=historyWorkspaceReserve();
  const size_t room=(total>reserve && other<total-reserve)?(total-reserve-other):0;
  // Include an allowance for file metadata; admission also checks real free blocks.
  budgetPages_=std::min(kMaxPages,room/(kPageBytes+512));
  cachedQuota_=budgetPages_ ? std::max<size_t>(1, budgetPages_/active) : 0;
  return cachedQuota_;
}
void PagedHistory::setLegacyBytes(size_t bytes){if(mutex_){Guard lock(mutex_);legacyBytes_=bytes;}}
bool PagedHistory::appendLegacy(const uint8_t mac[6], const HistorySample& sample, uint32_t interval) {
  lil::protocol::TelemetryPayload telemetry{};
  decodeEnvironment(sample, telemetry);
  // append validates timestamp and values, then calculates the on-disk CRC.
  return append(mac, sample.timestamp, telemetry, interval, true);
}
size_t PagedHistory::pagesFor(const uint8_t mac[6]) const {size_t count=0;for(size_t i=0;i<pageCount_;++i)if(!memcmp(pages_[i].mac,mac,6))++count;return count;}
size_t PagedHistory::largestHistoryVictim(size_t excludeIndex) const {
  static_assert(kMaxPages <= size_t(UINT8_MAX) + 1);
  // Sort indices only. The page array stays in generation order and includes
  // files of retired sensors that no longer have a configured node.
  std::array<uint8_t, kMaxPages> byOwner;
  size_t candidateCount = 0;
  for (size_t i = 0; i < pageCount_; ++i) {
    if (i != excludeIndex) byOwner[candidateCount++] = static_cast<uint8_t>(i);
  }
  if (candidateCount == 0) return pageCount_;
  // When one node owns every candidate, generation order already selects the victim.
  const auto* firstOwner = pages_[byOwner[0]].mac;
  size_t same = 1;
  while (same < candidateCount && !memcmp(firstOwner, pages_[byOwner[same]].mac, 6)) ++same;
  if (same == candidateCount) return byOwner[0];
  for (size_t i = 1; i < candidateCount; ++i) {
    const uint8_t key = byOwner[i];
    size_t j = i;
    while (j > 0 && memcmp(pages_[key].mac, pages_[byOwner[j - 1]].mac, 6) < 0) {
      byOwner[j] = byOwner[j - 1];
      --j;
    }
    byOwner[j] = key;
  }

  size_t chosen = pageCount_;
  size_t largest = 0;
  for (size_t first = 0; first < candidateCount;) {
    const auto* mac = pages_[byOwner[first]].mac;
    uint8_t oldest = byOwner[first];
    size_t end = first + 1;
    for (; end < candidateCount && !memcmp(pages_[byOwner[end]].mac, mac, 6); ++end)
      oldest = std::min(oldest, byOwner[end]);
    const size_t count = end - first;
    if (count > largest || (count == largest && oldest < chosen)) {
      largest = count;
      chosen = oldest;
    }
    first = end;
  }
  return chosen;
}

bool PagedHistory::removePageFile(const Page& page) {
  char path[kHistoryPathCapacity];
  pathFor(page.mac, page.generation, path);
  if (::remove(path)) return false;
#ifdef ESP_PLATFORM
  invalidatePageCache(page.mac, page.generation);
#endif
  const int owner = nodeIndex(page.mac);
  if (owner >= 0) {
    auto& node = nodes_[static_cast<size_t>(owner)];
    node.durableStale = true;
    if (++node.revision == 0) ++node.revision;
  }
  noteFilesystemMutation();
#ifdef ESP_PLATFORM
  cachedFreeBytesValid_ = false;
#endif
  return true;
}
bool PagedHistory::erasePage(size_t index) {
  if (index >= pageCount_ || !removePageFile(pages_[index])) return false;
  std::copy(pages_.begin() + index + 1, pages_.begin() + pageCount_, pages_.begin() + index);
  --pageCount_;
  return true;
}
size_t PagedHistory::cachedFreeBytes() {
#ifdef ESP_PLATFORM
  const uint32_t epoch = filesystemSpaceEpoch();
  if (!cachedFreeBytesValid_ || cachedSpaceEpoch_ != epoch) {
    cachedFreeBytes_ = rawFreeBytes();
    cachedSpaceEpoch_ = epoch;
    cachedFreeBytesValid_ = true;
  }
  return cachedFreeBytes_;
#else
  return rawFreeBytes();
#endif
}
bool PagedHistory::makeSpace(const uint8_t mac[6]){
  const size_t quota=quotaPages();if(!quota)return false;
  while(pagesFor(mac)>=quota){size_t i=0;while(i<pageCount_&&memcmp(pages_[i].mac,mac,6))++i;if(!erasePage(i))return false;}
  while(pageCount_>=kMaxPages || rawFreeBytes()<historyWorkspaceReserve()+2*kPageBytes){
    if (!erasePage(largestHistoryVictim())) return false;
  }
  return true;
}
bool PagedHistory::append(const uint8_t mac[6],uint32_t timestamp,const lil::protocol::TelemetryPayload& telemetry,uint32_t interval,bool batchImport){
  if(!mutex_||timestamp<1577836800UL||!interval||interval>86400||
     telemetry.sensorType==lil::protocol::EnvironmentalSensorType::kMax30102||
     !lil::protocol::validTelemetryValues(telemetry))return false;
  Guard lock(mutex_);const int index=nodeIndex(mac);if(index<0||!mounted_)return false;auto& n=nodes_[index];
  if(timestamp<=n.lastTimestamp)return true;
  const uint8_t kind=kindFor(telemetry.sensorType);const uint16_t width=widthFor(kind);
  if(n.pending&&(n.kind!=kind||n.interval!=interval)&&!flushNode(n)){++n.dropped;return false;}
  n.kind=kind;n.width=width;n.interval=interval;
  if(!n.buffer){
    const size_t bytes=kPageBytes-kHeaderBytes;
    if(heap_caps_get_free_size(MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT)>bytes+1024U*1024U)
      n.buffer=static_cast<uint8_t*>(heap_caps_malloc(bytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    if(n.buffer)n.bufferBytes=bytes;
    else if(heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT)>128U*1024U+8*64){
      n.buffer=static_cast<uint8_t*>(heap_caps_malloc(8*64,MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
      if(n.buffer)n.bufferBytes=8*64;
    }
    if(!n.buffer){n.writeFailed=true;++n.dropped;return false;}
  }
  // Recalculate from the allocation so narrower rows recover the full PSRAM
  // capacity after a type change. Keep internal-RAM writes at eight rows.
  const size_t bufferRows = n.bufferBytes == kPageBytes - kHeaderBytes
      ? rowsPerPageForWidth(kPageBytes - kHeaderBytes, width) : 8;
  if(n.pending>=bufferRows&&!flushNode(n)){++n.dropped;return false;}
  uint8_t* output=n.buffer+size_t(n.pending)*width;
  if (kind == kEnvironment) {
    encodeEnvironment(*new (output) EnvironmentRow{}, timestamp, telemetry);
  } else if (kind == kExtended) {
    encodeExtended(*new (output) ExtendedRow{}, timestamp, telemetry);
  } else {
    const uint16_t mask = telemetry.flags & lil::protocol::kBatteryReadFailed
                              ? uint16_t(~lil::protocol::kBattery) : UINT16_MAX;
    const auto record = lil::recording::encode(1, timestamp, telemetry, mask);
    memcpy(output, &record, width);
  }
  if(!n.pending)n.startedMs=millis();
  ++n.pending;n.lastTimestamp=timestamp;if(++n.revision==0)++n.revision;
  if (auto* sc = ensureSparklineCache()) {
    sc->pushSample(mac, timestamp, n.revision, telemetry);
  }
  if(n.pending==bufferRows||(!batchImport&&interval>=60))return flushNode(n);
  return true;
}
bool PagedHistory::flushNode(Node& n) {
  if (!n.pending) return true;
  FilesystemGuard fs;
  if (!fs) return false;
  const size_t capacity = rowsPerPageForWidth(kPageBytes - kHeaderBytes, n.width);
  n.writeFailed = true;
  while (n.pending) {
    size_t index = pageCount_;
    for (size_t i = pageCount_; i > 0; --i) {
      const auto& page = pages_[i - 1];
      if (memcmp(page.mac, n.mac, 6)) continue;
      if (page.kind == n.kind && page.interval == n.interval && page.count < capacity)
        index = i - 1;
      break;
    }
    const bool create = index == pageCount_;
    if (create) {
      if (generation_ == UINT32_MAX || !makeSpace(n.mac)) return false;
      index = pageCount_;  // Eviction can change the insertion position.
      auto& page = pages_[index];
      page = {};
      memcpy(page.mac, n.mac, 6);
      page.width = n.width;
      page.kind = n.kind;
      page.interval = n.interval;
      page.generation = ++generation_;
    } else if (cachedFreeBytes() < historyWorkspaceReserve() + 2 * kPageBytes) {
      if (!erasePage(largestHistoryVictim(index))) return false;
      continue;  // The append position may have moved.
    }

    auto& page = pages_[index];
    const size_t count = std::min<size_t>(n.pending, capacity - page.count);
    const size_t position = kHeaderBytes + size_t(page.count) * n.width;
    char path[kHistoryPathCapacity];
    pathFor(page.mac, page.generation, path);
    FILE* file = fopen(path, create ? "w+b" : "r+b");
    if (!file) return false;
    bool ok;
    if (create) {
      Header h{};
      h.magic = kMagic;
      h.version = 1;
      memcpy(h.mac, n.mac, 6);
      h.width = n.width;
      h.kind = n.kind;
      h.interval = n.interval;
      h.generation = page.generation;
      h.crc = lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&h), offsetof(Header, crc));
      ok = fwrite(&h, 1, sizeof(h), file) == sizeof(h);
    } else {
      // Only a known excess tail can be truncated. Never extend a short file.
      struct stat st;
      ok = fstat(fileno(file), &st) == 0 && st.st_size >= 0 &&
           size_t(st.st_size) >= position &&
           (size_t(st.st_size) == position || !ftruncate(fileno(file), position)) &&
           !fseek(file, position, SEEK_SET);
    }
    ok = ok && fwrite(n.buffer, n.width, count, file) == count &&
         !fflush(file) && !fsync(fileno(file)) && !fseek(file, position, SEEK_SET);
    uint32_t firstTimestamp = 0;
    uint32_t lastTimestamp = 0;
    const size_t tsOffset = (n.kind == kEnvironment || n.kind == kExtended)
                                ? 0U
                                : offsetof(lil::recording::Record, sampleMs);
    PageRows rows(file, n.width, count);
    for (size_t i = 0; ok && i < count; ++i) {
      const auto* row = rows.next();
      ok = row && !memcmp(row, n.buffer + i * n.width, n.width);
      if (ok && (i == 0 || i + 1 == count)) {
        uint32_t ts = 0;
        memcpy(&ts, row + tsOffset, sizeof(ts));
        if (i == 0) firstTimestamp = ts;
        if (i + 1 == count) lastTimestamp = ts;
      }
    }
    ok = ok && !ferror(file);
    const bool closed = fclose(file) == 0;
    if (!ok || !closed) {
#ifdef ESP_PLATFORM
      if (!create) invalidatePageCache(page.mac, page.generation);
#endif
      if (create) ::remove(path);
      noteFilesystemMutation();
      return false;
    }
#ifdef ESP_PLATFORM
    const uint16_t previousCount = page.count;
#endif
    if (create) ++pageCount_;
    if (!page.count) {
      page.first = firstTimestamp;
      noteFilesystemMutation();
    }
    page.last = lastTimestamp;
    page.count += count;
#ifdef ESP_PLATFORM
    if (create) {
      storePageCache(page, n.buffer, count * n.width);
    } else {
      appendPageCache(page, previousCount, n.buffer, count * n.width);
    }
#endif
    if (!n.durableStale) includeDurable(n, page, count);
    n.pending -= count;
    if (n.pending) memmove(n.buffer, n.buffer + count * n.width, size_t(n.pending) * n.width);
  }
  n.writeFailed = false;
  return true;
}
bool PagedHistory::flush(const uint8_t mac[6]){if(!mutex_)return false;Guard lock(mutex_);const int i=nodeIndex(mac);return i>=0&&flushNode(nodes_[i]);}
void PagedHistory::flushDue() {
  if (!mutex_) return;
  Guard lock(mutex_);
  const uint32_t now = millis();
  size_t index = flushCursor_;
  for (size_t step = 0; step < nodes_.size(); ++step) {
    auto& n = nodes_[index];
    if (++index == nodes_.size()) index = 0;
    if (n.enabled && n.pending && now - n.startedMs >= kFlushMs) {
      flushNode(n);
      n.startedMs = millis();
      flushCursor_ = index;
      break;
    }
  }
}
void PagedHistory::flushAll(){
  if(!mutex_||!mounted_)return;
  Guard lock(mutex_);
  for(auto& n:nodes_)if(n.enabled&&n.pending)(void)flushNode(n);
}
bool PagedHistory::reserveForArchive(){
  if(!mutex_||!mounted_)return false;
  Guard lock(mutex_);FilesystemGuard fs;noteArchiveWork();
  while(rawFreeBytes()<historyWorkspaceReserve()+2*kPageBytes){if(!pageCount_||!erasePage(largestHistoryVictim()))return false;}
  return true;
}
bool PagedHistory::clear(const uint8_t mac[6]) {
  if (!mutex_ || !mounted_) return false;
  Guard lock(mutex_);
  FilesystemGuard fs;
  // Compact once. After a failed unlink retain that page and all later pages.
  size_t kept = 0;
  bool ok = true;
  for (size_t i = 0; i < pageCount_; ++i) {
    if (ok && !memcmp(pages_[i].mac, mac, 6)) {
      if (removePageFile(pages_[i])) continue;
      ok = false;
    }
    if (kept != i) pages_[kept] = pages_[i];
    ++kept;
  }
  pageCount_ = kept;
  if (!ok) return false;
  const int index = nodeIndex(mac);
  if (index >= 0) {
    auto& node = nodes_[index];
    node.pending = 0;
    node.lastTimestamp = 0;
    node.writeFailed = false;
    if (++node.revision == 0) ++node.revision;
  }
  if (sparklines_) sparklines_->clear(mac);
  return true;
}
void PagedHistory::includeDurable(Node& node, const Page& page, size_t points) {
  if (!points) return;
  node.durablePoints += points;
  if (!node.durableOldest || page.first < node.durableOldest) node.durableOldest = page.first;
  node.durableNewest = std::max(node.durableNewest, page.last);
}

void PagedHistory::rebuildDurable(Node& node) const {
  node.durablePoints = node.durableOldest = node.durableNewest = 0;
  for (size_t i = 0; i < pageCount_; ++i) {
    const auto& page = pages_[i];
    if (!memcmp(page.mac, node.mac, 6)) includeDurable(node, page, page.count);
  }
  node.durableStale = false;
}

NormalHistoryInfo PagedHistory::infoLocked(Node& n) const {
  if (n.durableStale) rebuildDurable(n);
  NormalHistoryInfo info{};
  info.available = mounted_;
  info.revision = n.revision;
  info.pendingPoints = n.pending;
  info.intervalSeconds = n.interval;
  info.dropped = n.dropped;
  info.writeFailed = n.writeFailed;
  info.durablePoints = n.durablePoints;
  info.oldest = n.durableOldest;
  info.newest = n.pending ? n.lastTimestamp : n.durableNewest;
  // Appends are strictly newer than the last durable timestamp.
  if (!info.oldest && n.pending) {
    NormalHistoryPoint first{};
    if (decode(n.buffer, n.kind, first)) info.oldest = first.timestamp;
  }
  info.points = info.durablePoints + n.pending;
  info.capacityPoints = cachedQuota_ * rowsPerPageForWidth(kPageBytes - kHeaderBytes, n.width ? n.width : 44);
  return info;
}
NormalHistoryInfo PagedHistory::info(const uint8_t mac[6]){if(!mutex_)return {};Guard lock(mutex_);const int i=nodeIndex(mac);return i<0?NormalHistoryInfo{}:infoLocked(nodes_[i]);}
#ifdef ESP_PLATFORM
bool PagedHistory::ensurePageCache() {
  if (pageCacheMeta_ && pageCacheData_) return true;
  constexpr size_t kDataBytes = kPageCacheSlots * kPageDataBytes;
  constexpr size_t kMetaBytes = kPageCacheSlots * sizeof(PageCacheSlot);
  if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) <=
      kDataBytes + kMetaBytes + 2U * 1024U * 1024U) {
    return false;
  }
  // Publish only a complete cache. Allocate the larger block first.
  constexpr uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
  auto* data = static_cast<uint8_t*>(heap_caps_malloc(kDataBytes, caps));
  if (!data) return false;
  auto* meta = static_cast<PageCacheSlot*>(
      heap_caps_calloc(kPageCacheSlots, sizeof(PageCacheSlot), caps));
  if (!meta) {
    heap_caps_free(data);
    return false;
  }
  pageCacheData_ = data;
  pageCacheMeta_ = meta;
  return true;
}

void PagedHistory::clearPageCache() {
  if (!pageCacheMeta_) return;
  for (size_t i = 0; i < kPageCacheSlots; ++i) pageCacheMeta_[i].valid = false;
}

void PagedHistory::invalidatePageCache(const uint8_t mac[6], uint32_t generation) {
  if (!pageCacheMeta_) return;
  auto& slot = pageCacheMeta_[generation & (kPageCacheSlots - 1U)];
  if (slot.valid && slot.generation == generation && memcmp(slot.mac, mac, 6) == 0) {
    slot.valid = false;
  }
}

const uint8_t* PagedHistory::lookupPageCache(const Page& page) const {
  if (!pageCacheMeta_ || !pageCacheData_ || page.count == 0) return nullptr;
  const size_t idx = page.generation & (kPageCacheSlots - 1U);
  const auto& slot = pageCacheMeta_[idx];
  if (!slot.valid || slot.generation != page.generation ||
      slot.count != page.count || slot.width != page.width ||
      slot.kind != page.kind || memcmp(slot.mac, page.mac, 6) != 0) {
    return nullptr;
  }
  return pageCacheData_ + idx * kPageDataBytes;
}

void PagedHistory::storePageCache(const Page& page, const uint8_t* bytes, size_t totalBytes) {
  if (!bytes || page.count == 0 || totalBytes == 0 || totalBytes > kPageDataBytes) return;
  if (!ensurePageCache()) return;
  const size_t idx = page.generation & (kPageCacheSlots - 1U);
  auto& slot = pageCacheMeta_[idx];
  slot.valid = false;
  memcpy(pageCacheData_ + idx * kPageDataBytes, bytes, totalBytes);
  memcpy(slot.mac, page.mac, 6);
  slot.kind = page.kind;
  slot.generation = page.generation;
  slot.count = page.count;
  slot.width = page.width;
  slot.valid = true;
}

void PagedHistory::appendPageCache(const Page& page, uint16_t previousCount,
                                   const uint8_t* bytes, size_t addedBytes) {
  if (!pageCacheMeta_ || !pageCacheData_ || !bytes || !addedBytes) return;
  const size_t idx = page.generation & (kPageCacheSlots - 1U);
  auto& slot = pageCacheMeta_[idx];
  if (!slot.valid || slot.generation != page.generation ||
      slot.count != previousCount || slot.width != page.width ||
      slot.kind != page.kind || memcmp(slot.mac, page.mac, 6) != 0) {
    // Only invalidate if this slot held a different count for the same page.
    if (slot.valid && slot.generation == page.generation &&
        memcmp(slot.mac, page.mac, 6) == 0) {
      slot.valid = false;
    }
    return;
  }
  const size_t offset = size_t(previousCount) * page.width;
  if (offset + addedBytes > kPageDataBytes) {
    slot.valid = false;
    return;
  }
  memcpy(pageCacheData_ + idx * kPageDataBytes + offset, bytes, addedBytes);
  slot.count = page.count;
}
#endif

size_t PagedHistory::read(const uint8_t mac[6], uint32_t after, uint32_t until,
                          uint32_t oldest, NormalHistoryPoint* output,
                          size_t capacity, bool& stale, bool& error) {
  stale = error = false;
  if (!mutex_ || !output) return 0;
  Guard lock(mutex_);
  if (!mounted_) { error = true; return 0; }
  const int index = nodeIndex(mac);
  if (index < 0) return 0;
  auto& n = nodes_[index];
  if (oldest || !until) {
    const auto info = infoLocked(n);
    if (oldest && (!info.oldest || info.oldest > oldest)) {
      stale = true;
      return 0;
    }
    if (!until) until = info.newest;
  }
  if (after >= until || !capacity) return 0;
  size_t copied = 0;
  const auto accept = [&](const uint8_t* bytes, uint8_t kind) {
    // Both loops check capacity. Only advance past validated, in-window rows.
    auto& point = output[copied];
    if (!bytes || !decode(bytes, kind, point)) {
      error = true;
      return false;
    }
    if (point.timestamp > after && point.timestamp <= until) ++copied;
    return point.timestamp < until;
  };
#ifdef ESP_PLATFORM
  uint8_t* pageBuf = nullptr;
#endif
  // Acquire the shared filesystem mutex lazily only on a PSRAM cache miss so
  // cached /api/history reads never contend with background LittleFS writes.
  bool fsHeld = false;
  auto ensureFs = [&]() {
    if (!fsHeld) {
      SemaphoreHandle_t m = filesystemMutex();
      if (m) {
        xSemaphoreTake(m, portMAX_DELAY);
        fsHeld = true;
      }
    }
  };
  struct FsRelease {
    bool& held;
    ~FsRelease() {
      if (held) {
        SemaphoreHandle_t m = filesystemMutex();
        if (m) xSemaphoreGive(m);
      }
    }
  } fsRelease{fsHeld};
  for (size_t i = 0; i < pageCount_ && copied < capacity && !error; ++i) {
    const auto& page = pages_[i];
    if (page.last <= after || page.first > until || memcmp(page.mac, mac, 6)) continue;
    const uint8_t* data = nullptr;
    FILE* file = nullptr;
#ifdef ESP_PLATFORM
    const size_t totalBytes = size_t(page.count) * page.width;
    data = lookupPageCache(page);
#endif
    if (!data) {
      ensureFs();
      char path[kHistoryPathCapacity];
      pathFor(page.mac, page.generation, path);
      file = fopen(path, "rb");
      if (!file) { error = true; break; }
      if (fseek(file, kHeaderBytes, SEEK_SET)) { fclose(file); error = true; break; }
#ifdef ESP_PLATFORM
      if (!pageBuf) pageBuf = static_cast<uint8_t*>(
          heap_caps_malloc(kPageDataBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
      if (pageBuf && totalBytes <= kPageDataBytes) {
        error = fread(pageBuf, 1, totalBytes, file) != totalBytes;
        fclose(file);
        if (error) break;
        file = nullptr;
        data = pageBuf;
      }
#endif
    }
    // Cached, full-page and low-memory reads use the same validation and
    // snapshot boundaries. Only a completely checked page enters the cache.
    PageRows rows(file, page.width, page.count);
    size_t row = 0;
    while (row < page.count && copied < capacity) {
      const auto* bytes = data ? data + row * page.width : rows.next();
      ++row;
      if (!accept(bytes, page.kind)) break;
    }
    if (file) fclose(file);
#ifdef ESP_PLATFORM
    if (error) invalidatePageCache(page.mac, page.generation);
    else if (data && data == pageBuf && row == page.count) storePageCache(page, data, totalBytes);
#endif
  }
#ifdef ESP_PLATFORM
  if (pageBuf) heap_caps_free(pageBuf);
#endif
  for (size_t i = 0; !error && i < n.pending && copied < capacity; ++i) {
    if (!accept(n.buffer + i * n.width, n.kind)) break;
  }
  return copied;
}

namespace {
#if (defined(__GNUC__) || defined(__clang__)) && \
    defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
using AliasedU32 = uint32_t __attribute__((may_alias, aligned(4)));
using AliasedU16 = uint16_t __attribute__((may_alias, aligned(2)));
#endif

inline uint32_t readU32Unaligned(const uint8_t* p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
         (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
inline uint32_t readU32Aligned(const uint8_t* p) {
#if (defined(__GNUC__) || defined(__clang__)) && \
    defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
  return *reinterpret_cast<const AliasedU32*>(__builtin_assume_aligned(p, 4));
#else
  uint32_t v;
  memcpy(&v, p, sizeof(v));
  return v;
#endif
}
inline uint16_t readU16Aligned(const uint8_t* p) {
#if (defined(__GNUC__) || defined(__clang__)) && \
    defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
  return *reinterpret_cast<const AliasedU16*>(__builtin_assume_aligned(p, 2));
#else
  uint16_t v;
  memcpy(&v, p, sizeof(v));
  return v;
#endif
}
inline void writeU32Aligned(uint8_t* p, uint32_t v) {
#if (defined(__GNUC__) || defined(__clang__)) && \
    defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
  *reinterpret_cast<AliasedU32*>(__builtin_assume_aligned(p, 4)) = v;
#else
  memcpy(p, &v, sizeof(v));
#endif
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2")]]
#endif
inline uint32_t rawRowTimestamp(const uint8_t* row, uint8_t kind) {
  const size_t offset = (kind == kEnvironment || kind == kExtended)
                            ? 0U
                            : offsetof(lil::recording::Record, sampleMs);
  if ((reinterpret_cast<uintptr_t>(row) & 3U) == 0) {
    return readU32Aligned(row + offset);
  }
  return readU32Unaligned(row + offset);
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2"), gnu::noinline]]
#endif
size_t findFirstRowAfter(const uint8_t* data, size_t count, uint16_t width,
                         uint8_t kind, uint32_t after) {
  const size_t tsOffset = (kind == kEnvironment || kind == kExtended)
                              ? 0U
                              : offsetof(lil::recording::Record, sampleMs);
  const bool aligned = ((reinterpret_cast<uintptr_t>(data) | width) & 3U) == 0;
  size_t lo = 0, hi = count;
  if (aligned) {
    const uint8_t* base = static_cast<const uint8_t*>(__builtin_assume_aligned(data, 4)) + tsOffset;
    while (lo < hi) {
      const size_t mid = (lo + hi) >> 1;
      if (readU32Aligned(base + mid * width) <= after) lo = mid + 1;
      else hi = mid;
    }
    return lo;
  }
  while (lo < hi) {
    const size_t mid = (lo + hi) >> 1;
    if (readU32Unaligned(data + mid * width + tsOffset) <= after) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

struct WireBatchResult {
  size_t nextRow;
  size_t outOffset;
  uint16_t rowsPacked;
  uint32_t lastCursor;
  bool bufferFull;
  bool limitReached;
  bool reachedUntil;
};

// Xtensa LX7 hardware-tuned batch packer: guarantees 4-byte aligned word
// loads/stores (l32i.n / s32i.n), hoists kind dispatch outside the loop,
// eliminates every per-row memcpy call, stack temp, canary, and FPU op.
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2"), gnu::noinline]]
#endif
WireBatchResult packVerifiedWireBatch(uint8_t kind, const uint8_t* data, size_t count,
                                      uint16_t width, size_t row, uint32_t cursorAfter,
                                      uint32_t effectiveUntil, uint32_t remainingLimit,
                                      uint8_t* dstBuf, size_t outOffset, size_t dstCap) {
  WireBatchResult res{row, outOffset, 0, cursorAfter, false, false, false};
  if (((reinterpret_cast<uintptr_t>(data) | reinterpret_cast<uintptr_t>(dstBuf) |
        outOffset | width) & 3U) != 0) {
    return res;
  }

  if (kind == kEnvironment) {
    static_assert(offsetof(HistorySample, timestamp) == 0);
    static_assert(offsetof(HistorySample, capabilities) == 4);
    static_assert(offsetof(HistorySample, temperatureCentiC) == 6);
    static_assert(offsetof(HistorySample, humidityCentiPercent) == 8);
    static_assert(offsetof(HistorySample, pressureDeciHpa) == 10);
    static_assert(offsetof(HistorySample, iaqDeci) == 12);
    static_assert(offsetof(HistorySample, gasResistanceOhms) == 14);
    static_assert(offsetof(HistorySample, batteryMillivolts) == 18);
    static_assert(offsetof(HistorySample, iaqAccuracy) == 20);
    static_assert(offsetof(HistorySample, sensorType) == 21);
    static_assert(offsetof(HistorySample, pcbVersion) == 22);
    static_assert(offsetof(HistorySample, motionOverrun) == 39);
    constexpr size_t kWire = sizeof(WireHistoryEnvRow);
    const uint8_t* src = static_cast<const uint8_t*>(__builtin_assume_aligned(data + row * width, 4));
    uint8_t* dst = static_cast<uint8_t*>(__builtin_assume_aligned(dstBuf + outOffset, 4));
    uint8_t* const dstEnd = dstBuf + dstCap;
    while (row < count) {
      if (dst + kWire > dstEnd) { res.bufferFull = true; break; }
      const uint32_t ts = readU32Aligned(src);
      if (ts > effectiveUntil) { row = count; res.reachedUntil = true; break; }
      if (ts > cursorAfter) {
        const uint32_t w4 = readU32Aligned(src + 4);
        const uint32_t w8 = readU32Aligned(src + 8);
        const uint32_t w12 = readU32Aligned(src + 12);
        const uint32_t w16 = readU32Aligned(src + 16);
        const uint32_t w20 = readU32Aligned(src + 20);
        writeU32Aligned(dst + 0, ts);
        writeU32Aligned(dst + 4, w4);                                      // caps + tempCentiC
        writeU32Aligned(dst + 8, w8);                                      // hum + press
        writeU32Aligned(dst + 12, (w12 & 0xFFFFU) | (w16 & 0xFFFF0000U));  // iaqDeci + batteryMv
        writeU32Aligned(dst + 16, (w12 >> 16) | (w16 << 16));              // gasResistanceOhms
        writeU32Aligned(dst + 20, (w20 & 0x00FFFFFFU) | (src[39] ? 0x01000000U : 0U));
        dst += kWire;
        ++res.rowsPacked;
        cursorAfter = ts;
        if (remainingLimit && --remainingLimit == 0) {
          res.limitReached = true;
          ++row;
          break;
        }
      }
      ++row;
      src += width;
    }
    res.nextRow = row;
    res.outOffset = static_cast<size_t>(dst - dstBuf);
    res.lastCursor = cursorAfter;
    return res;
  }

  if (kind == kTemperature) {
    constexpr size_t kWire = sizeof(WireHistoryTempRow);
    constexpr size_t kTsOff = offsetof(lil::recording::Record, sampleMs);
    constexpr size_t kTempOff = offsetof(lil::recording::Record, values);
    constexpr size_t kCapsOff = offsetof(lil::recording::Record, capabilities);
    constexpr size_t kBattOff = offsetof(lil::recording::Record, batteryMv);
    constexpr size_t kTypeOff = offsetof(lil::recording::Record, type);
    constexpr size_t kFlagsOff = offsetof(lil::recording::Record, flags);
    static_assert((kTsOff & 3U) == 0 && (kTempOff & 1U) == 0 &&
                  (kCapsOff & 1U) == 0 && (kBattOff & 1U) == 0);
    const uint8_t* src = static_cast<const uint8_t*>(__builtin_assume_aligned(data + row * width, 4));
    uint8_t* dst = static_cast<uint8_t*>(__builtin_assume_aligned(dstBuf + outOffset, 4));
    uint8_t* const dstEnd = dstBuf + dstCap;
    while (row < count) {
      if (dst + kWire > dstEnd) { res.bufferFull = true; break; }
      const uint32_t ts = readU32Aligned(src + kTsOff);
      if (ts > effectiveUntil) { row = count; res.reachedUntil = true; break; }
      if (ts > cursorAfter) {
        writeU32Aligned(dst + 0, ts);
        const uint32_t tempBits = uint32_t(readU16Aligned(src + kTempOff)) |
                                  (uint32_t(readU16Aligned(src + kTempOff + 2)) << 16);
        writeU32Aligned(dst + 4, tempBits);
        const uint32_t capsBatt = uint32_t(readU16Aligned(src + kCapsOff)) |
                                  (uint32_t(readU16Aligned(src + kBattOff)) << 16);
        writeU32Aligned(dst + 8, capsBatt);
        const uint32_t tail = uint32_t(src[kTypeOff]) |
                              ((src[kFlagsOff] & lil::protocol::kLiveGap) ? 0x00010000UL : 0UL);
        writeU32Aligned(dst + 12, tail);
        dst += kWire;
        ++res.rowsPacked;
        cursorAfter = ts;
        if (remainingLimit && --remainingLimit == 0) {
          res.limitReached = true;
          ++row;
          break;
        }
      }
      ++row;
      src += width;
    }
    res.nextRow = row;
    res.outOffset = static_cast<size_t>(dst - dstBuf);
    res.lastCursor = cursorAfter;
    return res;
  }

  if (kind == kMotion) {
    constexpr size_t kWire = sizeof(WireHistoryMotionRow);
    constexpr size_t kTsOff = offsetof(lil::recording::Record, sampleMs);
    constexpr size_t kValOff = offsetof(lil::recording::Record, values);
    constexpr size_t kCapsOff = offsetof(lil::recording::Record, capabilities);
    constexpr size_t kBattOff = offsetof(lil::recording::Record, batteryMv);
    constexpr size_t kTypeOff = offsetof(lil::recording::Record, type);
    constexpr size_t kFlagsOff = offsetof(lil::recording::Record, flags);
    constexpr size_t kOverrunOff = kValOff + offsetof(lil::protocol::MotionReading, fifoOverrun);
    static_assert((kTsOff & 3U) == 0 && (kValOff & 3U) == 2 &&
                  (kCapsOff & 1U) == 0 && (kBattOff & 1U) == 0);
    const uint8_t* src = static_cast<const uint8_t*>(__builtin_assume_aligned(data + row * width, 4));
    uint8_t* dst = static_cast<uint8_t*>(__builtin_assume_aligned(dstBuf + outOffset, 4));
    uint8_t* const dstEnd = dstBuf + dstCap;
    while (row < count) {
      if (dst + kWire > dstEnd) { res.bufferFull = true; break; }
      const uint32_t ts = readU32Aligned(src + kTsOff);
      if (ts > effectiveUntil) { row = count; res.reachedUntil = true; break; }
      if (ts > cursorAfter) {
        const uint8_t recFlags = src[kFlagsOff];
        const bool feedback = (recFlags & lil::protocol::kMotionFeedbackPresent) != 0;
        const bool overrun = feedback ? ((recFlags & lil::protocol::kMotionStoredOverrun) != 0)
                                      : (src[kOverrunOff] != 0);
        writeU32Aligned(dst + 0, ts);
        const uint32_t capsBatt = uint32_t(readU16Aligned(src + kCapsOff)) |
                                  (uint32_t(readU16Aligned(src + kBattOff)) << 16);
        writeU32Aligned(dst + 4, capsBatt);
        const uint32_t tail = uint32_t(src[kTypeOff]) |
                              (((recFlags & lil::protocol::kLiveGap) || overrun) ? 0x00010000UL : 0UL);
        writeU32Aligned(dst + 8, tail);
        // kValOff is 2-byte aligned (offset 22): funnel-shift 9 aligned 32-bit
        // words into 8 aligned 32-bit float words with zero memcpy calls.
        uint32_t prevWord = readU32Aligned(src + (kValOff - 2));
        for (size_t w = 0; w < 8; ++w) {
          const uint32_t nextWord = readU32Aligned(src + (kValOff + 2) + w * 4);
          writeU32Aligned(dst + 12 + w * 4, (prevWord >> 16) | (nextWord << 16));
          prevWord = nextWord;
        }
        dst += kWire;
        ++res.rowsPacked;
        cursorAfter = ts;
        if (remainingLimit && --remainingLimit == 0) {
          res.limitReached = true;
          ++row;
          break;
        }
      }
      ++row;
      src += width;
    }
    res.nextRow = row;
    res.outOffset = static_cast<size_t>(dst - dstBuf);
    res.lastCursor = cursorAfter;
    return res;
  }

  if (kind == kExtended) {
    constexpr size_t kWire = sizeof(WireHistoryExtendedRow);
    constexpr size_t kCapsOff = offsetof(ExtendedRow, capabilities);
    constexpr size_t kBattOff = offsetof(ExtendedRow, batteryMillivolts);
    constexpr size_t kTypeOff = offsetof(ExtendedRow, sensorType);
    constexpr size_t kPcbOff = offsetof(ExtendedRow, pcbVersion);
    constexpr size_t kExtOff = offsetof(ExtendedRow, extended);
    static_assert((kCapsOff & 1U) == 0 && (kBattOff & 1U) == 0 && (kExtOff & 3U) == 0);
    const uint8_t* src = static_cast<const uint8_t*>(__builtin_assume_aligned(data + row * width, 4));
    uint8_t* dst = static_cast<uint8_t*>(__builtin_assume_aligned(dstBuf + outOffset, 4));
    uint8_t* const dstEnd = dstBuf + dstCap;
    while (row < count) {
      if (dst + kWire > dstEnd) { res.bufferFull = true; break; }
      const uint32_t ts = readU32Aligned(src);
      if (ts > effectiveUntil) { row = count; res.reachedUntil = true; break; }
      if (ts > cursorAfter) {
        writeU32Aligned(dst + 0, ts);
        const uint32_t capsBatt = uint32_t(readU16Aligned(src + kCapsOff)) |
                                  (uint32_t(readU16Aligned(src + kBattOff)) << 16);
        writeU32Aligned(dst + 4, capsBatt);
        const uint32_t tail = uint32_t(src[kTypeOff]) | (uint32_t(src[kPcbOff]) << 8);
        writeU32Aligned(dst + 8, tail);
        for (size_t w = 0; w < 6; ++w) {
          writeU32Aligned(dst + 12 + w * 4, readU32Aligned(src + kExtOff + w * 4));
        }
        dst += kWire;
        ++res.rowsPacked;
        cursorAfter = ts;
        if (remainingLimit && --remainingLimit == 0) {
          res.limitReached = true;
          ++row;
          break;
        }
      }
      ++row;
      src += width;
    }
    res.nextRow = row;
    res.outOffset = static_cast<size_t>(dst - dstBuf);
    res.lastCursor = cursorAfter;
    return res;
  }

  return res;
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
bool loadVerifiedColdPage(const uint8_t mac[6], uint32_t generation, uint16_t count,
                          uint16_t width, uint8_t kind, uint8_t* buf, size_t totalBytes) {
  FilesystemGuard fs;
  if (!fs || !buf || totalBytes > PagedHistory::kPageBytes - PagedHistory::kHeaderBytes) {
    return false;
  }
  char path[kHistoryPathCapacity];
  pathFor(mac, generation, path);
  FILE* file = fopen(path, "rb");
  if (!file) return false;
  const bool readOk = !fseek(file, PagedHistory::kHeaderBytes, SEEK_SET) &&
                      fread(buf, 1, totalBytes, file) == totalBytes;
  fclose(file);
  if (!readOk) return false;
  // Validate every row on a cold flash read before caching or sending.
  NormalHistoryPoint checkPoint{};
  uint32_t prevTs = 0;
  for (size_t r = 0; r < count; ++r) {
    if (!decode(buf + r * width, kind, checkPoint) || checkPoint.timestamp <= prevTs) {
      return false;
    }
    prevTs = checkPoint.timestamp;
  }
  return true;
}
}  // namespace

PagedHistory::BinaryStreamResult PagedHistory::streamBinary(
    const uint8_t mac[6], uint32_t after, uint32_t until, uint32_t oldest,
    uint32_t limit, uint8_t* scratchBuf, size_t scratchCap,
    BinaryChunkEmitter emit, void* emitContext) {
  BinaryStreamResult result{};
  if (!mutex_ || !mac || !scratchBuf || !emit ||
      ((reinterpret_cast<uintptr_t>(scratchBuf) & 3U) != 0) ||
      scratchCap < sizeof(BinaryHistoryChunkHeader) + sizeof(WireHistoryMotionRow)) {
    return result;
  }

  // Validate mount state, node existence and snapshot boundary before emitting.
  uint32_t effectiveUntil = until;
  uint32_t snapshotOldest = oldest;
  {
    Guard lock(mutex_);
    if (!mounted_) {
      result.readError = true;
      return result;
    }
    const int index = nodeIndex(mac);
    if (index < 0) {
      result.ok = true;
      return result;
    }
    const auto info = infoLocked(nodes_[index]);
    if (snapshotOldest && (!info.oldest || info.oldest > snapshotOldest)) {
      result.stale = true;
      return result;
    }
    if (!effectiveUntil) effectiveUntil = info.newest;
    if (!snapshotOldest) snapshotOldest = info.oldest;
  }
  if (after >= effectiveUntil) {
    result.ok = true;
    return result;
  }

  uint8_t* coldPageBuf = nullptr;
#ifdef ESP_PLATFORM
  auto ensureColdPageBuf = [&]() -> uint8_t* {
    if (!coldPageBuf) {
      coldPageBuf = static_cast<uint8_t*>(
          heap_caps_malloc(kPageDataBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    return coldPageBuf;
  };
#else
  std::unique_ptr<uint8_t[]> hostColdBuf;
  auto ensureColdPageBuf = [&]() -> uint8_t* {
    if (!hostColdBuf) hostColdBuf.reset(new (std::nothrow) uint8_t[kPageBytes - kHeaderBytes]);
    coldPageBuf = hostColdBuf.get();
    return coldPageBuf;
  };
#endif
  struct ColdCleanup {
    uint8_t*& ptr;
    ~ColdCleanup() {
#ifdef ESP_PLATFORM
      if (ptr) heap_caps_free(ptr);
#else
      (void)ptr;
#endif
    }
  } coldCleanup{coldPageBuf};

  uint32_t cursorAfter = after;
  uint32_t lastGeneration = 0;
  size_t resumeRow = 0;
  bool limitReached = false;
  bool reachedUntil = false;
  bool emitFailed = false;

  // Stream durable pages (and if a background flush moves pending rows to disk
  // mid-stream, resume pages seamlessly so no in-window row is ever skipped).
  bool unresolvedFlush = false;
  for (int pass = 0; pass < 6; ++pass) {
    unresolvedFlush = false;
    for (;;) {
      uint8_t chunkKind = 0;
      uint16_t chunkRows = 0;
      size_t outOffset = sizeof(BinaryHistoryChunkHeader);
      bool donePages = false;

      {
        Guard lock(mutex_);
        if (!mounted_) {
          result.readError = true;
          break;
        }
        const int index = nodeIndex(mac);
        if (index < 0) {
          if (snapshotOldest) {
            result.stale = true;
            break;
          }
          donePages = true;
        } else {
          auto& node = nodes_[index];
          if (snapshotOldest) {
            const auto info = infoLocked(node);
            if (!info.oldest || info.oldest > snapshotOldest) {
              result.stale = true;
              break;
            }
          }

          // Pack one or more same-kind pages into scratchBuf before unlocking.
          for (;;) {
            size_t pageIdx = pageCount_;
            for (size_t i = 0; i < pageCount_; ++i) {
              const auto& p = pages_[i];
              if (p.generation < lastGeneration) continue;
              if (p.generation == lastGeneration && resumeRow == 0) continue;
              if (p.last <= cursorAfter || p.first > effectiveUntil ||
                  memcmp(p.mac, mac, 6) != 0) {
                continue;
              }
              pageIdx = i;
              break;
            }
            if (pageIdx == pageCount_) {
              donePages = true;
              break;
            }

            const Page page = pages_[pageIdx];
            const size_t wireStride = wireHistoryRowSize(page.kind);
            if (!wireStride) {
              result.readError = true;
              break;
            }
            // If this page has a different row kind than buffered rows, flush first.
            if (chunkRows > 0 && page.kind != chunkKind) break;
            if (outOffset + wireStride > scratchCap) break;
            chunkKind = page.kind;

            const uint8_t* data = nullptr;
            bool verifiedPage = false;
#ifdef ESP_PLATFORM
            data = lookupPageCache(page);
            verifiedPage = data != nullptr;
#endif
            const size_t totalBytes = size_t(page.count) * page.width;
            if (!data) {
              uint8_t* buf = ensureColdPageBuf();
              if (!loadVerifiedColdPage(page.mac, page.generation, page.count,
                                        page.width, page.kind, buf, totalBytes)) {
#ifdef ESP_PLATFORM
                invalidatePageCache(page.mac, page.generation);
#endif
                result.readError = true;
                break;
              }
#ifdef ESP_PLATFORM
              storePageCache(page, buf, totalBytes);
#endif
              data = buf;
              verifiedPage = true;
            }
            (void)verifiedPage;

            size_t row = (page.generation == lastGeneration) ? resumeRow : 0;
            if (row == 0 && page.first <= cursorAfter) {
              row = findFirstRowAfter(data, page.count, page.width, page.kind, cursorAfter);
            }
            const uint32_t remLimit = limit ? (limit - result.count) : 0;
            const auto batch = packVerifiedWireBatch(
                page.kind, data, page.count, page.width, row, cursorAfter,
                effectiveUntil, remLimit, scratchBuf, outOffset, scratchCap);
            outOffset = batch.outOffset;
            chunkRows += batch.rowsPacked;
            result.count += batch.rowsPacked;
            cursorAfter = batch.lastCursor;
            if (batch.limitReached) {
              limitReached = true;
              if (cursorAfter < effectiveUntil) result.nextAfter = cursorAfter;
            }
            if (batch.reachedUntil) {
              reachedUntil = true;
            }
            lastGeneration = page.generation;
            resumeRow = (batch.nextRow < page.count) ? batch.nextRow : 0;
            if (limitReached || reachedUntil || batch.bufferFull) break;
          }
        }
      }

      if (chunkRows > 0) {
        static_assert(sizeof(BinaryHistoryChunkHeader) == 4);
        writeU32Aligned(scratchBuf, uint32_t(chunkKind) | (uint32_t(chunkRows) << 16));
        if (!emit(scratchBuf, outOffset, emitContext)) {
          emitFailed = true;
          break;
        }
      }
      if (result.stale || result.readError || limitReached || reachedUntil || donePages) break;
    }
    if (result.stale || result.readError || limitReached || reachedUntil || emitFailed) break;

    // Stream any in-window pending RAM-buffered rows (already validated on append).
    // Relocate by cursorAfter under mutex_ on every chunk so a concurrent partial
    // flush shifting node.buffer cannot skip unemitted rows.
    bool flushedMidStream = false;
    for (;;) {
      uint8_t chunkKind = 0;
      uint16_t chunkRows = 0;
      size_t outOffset = sizeof(BinaryHistoryChunkHeader);
      bool donePending = false;
      {
        Guard lock(mutex_);
        const int index = nodeIndex(mac);
        if (!mounted_) {
          result.readError = true;
          break;
        }
        if (index < 0) {
          if (snapshotOldest) {
            result.stale = true;
            break;
          }
          donePending = true;
        } else {
          auto& node = nodes_[index];
          if (snapshotOldest) {
            const auto info = infoLocked(node);
            if (!info.oldest || info.oldest > snapshotOldest) {
              result.stale = true;
              break;
            }
          }
          // Check if a concurrent flush created/extended a page past cursorAfter.
          for (size_t i = 0; i < pageCount_; ++i) {
            const auto& p = pages_[i];
            if (p.last > cursorAfter && p.first <= effectiveUntil &&
                memcmp(p.mac, mac, 6) == 0) {
              flushedMidStream = true;
              lastGeneration = p.generation;
              resumeRow = 0;
              break;
            }
          }
          if (flushedMidStream) break;
          if (!node.buffer || node.pending == 0) {
            donePending = true;
          } else {
            const size_t wireStride = wireHistoryRowSize(node.kind);
            if (!wireStride) {
              result.readError = true;
              break;
            }
            chunkKind = node.kind;
            size_t startRow = 0;
            if (rawRowTimestamp(node.buffer, node.kind) <= cursorAfter) {
              startRow = findFirstRowAfter(
                  node.buffer, node.pending, node.width, node.kind, cursorAfter);
            }
            if (startRow >= node.pending) {
              donePending = true;
            } else {
              const uint32_t remLimit = limit ? (limit - result.count) : 0;
              const auto batch = packVerifiedWireBatch(
                  node.kind, node.buffer, node.pending, node.width, startRow,
                  cursorAfter, effectiveUntil, remLimit, scratchBuf, outOffset, scratchCap);
              outOffset = batch.outOffset;
              chunkRows += batch.rowsPacked;
              result.count += batch.rowsPacked;
              cursorAfter = batch.lastCursor;
              if (batch.limitReached) {
                limitReached = true;
                if (cursorAfter < effectiveUntil) result.nextAfter = cursorAfter;
              }
              if (batch.reachedUntil) {
                reachedUntil = true;
              }
              if (batch.nextRow >= node.pending) donePending = true;
            }
          }
        }
      }
      if (chunkRows > 0) {
        static_assert(sizeof(BinaryHistoryChunkHeader) == 4);
        writeU32Aligned(scratchBuf, uint32_t(chunkKind) | (uint32_t(chunkRows) << 16));
        if (!emit(scratchBuf, outOffset, emitContext)) {
          emitFailed = true;
          break;
        }
      }
      if (flushedMidStream || result.stale || result.readError || limitReached ||
          reachedUntil || donePending) {
        break;
      }
    }
    if (!flushedMidStream || result.stale || result.readError || limitReached || emitFailed) {
      break;
    }
    unresolvedFlush = true;
    // Reset generation scan cleanly for any page created or appended by the concurrent flush.
    lastGeneration = 0;
    resumeRow = 0;
  }
  if (unresolvedFlush && !result.readError && !emitFailed) {
    result.stale = true;
  }

  result.ok = !result.stale && !result.readError && !emitFailed;
  return result;
}

SparklineCache* PagedHistory::ensureSparklineCache() {
  if (sparklines_) return sparklines_;
#ifdef ESP_PLATFORM
  void* mem = nullptr;
  if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) >
      sizeof(SparklineCache) + 256U * 1024U) {
    mem = heap_caps_malloc(sizeof(SparklineCache),
                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  if (!mem) {
    mem = heap_caps_malloc(sizeof(SparklineCache),
                           MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }
  if (mem) sparklines_ = new (mem) SparklineCache();
#else
  sparklines_ = new (std::nothrow) SparklineCache();
#endif
  return sparklines_;
}

void PagedHistory::hydrateSparklineLocked(const uint8_t mac[6]) {
  auto* sc = ensureSparklineCache();
  if (!sc || sc->isHydrated(mac)) return;
  const int index = nodeIndex(mac);
  if (index < 0) return;
  auto& node = nodes_[index];

  // Clear any partial samples pushed by append() prior to initial hydration so
  // the chronological replay below is never filtered by lastTimestamp.
  sc->clear(mac);

  // Collect newest pages covering at most SparklineCache::kPoints rows.
  size_t pageIndices[4]{};
  size_t selectedPages = 0;
  size_t accumulated = node.pending;
  for (size_t i = pageCount_; i > 0 && accumulated < SparklineCache::kPoints && selectedPages < 4; --i) {
    const auto& page = pages_[i - 1];
    if (memcmp(page.mac, mac, 6) != 0 || !page.count) continue;
    pageIndices[selectedPages++] = i - 1;
    accumulated += page.count;
  }

  // Feed selected pages in chronological order (oldest selected -> newest).
  size_t skip = accumulated > SparklineCache::kPoints
                    ? (accumulated - SparklineCache::kPoints)
                    : 0;
  NormalHistoryPoint point{};
  for (size_t p = selectedPages; p > 0; --p) {
    const auto& page = pages_[pageIndices[p - 1]];
    const size_t startRow = skip < page.count ? skip : page.count;
    skip = skip > page.count ? (skip - page.count) : 0;
    if (startRow >= page.count) continue;

    const uint8_t* cached = nullptr;
#ifdef ESP_PLATFORM
    cached = lookupPageCache(page);
#endif
    if (cached) {
      for (size_t r = startRow; r < page.count; ++r) {
        if (decode(cached + r * page.width, page.kind, point)) {
          sc->pushSample(mac, point.timestamp, node.revision, point.telemetry);
        }
      }
    } else if (mounted_) {
      FilesystemGuard fs;
      if (fs) {
        char path[kHistoryPathCapacity];
        pathFor(page.mac, page.generation, path);
        FILE* file = fopen(path, "rb");
        if (file) {
          if (fseek(file, static_cast<long>(kHeaderBytes + startRow * page.width), SEEK_SET) == 0) {
            PageRows rows(file, page.width, page.count - startRow);
            while (const uint8_t* raw = rows.next()) {
              if (decode(raw, page.kind, point)) {
                sc->pushSample(mac, point.timestamp, node.revision, point.telemetry);
              }
            }
          }
          fclose(file);
        }
      }
    }
  }

  // Include any buffered pending rows not yet flushed to a page.
  if (node.buffer && node.pending > 0) {
    const size_t startRow = skip < node.pending ? skip : 0;
    for (size_t r = startRow; r < node.pending; ++r) {
      if (decode(node.buffer + r * node.width, node.kind, point)) {
        sc->pushSample(mac, point.timestamp, node.revision, point.telemetry);
      }
    }
  }

  sc->markHydrated(mac, node.revision);
}

size_t PagedHistory::encodeSparklines(uint8_t* out, size_t capacity,
                                      const uint8_t (*filterMacs)[6],
                                      size_t filterCount) {
  if (!mutex_ || !out || capacity < sizeof(SparklineWireHeader)) return 0;
  Guard lock(mutex_);
  auto* sc = ensureSparklineCache();
  if (!sc) return 0;
  if (filterMacs && filterCount > 0) {
    for (size_t i = 0; i < filterCount; ++i) {
      if (!sc->isHydrated(filterMacs[i])) hydrateSparklineLocked(filterMacs[i]);
    }
  } else {
    for (const auto& node : nodes_) {
      if (node.enabled && !sc->isHydrated(node.mac)) {
        hydrateSparklineLocked(node.mac);
      }
    }
  }
  return sc->encodeBinary(out, capacity, filterMacs, filterCount);
}
}  // namespace station
