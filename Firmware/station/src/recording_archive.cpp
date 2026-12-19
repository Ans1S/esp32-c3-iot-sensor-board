#include "identity_text.h"
#include "recording_archive.h"
#include "filesystem_guard.h"
#include "paged_history.h"
#include "telemetry_validation.h"
#include <LittleFS.h>
#ifdef ESP_PLATFORM
#include <esp_littlefs.h>
#endif
#include <algorithm>
#include <errno.h>
#include <stdio.h>
#include <unistd.h>
#include <dirent.h>
#ifndef RECORDING_MOUNT_PATH
#define RECORDING_MOUNT_PATH "/littlefs"
#endif

namespace station {
RecordingArchive recordingArchive;
namespace {
constexpr uint32_t kMagic = 0x41524331;
constexpr size_t kReserveBytes = 256U * 1024U;
constexpr size_t kPrefixLength = 4 + 12 + 1;
constexpr size_t kRecordingPathCapacity =
    sizeof(RECORDING_MOUNT_PATH "/") - 1 + kPrefixLength + 16 + sizeof(".bin");
// Naturally aligned fields retain the original on-disk layout.
struct Header {
  uint32_t magic;
  uint16_t version, width;
  uint64_t session, epochMs;
  uint32_t expected, durationMs;
  lil::protocol::EnvironmentalSensorType type;
  uint8_t reserved[27];
  uint32_t crc;
};
static_assert(sizeof(Header) == 64 && offsetof(Header, width) == 6 &&
              offsetof(Header, session) == 8 && offsetof(Header, epochMs) == 16 &&
              offsetof(Header, expected) == 24 && offsetof(Header, durationMs) == 28 &&
              offsetof(Header, type) == 32 && offsetof(Header, crc) == 60);
struct Guard {
  SemaphoreHandle_t mutex;
  explicit Guard(SemaphoreHandle_t value) : mutex(value) { xSemaphoreTake(mutex, portMAX_DELAY); }
  ~Guard() { xSemaphoreGive(mutex); }
};
constexpr char kHex[] = "0123456789abcdef";
void prefix(const uint8_t mac[6], char* output) {
  memcpy(output, "rec-", 4);
  for (unsigned i = 0; i < 6; ++i) {
    const uint8_t byte = mac[i];
    output[4 + 2 * i] = kHex[byte >> 4];
    output[5 + 2 * i] = kHex[byte & 15];
  }
  output[kPrefixLength - 1] = '-';
}
void pathFor(const uint8_t mac[6], uint64_t session, char (&output)[kRecordingPathCapacity]) {
  constexpr char root[] = RECORDING_MOUNT_PATH "/";
  static_assert(sizeof(root) - 1 + kPrefixLength + 16 + sizeof(".bin") <= sizeof(output));
  memcpy(output, root, sizeof(root) - 1);
  char* name = output + sizeof(root) - 1;
  prefix(mac, name);
  formatSessionText(session, name + kPrefixLength);
  memcpy(name + kPrefixLength + 16, ".bin", sizeof(".bin"));
}
bool headerValid(const Header& h) {
  return h.magic == kMagic && h.version == 1 && h.session && h.width == lil::recording::size(h.type) &&
      h.width && h.crc == lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&h), sizeof(h)-4);
}
bool load(FILE* file, Header& header, uint32_t& count, long* fileLength = nullptr) {
  // Every caller passes a freshly opened stream positioned at the header.
  if (fread(&header, 1, sizeof(header), file) != sizeof(header) || !headerValid(header)) return false;
  if (fseek(file, 0, SEEK_END)) return false;
  const long length = ftell(file);
  if (length < long(sizeof(header))) return false;
  if (fileLength) *fileLength = length;
  const size_t dataBytes = static_cast<size_t>(length) - sizeof(header);
  const unsigned shift = header.width == 32 ? 5U : (header.width == 64 ? 6U : 7U);
  count = static_cast<uint32_t>(dataBytes >> shift);
  return count <= header.expected;
}
void infoFrom(const Header& h, uint32_t count, RecordingInfo& info) {
  info = {h.session,h.epochMs,h.expected,count,h.durationMs,h.type};
}
enum class RowRead { Valid, Corrupt, IoError };
bool validRow(const Header& header, const lil::recording::Record& record) {
  return record.type == header.type &&
      memcmp(&record.session, &header.session, sizeof(header.session)) == 0 &&
      lil::recording::valid(record) &&
      lil::protocol::validTelemetryValues(lil::recording::decode(record));
}
RowRead readAt(FILE* file, const Header& h, uint32_t index, lil::recording::Record& record) {
  const size_t width = h.width;
  if (width > sizeof(record) || fseek(file, sizeof(Header) + size_t(index) * width, SEEK_SET) ||
      fread(&record, 1, width, file) != width) return RowRead::IoError;
  // The compact row overwrote the entire prefix, including the default age.
  memset(reinterpret_cast<uint8_t*>(&record) + width, 0, sizeof(record) - width);
  return validRow(h, record) ? RowRead::Valid : RowRead::Corrupt;
}
bool readableTail(FILE* file, const Header& header, uint32_t& count, lil::recording::Record& last) {
  while (count) {
    const auto result = readAt(file, header, count - 1, last);
    if (result == RowRead::Valid) return true;
    // A failed read provides no evidence that the stored bytes are corrupt.
    if (result == RowRead::IoError) return false;
    --count;
  }
  return true;
}
}
bool RecordingArchive::begin() { mutex_ = xSemaphoreCreateMutex(); return mutex_ != nullptr && initializeFilesystemLock(); }
size_t RecordingArchive::freeBytesLocked() const {
  size_t total = 0, used = 0;
#ifdef ESP_PLATFORM
  if (esp_littlefs_info("spiffs", &total, &used) != ESP_OK) {
    total = LittleFS.totalBytes();
    used = LittleFS.usedBytes();
  }
#else
  total = LittleFS.totalBytes();
  used = LittleFS.usedBytes();
#endif
  return total > kReserveBytes && used < total - kReserveBytes
             ? total - kReserveBytes - used
             : 0;
}
size_t RecordingArchive::cachedFreeBytesLocked() const {
  const uint32_t epoch = filesystemSpaceEpoch();
  if (!cachedFreeValid_ || cachedFreeEpoch_ != epoch) {
    cachedFreeBytes_ = freeBytesLocked();
    cachedFreeEpoch_ = epoch;
    cachedFreeValid_ = true;
  }
  return cachedFreeBytes_;
}
bool RecordingArchive::needsArchiveReserve(size_t neededBytes) const {
  Guard guard(mutex_);
  return !cachedFreeValid_ || cachedFreeEpoch_ != filesystemSpaceEpoch() ||
         cachedFreeBytes_ < neededBytes;
}
size_t RecordingArchive::freeBytes() const {
  if (!mutex_) return 0;
  Guard guard(mutex_);
  FilesystemGuard filesystem;
  cachedFreeValid_ = false;
  return cachedFreeBytesLocked();
}
bool RecordingArchive::append(const uint8_t mac[6], const lil::recording::Upload& upload) {
  const auto& record = upload.record;
  const uint32_t expected = upload.totalRecords;
  const uint32_t duration = upload.durationMs;
  const uint32_t sampleMs = record.sampleMs;
  if (!mutex_ || !expected || expected > 200000 || sampleMs > duration ||
      !lil::recording::valid(record) ||
      !lil::protocol::validTelemetryValues(lil::recording::decode(record))) return false;
  const auto recordWidth = lil::recording::size(record.type);
  // Only trigger normal-history reclamation when cached space is tight or stale,
  // avoiding a full LittleFS tree walk on every 32-128 B recording sample.
  // Release mutex_ before calling pagedHistory to preserve global lock order.
  if (needsArchiveReserve(sizeof(Header) + recordWidth + 65536)) {
    pagedHistory.reserveForArchive();
  }
  Guard guard(mutex_);
  FilesystemGuard filesystem;
  if (!filesystem) return false;
  const uint64_t session = record.session;
  char path[kRecordingPathCapacity]; pathFor(mac, session, path);
  FILE* file = fopen(path, "r+b");
  Header h;
  uint32_t count;
  long fileLength;
  auto hasFreeSpace = [&](size_t needed) {
    if (cachedFreeBytesLocked() >= needed) return true;
    // Always re-query LittleFS before rejecting a write in case space was freed.
    cachedFreeValid_ = false;
    return cachedFreeBytesLocked() >= needed;
  };
  if (!file) {
    if (errno != ENOENT) return false;
    const auto width = recordWidth;
    if (!hasFreeSpace(sizeof(Header) + width + 4096)) return false;
    h = {kMagic, 1, static_cast<uint16_t>(width), session, upload.sessionEpochMs,
         expected, duration, record.type, {}, 0};
    h.crc = lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&h), offsetof(Header, crc));
    char temporary[sizeof(path) + 4];
    memcpy(temporary, path, sizeof(path) - 1);
    memcpy(temporary + sizeof(path) - 1, ".tmp", 5);
    file = fopen(temporary, "w+b");
    if (!file) return false;
    const bool written = fwrite(&h, 1, sizeof(h), file) == sizeof(h) && !fflush(file) && !fsync(fileno(file));
    const bool closed = fclose(file) == 0;
    if (!written || !closed || rename(temporary, path)) {
      ::remove(temporary);
      return false;
    }
    file = fopen(path, "r+b");
  }
  if (!file || !load(file, h, count, &fileLength)) { if (file) fclose(file); return false; }
  if (h.session != session || h.type != record.type || h.expected != expected || h.durationMs != duration) {
    fclose(file); return false;
  }
  lil::recording::Record last{};
  if (!readableTail(file, h, count, last)) { fclose(file); return false; }
  // The newest row is the common retry after a lost ACK. The verified tail
  // already contains every byte needed to confirm that replay.
  if (count && sampleMs <= last.sampleMs) {
    uint32_t low = 0, high = count - 1;
    while (sampleMs != last.sampleMs && low < high) {
      const uint32_t middle = low + (high - low) / 2;
      if (readAt(file, h, middle, last) != RowRead::Valid) {
        fclose(file);
        return false;
      }
      if (last.sampleMs < sampleMs) low = middle + 1;
      else high = middle;
    }
    const bool duplicate = sampleMs == last.sampleMs && !memcmp(&last, &record, h.width);
    return fclose(file) == 0 && duplicate;
  }
  const long committedEnd = sizeof(Header) + size_t(count)*h.width;
  if (count >= h.expected || (fileLength != committedEnd && ftruncate(fileno(file), committedEnd)) ||
      !hasFreeSpace(size_t(h.width) + 4096) ||
      fseek(file, committedEnd, SEEK_SET) ||
      fwrite(&record, 1, h.width, file) != h.width || fflush(file) || fsync(fileno(file))) { fclose(file); return false; }
  // record was already CRC- and value-validated above; verify exact durable
  // readback without re-decoding the payload.
  uint8_t verifyBuf[sizeof(lil::recording::Record)];
  const bool ok = !fseek(file, committedEnd, SEEK_SET) &&
                  fread(verifyBuf, 1, h.width, file) == h.width &&
                  !memcmp(verifyBuf, &record, h.width);
  const bool closed = fclose(file) == 0;
  if (ok && closed) {
    if (cachedFreeValid_) {
      const size_t afterEnd = static_cast<size_t>(committedEnd) + h.width;
      const bool crossedBlock = (static_cast<size_t>(committedEnd) / 4096U) != (afterEnd / 4096U);
      cachedFreeBytes_ = cachedFreeBytes_ > h.width ? cachedFreeBytes_ - h.width : 0;
      if (crossedBlock || cachedFreeBytes_ < 65536U) cachedFreeValid_ = false;
    }
    noteArchiveWork();
    if (cachedFreeValid_) cachedFreeEpoch_ = filesystemSpaceEpoch();
  } else {
    noteFilesystemMutation();
  }
  return ok && closed; // Only this result permits the durable radio ACK.
}
bool RecordingArchive::appendBatch(const uint8_t mac[6],
                                   const lil::recording::BatchUploadHeader& batch,
                                   const uint8_t* packedRecords, size_t packedBytes) {
  if (!mutex_ || !packedRecords || batch.recordCount == 0 ||
      batch.recordCount > lil::recording::kMaxBatchRecords ||
      !batch.totalRecords || batch.totalRecords > 200000) return false;
  const size_t width = lil::recording::size(batch.type);
  if (!width || batch.recordWidth != width ||
      packedBytes != size_t(batch.recordCount) * width) return false;

  // Validate every record (CRC, type, monotonic sampleMs, semantic bounds)
  // before touching LittleFS.
  uint64_t session = 0;
  uint32_t prevSampleMs = 0;
  for (uint8_t i = 0; i < batch.recordCount; ++i) {
    const uint8_t* row = packedRecords + size_t(i) * width;
    if (!lil::recording::validRecordBytes(row, width)) return false;
    lil::recording::Record expanded{};
    memcpy(&expanded, row, width);
    if (expanded.type != batch.type || expanded.sampleMs > batch.durationMs ||
        !lil::protocol::validTelemetryValues(lil::recording::decode(expanded))) return false;
    if (i == 0) {
      session = expanded.session;
    } else if (expanded.session != session || expanded.sampleMs <= prevSampleMs) {
      return false;
    }
    prevSampleMs = expanded.sampleMs;
  }

  if (needsArchiveReserve(sizeof(Header) + packedBytes + 65536)) {
    pagedHistory.reserveForArchive();
  }
  Guard guard(mutex_);
  FilesystemGuard filesystem;
  if (!filesystem) return false;
  auto hasFreeSpace = [&](size_t needed) {
    if (cachedFreeBytesLocked() >= needed) return true;
    cachedFreeValid_ = false;
    return cachedFreeBytesLocked() >= needed;
  };
  char path[kRecordingPathCapacity]; pathFor(mac, session, path);
  FILE* file = fopen(path, "r+b");
  Header h;
  uint32_t count;
  long fileLength;
  if (!file) {
    if (errno != ENOENT) return false;
    if (!hasFreeSpace(sizeof(Header) + packedBytes + 4096)) return false;
    h = {kMagic, 1, static_cast<uint16_t>(width), session, batch.sessionEpochMs,
         batch.totalRecords, batch.durationMs, batch.type, {}, 0};
    h.crc = lil::protocol::crc32(reinterpret_cast<const uint8_t*>(&h), offsetof(Header, crc));
    char temporary[sizeof(path) + 4];
    memcpy(temporary, path, sizeof(path) - 1);
    memcpy(temporary + sizeof(path) - 1, ".tmp", 5);
    file = fopen(temporary, "w+b");
    if (!file) return false;
    const bool written = fwrite(&h, 1, sizeof(h), file) == sizeof(h) && !fflush(file) && !fsync(fileno(file));
    const bool closed = fclose(file) == 0;
    if (!written || !closed || rename(temporary, path)) {
      ::remove(temporary);
      return false;
    }
    file = fopen(path, "r+b");
  }
  if (!file || !load(file, h, count, &fileLength)) { if (file) fclose(file); return false; }
  if (h.session != session || h.type != batch.type ||
      h.expected != batch.totalRecords || h.durationMs != batch.durationMs) {
    fclose(file); return false;
  }
  lil::recording::Record last{};
  if (!readableTail(file, h, count, last)) { fclose(file); return false; }

  // Skip any already-stored prefix (e.g., lost ACK replay of an entire or partial batch).
  uint8_t firstNew = 0;
  if (count) {
    auto matchesStoredRow = [&](const uint8_t* candidateRow, uint32_t candidateMs) -> bool {
      lil::recording::Record stored = last;
      if (candidateMs < stored.sampleMs) {
        uint32_t low = 0, high = count - 1;
        while (candidateMs != stored.sampleMs && low < high) {
          const uint32_t middle = low + (high - low) / 2;
          if (readAt(file, h, middle, stored) != RowRead::Valid) return false;
          if (stored.sampleMs < candidateMs) low = middle + 1;
          else high = middle;
        }
      }
      return candidateMs == stored.sampleMs && !memcmp(&stored, candidateRow, width);
    };
    while (firstNew < batch.recordCount) {
      uint32_t sampleMs = 0;
      memcpy(&sampleMs, packedRecords + size_t(firstNew) * width + offsetof(lil::recording::Record, sampleMs), sizeof(sampleMs));
      if (sampleMs > last.sampleMs) break;
      ++firstNew;
    }
    if (firstNew == batch.recordCount) {
      // Entire batch is at or below last.sampleMs: confirm exact stored match.
      const uint8_t* tailRow = packedRecords + size_t(batch.recordCount - 1) * width;
      uint32_t tailSampleMs = 0;
      memcpy(&tailSampleMs, tailRow + offsetof(lil::recording::Record, sampleMs), sizeof(tailSampleMs));
      const bool dup = matchesStoredRow(tailRow, tailSampleMs);
      return fclose(file) == 0 && dup;
    }
    if (firstNew > 0) {
      // Partial overlap: confirm the skipped boundary row exists on disk with identical bytes.
      const uint8_t* overlapRow = packedRecords + size_t(firstNew - 1) * width;
      uint32_t overlapSampleMs = 0;
      memcpy(&overlapSampleMs, overlapRow + offsetof(lil::recording::Record, sampleMs), sizeof(overlapSampleMs));
      if (!matchesStoredRow(overlapRow, overlapSampleMs)) {
        fclose(file);
        return false;
      }
    }
  }
  const uint8_t newCount = batch.recordCount - firstNew;
  const size_t newBytes = size_t(newCount) * width;
  const uint8_t* src = packedRecords + size_t(firstNew) * width;
  const long committedEnd = sizeof(Header) + size_t(count) * width;
  if (count + newCount > h.expected ||
      (fileLength != committedEnd && ftruncate(fileno(file), committedEnd)) ||
      !hasFreeSpace(newBytes + 4096) ||
      fseek(file, committedEnd, SEEK_SET) ||
      fwrite(src, 1, newBytes, file) != newBytes || fflush(file) || fsync(fileno(file))) {
    fclose(file);
    return false;
  }
  // Verify durable readback of the appended batch in 256-byte chunks.
  bool ok = !fseek(file, committedEnd, SEEK_SET);
  uint8_t verifyBuf[256];
  size_t verified = 0;
  while (ok && verified < newBytes) {
    const size_t chunk = std::min(sizeof(verifyBuf), newBytes - verified);
    ok = fread(verifyBuf, 1, chunk, file) == chunk &&
         !memcmp(verifyBuf, src + verified, chunk);
    verified += chunk;
  }
  const bool closed = fclose(file) == 0;
  if (ok && closed) {
    if (cachedFreeValid_) {
      const size_t afterEnd = static_cast<size_t>(committedEnd) + newBytes;
      const bool crossedBlock = (static_cast<size_t>(committedEnd) / 4096U) != (afterEnd / 4096U);
      cachedFreeBytes_ = cachedFreeBytes_ > newBytes ? cachedFreeBytes_ - newBytes : 0;
      if (crossedBlock || cachedFreeBytes_ < 65536U) cachedFreeValid_ = false;
    }
    noteArchiveWork();
    if (cachedFreeValid_) cachedFreeEpoch_ = filesystemSpaceEpoch();
  } else {
    noteFilesystemMutation();
  }
  return ok && closed;
}
std::vector<RecordingInfo> RecordingArchive::list(const uint8_t mac[6]) {
  std::vector<RecordingInfo> result;
  if (!mutex_) return result;
  Guard guard(mutex_);
  FilesystemGuard filesystem;
  constexpr size_t rootLength = sizeof(RECORDING_MOUNT_PATH "/") - 1;
  constexpr size_t nameLength = kPrefixLength + 16 + 4;
  char path[kRecordingPathCapacity] = RECORDING_MOUNT_PATH "/";
  static_assert(rootLength + nameLength + 1 <= sizeof(path));
  char* name = path + rootLength;
  prefix(mac, name);
  DIR* directory = opendir(RECORDING_MOUNT_PATH); if (!directory) return result;
  while (auto* entry = readdir(directory)) {
    if (strncmp(entry->d_name, name, kPrefixLength) ||
        strlen(entry->d_name) != nameLength ||
        memcmp(entry->d_name + nameLength - 4, ".bin", 4)) continue;
    memcpy(name + kPrefixLength, entry->d_name + kPrefixLength, nameLength - kPrefixLength + 1);
    FILE* file = fopen(path, "rb"); if (!file) continue;
    Header header; uint32_t count;
    if (load(file, header, count)) {
      lil::recording::Record last{};
      const bool readable = readableTail(file, header, count, last);
      auto& info = result.emplace_back();
      infoFrom(header, count, info);
      info.readError = !readable;
      if (readable && count) info.availableMs = last.sampleMs;
    }
    fclose(file);
    if (result.size() >= 128) break;
  }
  closedir(directory); return result;
}
size_t RecordingArchive::read(const uint8_t mac[6], uint64_t session, uint32_t& offset,
    lil::recording::Record* output, size_t capacity, RecordingInfo& info, uint32_t fromMs) {
  info = {};
  if (!mutex_ || !output) return 0;
  Guard guard(mutex_);
  FilesystemGuard filesystem;
  char path[kRecordingPathCapacity]; pathFor(mac, session, path);
  FILE* file = fopen(path, "rb");
  if (!file) {
    if (errno != ENOENT) { info.session = session; info.readError = true; }
    return 0;
  }
  Header header; uint32_t count;
  if (!load(file, header, count) || header.session != session) {
    info.session = session; info.readError = true; fclose(file); return 0;
  }
  lil::recording::Record last{};
  const bool readable = readableTail(file, header, count, last);
  infoFrom(header, count, info);
  if (!readable) { info.readError = true; fclose(file); return 0; }
  if (count) info.availableMs = last.sampleMs;
  if (fromMs != UINT32_MAX) {
    // The last timestamp is already validated. Reuse its buffer for earlier probes.
    uint32_t low = 0, high = count;
    if (count && fromMs > info.availableMs) {
      low = count;
    } else if (count && fromMs) {
      --high;
      while (low < high) {
        const uint32_t middle = low + (high - low) / 2;
        if (readAt(file, header, middle, last) != RowRead::Valid) {
          info.readError = true; fclose(file); return 0;
        }
        if (last.sampleMs < fromMs) low = middle + 1; else high = middle;
      }
    }
    offset = low;
  }
  size_t copied = 0;
  if (offset < count && capacity &&
      fseek(file, sizeof(Header) + size_t(offset)*header.width, SEEK_SET)) {
    info.readError = true; fclose(file); return 0;
  }
  // Read into the end of the caller's batch. Expanding forward is safe:
  // after i rows, (wanted - i) * (sizeof(Record) - width) bytes still
  // separate the next source and destination. Full-width rows stay in place.
  constexpr size_t kBatchBytes = 4096;
  const size_t width = header.width;  // load() validated 32, 64 or 128.
  const size_t batchRows = kBatchBytes >> (width == 32 ? 5 : width == 64 ? 6 : 7);
  const size_t padding = sizeof(lil::recording::Record) - width;
  while (offset < count && copied < capacity) {
    const size_t wanted = std::min(batchRows, std::min(size_t(count - offset), capacity - copied));
    auto* packed = reinterpret_cast<uint8_t*>(output + copied) + wanted * padding;
    const size_t got = fread(packed, width, wanted, file);
    for (size_t i = 0; i < got; ++i) {
      auto& record = output[copied];
      if (padding) {
        auto* bytes = reinterpret_cast<uint8_t*>(&record);
        memmove(bytes, packed + i * width, width);
        memset(bytes + width, 0, padding);
      }
      if (!validRow(header, record)) {
        info.readError = true;
        fclose(file);
        return copied;
      }
      ++copied;
      ++offset;
    }
    if (got < wanted) { info.readError = true; break; }
  }
  fclose(file); return copied;
}
bool RecordingArchive::remove(const uint8_t mac[6], uint64_t session) {
  if (!mutex_) return false;
  Guard guard(mutex_); char path[kRecordingPathCapacity]; pathFor(mac, session, path);
  FilesystemGuard filesystem;
  const bool removed = ::remove(path) == 0;
  if (removed) noteFilesystemMutation();
  return removed;
}
}  // namespace station
