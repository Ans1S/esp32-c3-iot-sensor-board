#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <vector>
#include "recording_protocol.h"

namespace station {
struct RecordingInfo {
  uint64_t session = 0, epochMs = 0;
  uint32_t expected = 0, stored = 0, durationMs = 0;
  lil::protocol::EnvironmentalSensorType type{};
  uint32_t availableMs = 0;
  bool readError = false;
};
class RecordingArchive {
 public:
  bool begin();
  bool append(const uint8_t mac[6], const lil::recording::Upload& upload);
  // Durably append a contiguous batch of compact records with one fsync.
  bool appendBatch(const uint8_t mac[6], const lil::recording::BatchUploadHeader& header,
                   const uint8_t* packedRecords, size_t packedBytes);
  std::vector<RecordingInfo> list(const uint8_t mac[6]);
  // The entire output buffer is scratch space. Only the returned prefix is valid.
  size_t read(const uint8_t mac[6], uint64_t session, uint32_t& offset,
      lil::recording::Record* output, size_t capacity, RecordingInfo& info,
      uint32_t fromMs = UINT32_MAX);
  bool remove(const uint8_t mac[6], uint64_t session);
  size_t freeBytes() const;
 private:
  bool needsArchiveReserve(size_t neededBytes) const;
  size_t freeBytesLocked() const;
  size_t cachedFreeBytesLocked() const;
  SemaphoreHandle_t mutex_ = nullptr;
  mutable size_t cachedFreeBytes_ = 0;
  mutable uint32_t cachedFreeEpoch_ = 0;
  mutable bool cachedFreeValid_ = false;
};
extern RecordingArchive recordingArchive;
}  // namespace station
