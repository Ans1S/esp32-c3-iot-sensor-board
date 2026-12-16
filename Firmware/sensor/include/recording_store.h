#pragma once
#include <Preferences.h>
#include <esp_partition.h>
#include "recording_journal.h"

namespace sensor {
class RecordingFlash : public lil::recording::Flash {
 public:
  bool begin();
  size_t bytes() const override { return partition_ ? partition_->size : 0; }
  bool read(size_t offset, void* data, size_t length) override;
  bool write(size_t offset, const void* data, size_t length) override;
  bool erase(size_t offset, size_t length) override;
 private:
  const esp_partition_t* partition_ = nullptr;
};
class RecordingStore {
 public:
  bool begin(lil::protocol::EnvironmentalSensorType type);
  bool start();
  void stop(bool full = false);
  // Call after stopping acquisition. Reopen the store before further use.
  static bool clearForReset();
  bool append(uint64_t capturedMs, const lil::protocol::TelemetryPayload& payload);
  bool next(lil::recording::Upload& upload);
  bool acknowledge(const lil::recording::Record& record);
  bool nextBatch(lil::recording::BatchUploadHeader& header, uint8_t* packedOut,
                 size_t maxBytes, uint64_t& outSession,
                 uint32_t& outLastSampleMs, uint32_t& outLastCrc);
  bool acknowledgeBatch(uint8_t count);
  void anchor(uint64_t stationEpochMs, uint32_t elapsedAtRequestMs, uint32_t roundTripMs);
  lil::recording::Status status(uint32_t dropped) const;
  bool pendingSync() const { return state_ != lil::recording::State::Fault && journal_.pending() > 0; }
  bool recording() const { return state_ == lil::recording::State::Recording; }
  bool available() const { return available_; }
 private:
  uint32_t elapsedMs() const;
  bool markSynced();
  RecordingFlash flash_;
  lil::recording::Journal journal_;
  Preferences prefs_;
  lil::protocol::EnvironmentalSensorType type_{};
  lil::recording::State state_ = lil::recording::State::Unavailable;
  uint64_t session_ = 0, startedMs_ = 0, epochMs_ = 0;
  uint32_t total_ = 0, durationMs_ = 0;
  bool available_ = false, sameBoot_ = false;
};
}  // namespace sensor
