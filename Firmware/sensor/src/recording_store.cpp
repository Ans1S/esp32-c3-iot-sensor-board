#include "recording_store.h"
#include <Arduino.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <cstring>
#include <memory>
#include <new>

namespace sensor {
using State = lil::recording::State;
bool RecordingFlash::begin() {
  partition_ = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
      static_cast<esp_partition_subtype_t>(0x41), "recordings");
  return partition_ && partition_->size >= 0x160000;
}
bool RecordingFlash::read(size_t offset, void* data, size_t length) {
  return partition_ && esp_partition_read(partition_, offset, data, length) == ESP_OK;
}
bool RecordingFlash::write(size_t offset, const void* data, size_t length) {
  return partition_ && esp_partition_write(partition_, offset, data, length) == ESP_OK;
}
bool RecordingFlash::erase(size_t offset, size_t length) {
  const bool ok = partition_ && esp_partition_erase_range(partition_, offset, length) == ESP_OK;
  delay(1); return ok;
}
bool RecordingStore::begin(lil::protocol::EnvironmentalSensorType type) {
  available_ = sameBoot_ = false;
  type_ = type;
  if (!flash_.begin() || !prefs_.begin("recording", false)) return false;
  session_ = prefs_.getULong64("session", 0); epochMs_ = prefs_.getULong64("epoch", 0);
  if (!journal_.begin(flash_, session_, session_ == 0)) return false;
  available_ = true;
  state_ = static_cast<State>(prefs_.getUChar("state", static_cast<uint8_t>(State::Ready)));
  if (state_ == State::Recording) {
    // A reset ends a session. Only the journal can establish its duration.
    durationMs_ = journal_.lastSampleMs();
    stop();
  } else {
    total_ = prefs_.getUInt("total", 0);
    durationMs_ = prefs_.getUInt("duration", 0);
    if (journal_.pending()) state_ = State::Pending;
    else state_ = session_ && state_ != State::Preparing ? State::Synced : State::Ready;
  }
  if (journal_.fault()) state_ = State::Fault;
  return true;
}
bool RecordingStore::clearForReset() {
  RecordingFlash flash;
  constexpr size_t sectorBytes = lil::recording::Journal::kPageBytes;
  if (!flash.begin() && flash.bytes() != 0) return false;
  if (flash.bytes() % sectorBytes != 0) return false;
  // A legacy layout can lack an archive partition. A damaged journal in a
  // present partition must still be clearable after changing the sensor type.
  // Keep the 1 KiB scan buffer off the task stack, with a 128-byte fallback.
  std::unique_ptr<uint32_t[]> heapWords(new (std::nothrow) uint32_t[256]);
  uint32_t fallbackWords[32];
  uint32_t* const words = heapWords ? heapWords.get() : fallbackWords;
  const size_t chunkWords = heapWords ? 256U : 32U;
  const size_t chunkBytes = chunkWords * sizeof(uint32_t);
  for (size_t sector = 0; sector < flash.bytes(); sector += sectorBytes) {
    for (size_t offset = 0; offset < sectorBytes; offset += chunkBytes) {
      if (!flash.read(sector + offset, words, chunkBytes)) return false;
      bool blank = true;
      for (size_t i = 0; i < chunkWords; ++i) {
        if (words[i] != UINT32_MAX) { blank = false; break; }
      }
      if (blank) continue;
      if (!flash.erase(sector, sectorBytes)) return false;
      break;
    }
  }
  Preferences prefs;
  return prefs.begin("recording", false) && prefs.clear();
}
bool RecordingStore::start() {
  if (!available_) return false;
  // A new explicit press authorizes replacing the previous unsynced session.
  if (prefs_.putUChar("state", static_cast<uint8_t>(State::Preparing)) != 1) {
    state_ = State::Fault; return false;
  }
  const uint64_t session = (uint64_t(esp_random()) << 32) | esp_random();
  session_ = session ? session : 1;
  epochMs_ = total_ = durationMs_ = 0;
  startedMs_ = lil::timing::signedUsToMs(esp_timer_get_time());
  sameBoot_ = true;
  if (prefs_.putULong64("session", session_) != 8 ||
      !journal_.begin(flash_, session_, true) ||
      prefs_.putULong64("epoch", 0) != 8 ||
      prefs_.putUChar("state", static_cast<uint8_t>(State::Recording)) != 1) {
    state_ = State::Fault;
    return false;
  }
  state_ = State::Recording;
  return true;
}
uint32_t RecordingStore::elapsedMs() const {
  if (!sameBoot_ || !recording()) return durationMs_;
  const uint64_t now = lil::timing::signedUsToMs(esp_timer_get_time());
  const uint64_t elapsed = now >= startedMs_ ? now - startedMs_ : 0;
  return static_cast<uint32_t>(min(uint64_t(UINT32_MAX), elapsed));
}
void RecordingStore::stop(bool full) {
  if (!available_ || !recording()) return;
  durationMs_ = elapsedMs();
  total_ = journal_.pending();
  state_ = full ? State::Full : total_ ? State::Pending : State::Ready;
  if (prefs_.putUInt("duration", durationMs_) != 4 || prefs_.putUInt("total", total_) != 4 ||
      prefs_.putUChar("state", static_cast<uint8_t>(state_)) != 1) state_ = State::Fault;
}
bool RecordingStore::append(uint64_t capturedMs, const lil::protocol::TelemetryPayload& payload) {
  if (!recording()) return false;
  if (capturedMs < startedMs_ || capturedMs - startedMs_ > UINT32_MAX) {
    // Stop and preserve the committed prefix when the timestamp cannot be
    // represented in the recording format; never wrap and keep recording.
    stop(); return false;
  }
  const auto record = lil::recording::encode(session_, capturedMs - startedMs_, payload);
  if (journal_.append(record)) return true;
  if (journal_.fault()) {
    // The final write may already be durable. Keep the persistent state as
    // Recording so startup derives the final count and duration from flash.
    durationMs_ = journal_.lastSampleMs();
    state_ = State::Fault;
  } else {
    stop(true);
  }
  return false;
}
bool RecordingStore::next(lil::recording::Upload& upload) {
  if (recording() || !available_ || state_ == State::Fault) return false;
  if (!journal_.peek(upload.record)) {
    if (journal_.fault()) { state_ = State::Fault; return false; }
    // A deferred ACK readback can retire the last record during peek().
    if (!journal_.pending() && (state_ == State::Pending || state_ == State::Full)) markSynced();
    return false;
  }
  if (std::memcmp(&upload.record.session, &session_, sizeof(session_)) != 0) {
    state_ = State::Fault;
    return false;
  }
  upload.sessionEpochMs = epochMs_;
  upload.totalRecords = total_;
  upload.durationMs = durationMs_;
  return true;
}
bool RecordingStore::acknowledge(const lil::recording::Record& record) {
  if (!journal_.acknowledge(record)) {
    if (journal_.fault()) state_ = State::Fault;
    return false;
  }
  return journal_.pending() || markSynced();
}
bool RecordingStore::nextBatch(lil::recording::BatchUploadHeader& header,
                               uint8_t* packedOut, size_t maxBytes,
                               uint64_t& outSession, uint32_t& outLastSampleMs,
                               uint32_t& outLastCrc) {
  if (recording() || !available_ || state_ == State::Fault) return false;
  lil::protocol::EnvironmentalSensorType type{};
  uint8_t count = 0;
  uint16_t width = 0;
  if (!journal_.peekBatch(packedOut, maxBytes, type, count, width,
                          outSession, outLastSampleMs, outLastCrc)) {
    if (journal_.fault()) { state_ = State::Fault; return false; }
    if (!journal_.pending() && (state_ == State::Pending || state_ == State::Full)) markSynced();
    return false;
  }
  if (outSession != session_) {
    state_ = State::Fault;
    return false;
  }
  header.sessionEpochMs = epochMs_;
  header.totalRecords = total_;
  header.durationMs = durationMs_;
  header.type = type;
  header.recordCount = count;
  header.recordWidth = width;
  return true;
}
bool RecordingStore::acknowledgeBatch(uint8_t count) {
  if (!journal_.acknowledgeBatch(count)) {
    if (journal_.fault()) state_ = State::Fault;
    return false;
  }
  return journal_.pending() || markSynced();
}
bool RecordingStore::markSynced() {
  state_ = State::Synced;
  if (prefs_.putUChar("state", static_cast<uint8_t>(state_)) != 1) { state_ = State::Fault; return false; }
  return true; // ACK bits make pages reusable without an immediate erase.
}
void RecordingStore::anchor(uint64_t stationEpochMs, uint32_t elapsedAtRequestMs, uint32_t roundTripMs) {
  if (!sameBoot_ || epochMs_ || stationEpochMs < 1577836800000ULL || roundTripMs > 500) return;
  uint64_t elapsedAtRequest = elapsedAtRequestMs;
  if (!recording()) {
    // The public duration freezes at stop. UTC anchoring still needs the time
    // since start when the request was sent, including a delayed station return.
    const uint64_t now = lil::timing::signedUsToMs(esp_timer_get_time());
    if (now < startedMs_ + roundTripMs) return;
    elapsedAtRequest = now - startedMs_ - roundTripMs;
  }
  const uint64_t elapsed = elapsedAtRequest + roundTripMs / 2;
  if (stationEpochMs <= elapsed) return;
  const uint64_t epoch = stationEpochMs - elapsed;
  if (prefs_.putULong64("epoch", epoch) == 8) epochMs_ = epoch;
}
lil::recording::Status RecordingStore::status(uint32_t dropped) const {
  lil::recording::Status status{};
  status.session = session_; status.state = state_; status.type = type_;
  status.pending = journal_.pending(); status.capacity = journal_.capacity(type_); status.dropped = dropped;
  status.elapsedMs = elapsedMs();
  return status;
}
}  // namespace sensor
