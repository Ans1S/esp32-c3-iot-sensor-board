#include <Arduino.h>
#include "recording_store.h"
#include <cassert>
#include <esp_timer.h>
void testRadioTick() { ++testMillis; }
int main() {
  using Type = lil::protocol::EnvironmentalSensorType;
  using State = lil::recording::State;
  sensor::RecordingStore missing;
  recordingPartitionAvailable = false;
  assert(!missing.begin(Type::kTmp117) && !missing.start());
  recordingPartitionAvailable = true;
  sensor::RecordingStore store; assert(store.begin(Type::kTmp117));
  assert(store.status(0).state == State::Ready && !store.pendingSync());
  lil::protocol::TelemetryPayload payload{}; payload.sensorType = Type::kTmp117;
  payload.temperatureC = 37.125f;
  assert(!store.append(testMillis,payload)); // No implicit recording at boot.
  const uint32_t firstStartedMs = testMillis;
  assert(store.start()); testMillis += 1000; assert(store.append(testMillis,payload));
  const auto first = store.status(0).session;
  lil::recording::Upload upload{}; assert(!store.next(upload)); // Replay only after stop.
  store.stop(); assert(store.pendingSync() && store.next(upload) && upload.totalRecords == 1 && upload.sessionEpochMs == 0);
  const uint32_t frozenDuration = store.status(0).elapsedMs;
  testMillis += 60000;
  assert(store.status(0).elapsedMs == frozenDuration);
  store.stop();
  assert(store.status(0).elapsedMs == frozenDuration);
  // First station contact can arrive after recording has stopped. Do not
  // anchor the beginning using the frozen duration and the later wall clock.
  testMillis += 20;
  store.anchor(1700000060010ULL, frozenDuration, 20);
  assert(store.next(upload) && upload.sessionEpochMs ==
      1700000060010ULL - (testMillis - firstStartedMs - 10));
  // Keep the following reboot fixture's original unknown UTC condition.
  recordingPreferences.erase("epoch");
  sensor::RecordingStore reboot; testMillis = 10;
  assert(reboot.begin(Type::kTmp117) && reboot.status(0).state == State::Pending);
  reboot.anchor(1700000000000ULL,1000,10);
  assert(reboot.next(upload) && upload.sessionEpochMs == 0); // Unknown power-off time stays unknown.
  assert(reboot.start()); assert(reboot.status(0).session != first && reboot.status(0).pending == 0);
  testMillis += 1000; assert(reboot.append(testMillis,payload));
  auto status = reboot.status(0); reboot.anchor(1700000000000ULL,status.elapsedMs,20);
  reboot.stop(); assert(reboot.next(upload) && upload.sessionEpochMs > 0);
  auto wrong = upload.record; wrong.sampleMs++;
  assert(!reboot.acknowledge(wrong) && reboot.status(0).pending == 1);
  assert(reboot.acknowledge(upload.record) && reboot.status(0).state == State::Synced);
  sensor::RecordingStore synced; assert(synced.begin(Type::kTmp117) && synced.status(0).pending == 0);
  assert(synced.start()); testMillis+=1000; assert(synced.append(testMillis,payload));
  testMillis=0; sensor::RecordingStore interrupted;
  assert(interrupted.begin(Type::kTmp117) && !interrupted.recording());
  assert(interrupted.next(upload) && upload.totalRecords == 1 && upload.durationMs >= 1000);
  // A stalled, exceptionally long session must not wrap its 32-bit duration
  // or remain in recording mode after the timestamp format is exhausted.
  assert(interrupted.start()); testMillis += 1000; assert(interrupted.append(testMillis,payload));
  recordingClockExtraMs = uint64_t(UINT32_MAX) + 1000;
  assert(interrupted.status(0).elapsedMs == UINT32_MAX);
  assert(!interrupted.append(uint64_t(testMillis)+recordingClockExtraMs,payload));
  assert(!interrupted.recording() && interrupted.next(upload));
  assert(upload.durationMs == UINT32_MAX && upload.totalRecords == 1);
  recordingClockExtraMs = 0;
  assert(interrupted.start());
  const uint32_t recoveryStarted = testMillis;
  testMillis = recoveryStarted + 100; assert(interrupted.append(testMillis, payload));
  testMillis = recoveryStarted + 200;
  recordingFailReadAfterWrite = true;
  assert(!interrupted.append(testMillis, payload) && interrupted.status(0).state == State::Fault);
  sensor::RecordingStore recoveredWrite;
  assert(recoveredWrite.begin(Type::kTmp117));
  assert(recoveredWrite.next(upload) && upload.totalRecords == 2 && upload.durationMs == 200 &&
         upload.record.sampleMs == 100);
  assert(recoveredWrite.acknowledge(upload.record));
  assert(recoveredWrite.next(upload) && upload.totalRecords == 2 && upload.record.sampleMs == 200);
  recordingFailReadAfterWrite = true;
  assert(!recoveredWrite.acknowledge(upload.record));
  assert(!recoveredWrite.next(upload) && recoveredWrite.status(0).state == State::Synced);
  // Factory reset must clear orphaned flash records so the next boot starts Ready
  // rather than loading pre-reset records into State::Fault.
  assert(recoveredWrite.start());
  testMillis += 1000;
  assert(recoveredWrite.append(testMillis, payload));
  recoveredWrite.stop();
  assert(recoveredWrite.status(0).pending == 1);
  recordingFailNextRead = true;
  assert(!sensor::RecordingStore::clearForReset());
  recordingFailErase = true;
  assert(!sensor::RecordingStore::clearForReset() && !recordingPreferences.empty());
  recordingFailErase = false;
  recordingFailClear = true;
  assert(!sensor::RecordingStore::clearForReset() && !recordingPreferences.empty());
  const auto erased = recordingSectorErases;
  recordingFailClear = false;
  assert(sensor::RecordingStore::clearForReset() && recordingSectorErases == erased);
  assert(std::all_of(recordingFlash.begin(), recordingFlash.end(), [](uint8_t b){return b == 0xff;}));
  recordingFlash[0] = recordingFlash[4096] = 0;
  recordingFailSector = 4096;
  assert(!sensor::RecordingStore::clearForReset() && recordingFlash[0] == 0xff && recordingFlash[4096] == 0);
  recordingFailSector = SIZE_MAX;
  const auto partialErases = recordingSectorErases;
  assert(sensor::RecordingStore::clearForReset() && recordingSectorErases == partialErases + 1);
  recordingPartitionAvailable = false; // Legacy installations may only have recording preferences.
  recordingPreferences["state"] = {1};
  assert(sensor::RecordingStore::clearForReset() && recordingPreferences.empty());
  recordingPartitionAvailable = true;
  sensor::RecordingStore afterReset;
  assert(afterReset.begin(Type::kTmp117));
  assert(afterReset.status(0).state == State::Ready && afterReset.status(0).pending == 0);
  assert(!afterReset.next(upload) && afterReset.status(0).state == State::Ready);
  puts("Recording lifecycle: manual start, stop-only sync, reboot recovery, UTC uncertainty, replacement, reset and ACK reclamation passed");
}
