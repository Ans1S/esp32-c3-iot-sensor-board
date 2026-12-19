#include "recording_journal.h"
#include "recording_button.h"
#include <cassert>
#include <cstdio>
#include <vector>
#include <algorithm>

struct MemoryFlash : lil::recording::Flash {
  std::vector<uint8_t> data;
  int writeBudget = -1;
  size_t reads = 0;
  size_t failReadAt = SIZE_MAX;
  unsigned failReadsAfterWrite = 0, failedReadsRemaining = 0;
  explicit MemoryFlash(size_t bytes) : data(bytes, 0xff) {}
  size_t bytes() const override { return data.size(); }
  bool read(size_t offset, void* out, size_t length) override {
    ++reads;
    if (failedReadsRemaining) { --failedReadsRemaining; return false; }
    if (offset + length > data.size() || (failReadAt >= offset && failReadAt - offset < length)) return false;
    memcpy(out, data.data() + offset, length); return true;
  }
  bool write(size_t offset, const void* input, size_t length) override {
    if (offset + length > data.size()) return false;
    const auto* source = static_cast<const uint8_t*>(input);
    for (size_t i = 0; i < length; ++i) {
      if (writeBudget == 0) return false;
      if (writeBudget > 0) --writeBudget;
      assert((data[offset+i] & source[i]) == source[i]);
      data[offset+i] &= source[i];
    }
    failedReadsRemaining = failReadsAfterWrite;
    failReadsAfterWrite = 0;
    return true;
  }
  bool erase(size_t offset, size_t length) override {
    assert(offset % 4096 == 0 && length % 4096 == 0);
    std::fill(data.begin() + offset, data.begin() + offset + length, 0xff); return true;
  }
};
int main() {
  using namespace lil;
  {
    protocol::TelemetryPayload payload{};
    payload.sensorType = protocol::EnvironmentalSensorType::kLsm6dsox;
    payload.live.flags = protocol::kMotionFeedbackPresent;
    payload.motion.accelerationG[2] = 1.012345F;
    payload.motion.sampleCount = 65535; payload.motion.fifoOverrun = 1;
    payload.motionFeedback = {65535,65535};
    const auto record = recording::encode(42,1800000,payload);
    assert(recording::valid(record) && recording::size(record.type) == 64);
    const auto decoded = recording::decode(record);
    assert(decoded.motionFeedback.steps == 65535 && decoded.motionFeedback.activeSeconds == 65535);
    assert(decoded.motion.sampleCount == 65535 && decoded.motion.fifoOverrun == 1);
    assert(decoded.motion.accelerationG[2] == payload.motion.accelerationG[2]);
  }
  // The ACK path still re-reads and validates the oldest record before writing
  // the durable bitmap, without locating the same slot a second time.
  {
    protocol::TelemetryPayload sample{}; sample.sensorType = protocol::EnvironmentalSensorType::kTmp117;
    MemoryFlash flash(4096); recording::Journal journal; assert(journal.begin(flash));
    auto record=recording::encode(9,123,sample); assert(journal.append(record));
    recording::Record pending{};
    memset(pending.values.bytes, 0xa5, sizeof(pending.values.bytes));
    assert(journal.peek(pending));
    assert(!memcmp(&record, &pending, sizeof(record)));
    auto altered = pending;
    altered.flags ^= 1;
    assert(!journal.acknowledge(altered) && journal.pending() == 1);
    const size_t before=flash.reads;
    assert(journal.acknowledge(pending));
    printf("Healthy archive ACK: %zu flash reads\n", flash.reads - before);
    assert(flash.reads-before == 3); // header, record and bitmap readback
  }
  {
    protocol::TelemetryPayload sample{}; sample.sensorType = protocol::EnvironmentalSensorType::kTmp117;
    MemoryFlash flash(8192); recording::Journal journal; assert(journal.begin(flash));
    assert(journal.append(recording::encode(7, 100, sample)));
    assert(journal.append(recording::encode(7, 200, sample)));
    recording::Record oldest{};
    assert(journal.peek(oldest) && oldest.sampleMs == 100);
    flash.failReadsAfterWrite = 2;
    assert(!journal.acknowledge(oldest));
    assert(!journal.peek(oldest) && journal.pending() == 2);
    assert(journal.peek(oldest) && oldest.sampleMs == 200 && journal.pending() == 1);
    flash.writeBudget = 0;
    assert(!journal.acknowledge(oldest) && journal.pending() == 1);
    flash.writeBudget = -1;
    assert(journal.peek(oldest) && oldest.sampleMs == 200);
    assert(journal.acknowledge(oldest) && journal.pending() == 0 && !journal.fault());
  }
  recording::Button button;
  button.begin(true, 0); // A held boot strap is not a recording request.
  assert(!button.poll(true, 100));
  assert(!button.poll(false, 110)); assert(!button.poll(false, 150));
  assert(!button.poll(true, 160)); assert(!button.poll(false, 165));
  assert(!button.poll(true, 170)); assert(!button.poll(true, 204));
  assert(button.poll(true, 205)); assert(!button.poll(true, 5000));
  button.begin(false, UINT32_MAX-20);
  assert(!button.poll(true, UINT32_MAX-10)); assert(button.poll(true, 30));
  assert(timing::imuRecordingIntervalMs(299999) == 50 && timing::imuRecordingIntervalMs(300000) == 100);
  for (auto type : {protocol::EnvironmentalSensorType::kLsm6dsox,
                    protocol::EnvironmentalSensorType::kTmp117,
                    protocol::EnvironmentalSensorType::kMax30102}) {
    protocol::TelemetryPayload payload{}; payload.sensorType = type;
    payload.temperatureC = 37.0078125f;
    payload.motion.accelerationG[2] = .987654f;
    payload.motion.sampleCount = 11;
    payload.live.count = 8; payload.live.optical[7] = {262143,123456,299};
    const auto record = recording::encode(0x123456789ULL,100,payload);
    assert(recording::valid(record));
    const auto decoded = recording::decode(record);
    if (type == protocol::EnvironmentalSensorType::kLsm6dsox)
      assert(decoded.motion.accelerationG[2] == payload.motion.accelerationG[2]);
    if (type == protocol::EnvironmentalSensorType::kTmp117)
      assert(decoded.temperatureC == payload.temperatureC);
    if (type == protocol::EnvironmentalSensorType::kMax30102)
      assert(decoded.live.optical[7].red == 262143 && decoded.live.optical[7].ageMs == 299);
    MemoryFlash flash(8192); recording::Journal journal;
    assert(journal.begin(flash));
    const auto count = journal.capacity(type);
    for (size_t i = 0; i < count; ++i) assert(journal.append(recording::encode(1,i,payload)));
    assert(!journal.append(record)); // Full never overwrites unacknowledged records.
    assert(journal.pending() == count);
    const size_t readsBeforeReboot = flash.reads;
    recording::Journal reboot; assert(reboot.begin(flash) && reboot.pending() == count);
    const size_t recoveryReads = flash.reads - readsBeforeReboot;
    assert(recoveryReads == 18); // Two headers and eight <=512-byte reads per page.
    printf("Journal recovery: %zu flash reads for %zu-byte rows across two full pages\n",
           recoveryReads, recording::size(type));
    // Failure in the second batch fails recovery instead of accepting a prefix.
    flash.failReadAt = 64 + 512;
    recording::Journal unreadable; assert(!unreadable.begin(flash));
    // The final batch can contain a partial set of slots.
    flash.failReadAt = 64 + (count / 2 - 1) * recording::size(type);
    recording::Journal unreadableTail; assert(!unreadableTail.begin(flash));
    flash.failReadAt = SIZE_MAX;
    for (size_t i = 0; i < count; ++i) {
      recording::Record next{}; assert(reboot.peek(next) && next.sampleMs == i);
      assert(!reboot.acknowledge(record)); // Wrong session / record is not an ACK.
      assert(reboot.acknowledge(next));
    }
    assert(reboot.pending() == 0 && reboot.append(record));
    recording::Journal afterAck; assert(afterAck.begin(flash) && afterAck.pending() == 1);
  }
  // Switching widths and reopening must invalidate the last append page.
  {
    MemoryFlash flash(3 * 4096);
    recording::Journal journal;
    assert(journal.begin(flash));
    protocol::TelemetryPayload sample{};
    for (unsigned i = 0; i < 30; ++i) {
      sample.sensorType = i % 2 ? protocol::EnvironmentalSensorType::kTmp117
                                : protocol::EnvironmentalSensorType::kMax30102;
      assert(journal.append(recording::encode(1, i, sample)));
    }
    assert(journal.begin(flash) && journal.pending() == 30);
    assert(journal.append(recording::encode(1, 30, sample)));
    assert(journal.begin(flash) && journal.pending() == 31 && journal.lastSampleMs() == 30);
  }
  // Corrupt committed data inside a batch must block replay at that slot.
  {
    protocol::TelemetryPayload sample{}; sample.sensorType = protocol::EnvironmentalSensorType::kLsm6dsox;
    MemoryFlash flash(4096); recording::Journal original; assert(original.begin(flash));
    for (uint32_t i = 0; i < 10; ++i) assert(original.append(recording::encode(7, i, sample)));
    flash.data[64 + 4 * recording::size(sample.sensorType)] ^= 1;
    recording::Journal reboot; assert(reboot.begin(flash) && reboot.fault() && reboot.pending() == 10);
    recording::Record next{};
    for (uint32_t i = 0; i < 4; ++i) {
      assert(reboot.peek(next) && next.sampleMs == i && reboot.acknowledge(next));
    }
    assert(!reboot.peek(next) && reboot.pending() == 6);
  }
  // Every possible interruption during a record write and its commit bitmap.
  protocol::TelemetryPayload payload{}; payload.sensorType = protocol::EnvironmentalSensorType::kLsm6dsox;
  for (int cut = 0; cut <= 68; ++cut) {
    MemoryFlash flash(8192); recording::Journal journal; assert(journal.begin(flash));
    assert(journal.append(recording::encode(1,1,payload)));
    flash.writeBudget = cut;
    journal.append(recording::encode(1,2,payload));
    flash.writeBudget = -1;
    recording::Journal reboot; assert(reboot.begin(flash));
    recording::Record record{}; assert(reboot.peek(record) && record.sampleMs == 1);
    assert(reboot.acknowledge(record));
    if (reboot.peek(record)) assert(record.sampleMs == 2 && recording::valid(record));
  }
  MemoryFlash capacityFlash(0x160000); recording::Journal capacity; assert(capacity.begin(capacityFlash));
  const size_t adaptiveMotionRecords = 300000 / timing::kImuShortSessionMs + 1500000 / timing::kImuReportMs;
  assert(adaptiveMotionRecords == 21000);
  assert(capacity.capacity(protocol::EnvironmentalSensorType::kLsm6dsox) >= adaptiveMotionRecords);
  assert(capacity.capacity(protocol::EnvironmentalSensorType::kMax30102) >= 9000);
  // Explicit new-session replacement makes old pages reusable, without erase
  // stalls or reappearing old data after reboot.
  MemoryFlash replacementFlash(8192); recording::Journal replacement;
  assert(replacement.begin(replacementFlash));
  assert(replacement.append(recording::encode(1,100,payload)));
  assert(replacement.replaceSession(2) && replacement.pending() == 0);
  assert(replacement.append(recording::encode(2,50,payload)));
  recording::Journal recovered; assert(recovered.begin(replacementFlash,2) && recovered.pending() == 1);
  recording::Record remaining; assert(recovered.peek(remaining) && remaining.session == 2);

  // Batch peek/ACK: all 3 record widths, 32-bit bitmap word boundary (slots 28..35),
  // state guards (no peek, oversized count, double ACK, append invalidation),
  // corrupt mid-batch record isolation, and flash write/readback faults.
  for (auto type : {protocol::EnvironmentalSensorType::kTmp117,
                    protocol::EnvironmentalSensorType::kLsm6dsox,
                    protocol::EnvironmentalSensorType::kMax30102}) {
    const size_t width = recording::size(type);
    MemoryFlash bflash(2 * 4096);
    recording::Journal bj;
    assert(bj.begin(bflash));
    protocol::TelemetryPayload bp{};
    bp.sensorType = type;
    bp.temperatureC = 22.5F;
    bp.motion.accelerationG[0] = 0.5F;
    bp.live.count = 8;
    bp.live.optical[0] = {100000, 90000, 10};
    // Fill slightly more than 1 page (e.g. 40 records for 32/64B to cross slot 31->32 word boundary,
    // and 40 records for 128B to span across page 0 -> page 1).
    const size_t total = 40;
    for (size_t i = 0; i < total; ++i) {
      assert(bj.append(recording::encode(55, static_cast<uint32_t>(i * 10), bp)));
    }
    assert(bj.pending() == total);

    // State guard: acknowledgeBatch BEFORE peekBatch must fail without changing pending().
    assert(!bj.acknowledgeBatch(1) && bj.pending() == total);
    assert(!bj.acknowledgeBatch(0) && bj.pending() == total);

    uint8_t packed[recording::kMaxBatchPayloadBytes]{};
    protocol::EnvironmentalSensorType outType{};
    uint8_t outCount = 0;
    uint16_t outWidth = 0;
    uint64_t outSession = 0;
    uint32_t outLastMs = 0, outLastCrc = 0;

    // Drain in variable batch sizes (including crossing slot 31 -> 32 in one batch!).
    size_t drained = 0;
    while (drained < total) {
      // Request at most 6 records on first few steps so one batch straddles slots 30..35.
      const size_t cap = std::min(sizeof(packed), size_t(6) * width);
      assert(bj.peekBatch(packed, cap, outType, outCount, outWidth, outSession, outLastMs, outLastCrc));
      assert(outType == type && outWidth == width && outSession == 55);
      assert(outCount >= 1 && outCount <= 6);
      assert(outLastMs == static_cast<uint32_t>((drained + outCount - 1) * 10));
      // Verify every packed record matches expected sampleMs and checksum.
      for (uint8_t r = 0; r < outCount; ++r) {
        const uint8_t* ptr = packed + size_t(r) * width;
        assert(recording::validRecordBytes(ptr, width));
        recording::Record rec{};
        memcpy(&rec, ptr, width);
        assert(rec.sampleMs == static_cast<uint32_t>((drained + r) * 10));
        if (r + 1 == outCount) assert(recording::checksum(rec) == outLastCrc);
      }
      // Oversized count > peekBatchCount_ MUST be rejected safely!
      assert(!bj.acknowledgeBatch(static_cast<uint8_t>(outCount + 1)));
      assert(bj.pending() == total - drained);
      // Exact count succeeds!
      assert(bj.acknowledgeBatch(outCount));
      drained += outCount;
      assert(bj.pending() == total - drained);
      // Immediate double acknowledgeBatch without a fresh peekBatch MUST fail!
      assert(!bj.acknowledgeBatch(1) && bj.pending() == total - drained);
    }
    assert(bj.pending() == 0);
    // Reopen from flash -> must see 0 pending!
    recording::Journal breboot;
    assert(breboot.begin(bflash) && breboot.pending() == 0 && !breboot.fault());

    // append() between peekBatch() and acknowledgeBatch() must invalidate peekBatch state.
    assert(breboot.append(recording::encode(55, 1000, bp)));
    assert(breboot.peekBatch(packed, sizeof(packed), outType, outCount, outWidth,
                             outSession, outLastMs, outLastCrc));
    assert(outCount == 1);
    assert(breboot.append(recording::encode(55, 1010, bp)));
    assert(!breboot.acknowledgeBatch(1) && breboot.pending() == 2);

    // Flash write fault during acknowledgeBatch leaves pending intact, then recovers.
    assert(breboot.peekBatch(packed, sizeof(packed), outType, outCount, outWidth,
                             outSession, outLastMs, outLastCrc));
    assert(outCount == 2);
    bflash.writeBudget = 0;
    assert(!breboot.acknowledgeBatch(2) && breboot.pending() == 2);
    bflash.writeBudget = -1;
    assert(breboot.peekBatch(packed, sizeof(packed), outType, outCount, outWidth,
                             outSession, outLastMs, outLastCrc));
    assert(outCount == 2 && breboot.acknowledgeBatch(2) && breboot.pending() == 0);
  }

  // Corrupt committed record mid-batch stops peekBatch cleanly before the corrupt slot.
  {
    MemoryFlash cflash(4096);
    recording::Journal cj;
    assert(cj.begin(cflash));
    protocol::TelemetryPayload cp{};
    cp.sensorType = protocol::EnvironmentalSensorType::kLsm6dsox;
    for (uint32_t i = 0; i < 8; ++i) assert(cj.append(recording::encode(88, i * 20, cp)));
    // Flip a bit in slot 3.
    cflash.data[64 + 3 * recording::size(cp.sensorType)] ^= 0x04;
    uint8_t packed[recording::kMaxBatchPayloadBytes]{};
    protocol::EnvironmentalSensorType outType{};
    uint8_t outCount = 0; uint16_t outWidth = 0; uint64_t outSession = 0;
    uint32_t outLastMs = 0, outLastCrc = 0;
    assert(cj.peekBatch(packed, sizeof(packed), outType, outCount, outWidth,
                        outSession, outLastMs, outLastCrc));
    assert(outCount == 3 && outLastMs == 40);
    assert(cj.acknowledgeBatch(3) && cj.pending() == 5);
    // Next peekBatch hits slot 3 directly -> fails and sets fault!
    assert(!cj.peekBatch(packed, sizeof(packed), outType, outCount, outWidth,
                         outSession, outLastMs, outLastCrc));
    assert(cj.fault() && cj.pending() == 5);
  }
  puts("Recording codec/journal: exact values, batch peek/ACK, 30-minute capacity, reboot, torn writes, ACK identity and full retention passed");
}
