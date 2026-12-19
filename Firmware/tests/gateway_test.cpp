#include <cassert>
#include <memory>
#include <vector>

// Drive one event at a time through the production callback and task handler.
#define private public
#include "espnow_gateway.h"
#undef private
#include "ota_service.h"
#include "recording_archive.h"
#include "../station/src/espnow_gateway.cpp"

namespace {
uint8_t source[] = {2, 1, 2, 3, 4, 5};
uint8_t stationMac[] = {2, 6, 7, 8, 9, 10};
uint32_t lastRegistered = 0;
uint32_t notifications = 0;
unsigned sends = 0;
unsigned otaRequests = 0;
unsigned otaWireRequests = 0;
unsigned batchAppends = 0;
bool batchAppendReturn = true;
bool driverBusy = false;
bool failNextSendPeerNotFound = false;
std::vector<uint32_t> persisted;
}

void testRadioTick() { ++testMillis; }
void xTaskNotifyGive(TaskHandle_t) { ++notifications; }
uint32_t ulTaskNotifyTake(bool clear, TickType_t ticks) {
  while (!notifications && ticks--) testRadioTick();
  const uint32_t result = notifications;
  if (clear) notifications = 0;
  return result;
}
esp_err_t esp_now_send(const uint8_t* mac, const uint8_t* bytes, size_t size) {
  assert(!driverBusy && !memcmp(mac, source, 6));
  if (failNextSendPeerNotFound) {
    failNextSendPeerNotFound = false;
    return ESP_ERR_ESPNOW_NOT_FOUND;
  }
  if (size == sizeof(lil::protocol::ConfigResponsePacket)) {
    lil::protocol::ConfigResponsePacket reply;
    memcpy(&reply, bytes, size);
    assert(lil::protocol::validate(reply, size, lil::protocol::MessageType::kConfigResponse));
    assert(reply.payload.requestSequence == lastRegistered);
  }
  ++sends;
  driverBusy = true;
  return ESP_OK;
}

namespace station {
OtaService otaService;
RecordingArchive recordingArchive;
bool RecordingArchive::begin() { return true; }
bool RecordingArchive::append(const uint8_t*, const lil::recording::Upload&) { return false; }
bool RecordingArchive::appendBatch(const uint8_t*, const lil::recording::BatchUploadHeader&, const uint8_t*, size_t) {
  ++batchAppends;
  return batchAppendReturn;
}
bool OtaService::needsHello(const uint8_t*) const { return false; }
bool OtaService::respond(const uint8_t*, const lil::ota::Packet& request, lil::ota::Packet&) {
  assert(request.payload.op == lil::ota::Op::Read && request.payload.offset == 192);
  ++otaRequests;
  return false;
}
size_t OtaService::respondWire(const uint8_t*, const lil::ota::Packet& request,
                               uint8_t* wireOut, size_t wireCap) {
  assert(request.payload.op == lil::ota::Op::Read &&
         request.payload.size == lil::ota::kLargeBlockSize &&
         wireCap >= sizeof(lil::ota::LargePacket));
  ++otaWireRequests;
  memset(wireOut, 0, sizeof(lil::ota::LargePacket));
  return sizeof(lil::ota::LargePacket);
}
bool WifiService::stationConnected() const { return true; }
bool WifiService::networkScanInProgress() const { return false; }
uint8_t WifiService::channel() const { return 6; }
const uint8_t* WifiService::stationMac() const { return ::stationMac; }
SensorRegistry::~SensorRegistry() {}
bool SensorRegistry::contains(const uint8_t* mac) const { return memcmp(mac, source, 6) == 0; }
bool SensorRegistry::provisioned(const uint8_t* mac, uint32_t* generation) const {
  if (generation) *generation = 1;
  return contains(mac);
}
bool SensorRegistry::registerTelemetry(const uint8_t*, uint32_t sequence,
    const lil::protocol::TelemetryPayload&, int8_t, SensorConfig&, int8_t&, bool& duplicate,
    uint32_t& generation) {
  generation = 1;
  duplicate = lastRegistered == sequence;
  lastRegistered = sequence;
  return true;
}
bool SensorRegistry::persistTelemetry(const uint8_t*, uint32_t sequence,
    const lil::protocol::TelemetryPayload&, int8_t, uint32_t generation, uint32_t) {
  assert(generation == 1);
  persisted.push_back(sequence);
  return true;
}
bool SensorRegistry::needsPersistence(const uint8_t*) const { return false; }
bool SensorRegistry::generationMatches(const uint8_t*, uint32_t) const { return true; }
bool SensorRegistry::channelShared(uint32_t) const { return false; }
void SensorRegistry::updateRecording(const uint8_t*, const lil::recording::Status&) {}
void PagedHistory::flushDue() {}
void PagedHistory::flushAll() {}
SemaphoreHandle_t filesystemMutex() { return nullptr; }
bool ThingSpeakService::queue(const SensorConfig&, const lil::protocol::TelemetryPayload&,
    uint32_t, uint32_t, bool, uint32_t) { return true; }
}

int main() {
  station::SensorRegistry registry;
  station::WifiService wifi;
  station::ThingSpeakService cloud;
  station::EspNowGateway gateway;
  assert(gateway.begin(registry, cloud, wifi));
  testPeerExists = false;
  assert(gateway.ensurePeer(source));
  assert(testPeerAdds == 1 && testPeerFetches == 0);
  assert(gateway.ensurePeer(source) && testPeerAdds == 1);
  testPeerFull = true;
  const uint8_t nextPeer[6] = {6};
  assert(gateway.ensurePeer(nextPeer));
  assert(testPeerAdds == 3 && testPeerFetches == 2 && testPeerDeletes == 1);
  testPeerExists = true;
  assert(gateway.ensurePeer(source) && gateway.peerCacheCount_ == 2);
  assert(gateway.ensurePeer(source) && !memcmp(&gateway.peerCache_[0], source, 6));
  assert(gateway.ensurePeer(nextPeer) && !memcmp(&gateway.peerCache_[0], nextPeer, 6));
  assert(testPeerAdds == 3 && gateway.peerCacheCount_ == 2);
  auto receive = [&](uint32_t sequence, size_t length = sizeof(lil::protocol::TelemetryPacket)) {
    lil::protocol::TelemetryPacket packet{};
    packet.payload.sensorType = lil::protocol::EnvironmentalSensorType::kBme280;
    lil::protocol::finalizePacket(&packet, length, lil::protocol::MessageType::kTelemetry,
                                  sequence, length - sizeof(lil::protocol::PacketHeader));
    RxControl control;
    esp_now_recv_info_t info{source, &control};
    testReceiveCallback(&info, reinterpret_cast<const uint8_t*>(&packet), length);
    station::EspNowRxEvent rx{};
    assert(xQueueReceive(gateway.receiveQueue_, &rx, 0));
    gateway.handle(rx);
    station::EspNowPersistenceEvent event{};
    while (xQueueReceive(gateway.persistenceQueue_, &event, 0)) gateway.persist(event);
  };
  receive(1);
  assert(sends == 1 && driverBusy);
  const auto now = millis();
  receive(2);
  assert((persisted == std::vector<uint32_t>{1, 2}));
  assert(sends == 1 && millis() == now && gateway.replyBusyDrops() == 1);
  assert(gateway.receivedPackets() == 2 && gateway.droppedPackets() == 0);
  driverBusy = false;
  testSendCallback(nullptr, ESP_NOW_SEND_FAIL);
  assert(gateway.replyMacFailures() == 1);
  receive(2);
  assert(sends == 2 && persisted.size() == 2);
  printf("Gateway stall: second packet persisted without an additional wait; retry ACK deduplicated\n");

  driverBusy = false;
  testSendCallback(nullptr, ESP_NOW_SEND_SUCCESS);
  RxControl control;
  esp_now_recv_info_t info{source, &control};
  lil::protocol::TelemetryPacket malformed{};
  lil::protocol::finalize(malformed, lil::protocol::MessageType::kTelemetry, 42);
  for (size_t i = 0; i < 64; ++i) {
    auto invalid = malformed;
    const size_t length = i % 4 == 0 ? 1 : sizeof(invalid);
    if (i % 4 == 1) ++invalid.header.magic;
    if (i % 4 == 2) invalid.header.type = lil::protocol::MessageType::kConfigResponse;
    if (i % 4 == 3) --invalid.header.payloadSize;
    testReceiveCallback(&info, reinterpret_cast<const uint8_t*>(&invalid), length);
  }
  printf("Gateway RX after 64 malformed packets: %zu occupied slots, %zu bytes per slot\n",
         gateway.receiveQueue_->data.size(), gateway.receiveQueue_->itemSize);
  assert(gateway.receiveQueue_->data.empty() && gateway.invalidPackets() == 64);
  uint32_t sequence = 2;
  for (size_t payloadSize : {lil::protocol::kLegacyTelemetryPayloadSize,
                            lil::protocol::kMotionTelemetryPayloadSize,
                            lil::protocol::kPrecisionTelemetryPayloadSize,
                            lil::protocol::kTimedTelemetryPayloadSize,
                            sizeof(lil::protocol::TelemetryPayload)}) {
    receive(++sequence, sizeof(lil::protocol::PacketHeader) + payloadSize);
    assert(persisted.back() == sequence);
    driverBusy = false;
    testSendCallback(nullptr, ESP_NOW_SEND_SUCCESS);
  }
  assert(gateway.droppedPackets() == 0);
  auto queueControl = [&](const auto& packet, size_t length) {
    testReceiveCallback(&info, reinterpret_cast<const uint8_t*>(&packet), length);
    station::EspNowRxEvent event{};
    assert(xQueueReceive(gateway.receiveQueue_, &event, 0));
    assert(event.length == length && !memcmp(event.data, &packet, length));
    return event;
  };
  lil::recording::StatusPacket status{};
  lil::protocol::finalize(status, lil::recording::kStatusMessage, 50);
  queueControl(status, sizeof(status));
  lil::recording::UploadPacket upload{};
  lil::protocol::finalize(upload, lil::recording::kRecordMessage, 51);
  queueControl(upload, sizeof(upload));
  lil::ota::Packet ota{};
  ota.payload.op = lil::ota::Op::Read;
  ota.payload.offset = 192;
  lil::protocol::finalize(ota, lil::ota::kMessageType, 52);
  gateway.handle(queueControl(ota, sizeof(ota)));
  const auto compactLength = lil::ota::kCompactReadPacketSize;
  lil::protocol::finalizePacket(&ota, compactLength, lil::ota::kMessageType,
                                53, lil::ota::kCompactReadPayloadSize);
  gateway.handle(queueControl(ota, compactLength));
  assert(otaRequests == 2);
  ota.header.crc32 ^= 1;
  gateway.handle(queueControl(ota, compactLength));
  ota.payload.op = lil::ota::Op::Status;
  lil::protocol::finalizePacket(&ota, compactLength, lil::ota::kMessageType,
                                54, lil::ota::kCompactReadPayloadSize);
  gateway.handle(queueControl(ota, compactLength));
  assert(otaRequests == 2);
  // Header admission alone does not authorize telemetry or update the registry.
  malformed.header.crc32 ^= 1;
  gateway.handle(queueControl(malformed, sizeof(malformed)));
  assert(gateway.invalidPackets() == 65 && lastRegistered == sequence);
  // Large OTA responses reuse one persistent wire buffer and recover from stale peer cache.
  lil::ota::Packet largeOta{};
  largeOta.payload.op = lil::ota::Op::Read;
  largeOta.payload.offset = 0;
  largeOta.payload.size = lil::ota::kLargeBlockSize;
  lil::protocol::finalizePacket(&largeOta, compactLength, lil::ota::kMessageType,
                                55, lil::ota::kCompactReadPayloadSize);
  failNextSendPeerNotFound = true;
  const unsigned sendsBeforeLarge = sends;
  gateway.handle(queueControl(largeOta, compactLength));
  assert(otaWireRequests == 1 && sends == sendsBeforeLarge + 1 && gateway.peerFailures() == 0);
  const uint8_t* firstBuf = gateway.otaWireBuffer_.get();
  assert(firstBuf != nullptr);
  driverBusy = false;
  testSendCallback(nullptr, ESP_NOW_SEND_SUCCESS);
  gateway.handle(queueControl(largeOta, compactLength));
  assert(otaWireRequests == 2 && gateway.otaWireBuffer_.get() == firstBuf);
  driverBusy = false;
  testSendCallback(nullptr, ESP_NOW_SEND_SUCCESS);
  station::EspNowArchiveEvent archive{};
  memcpy(archive.sourceMac, source, sizeof(source));
  archive.sequence = 99;
  lil::protocol::TelemetryPayload sample{};
  sample.sensorType = lil::protocol::EnvironmentalSensorType::kTmp117;
  archive.recording.record = lil::recording::encode(0x12345678abcdef01ULL, 98765, sample);
  gateway.persistArchive(archive);
  assert(gateway.receiveQueue_->data.empty());  // Old generation.
  archive.generation = 1;
  gateway.persistArchive(archive);
  station::EspNowRxEvent reply{};
  assert(xQueueReceive(gateway.receiveQueue_, &reply, 0) && reply.archiveReply);
  lil::recording::AckPacket ack{};
  memcpy(&ack, reply.data, sizeof(ack));
  assert(lil::protocol::validate(ack, reply.length, lil::recording::kAckMessage));
  assert(ack.payload.session == archive.recording.record.session && ack.payload.sampleMs == 98765);
  assert(ack.payload.recordCrc == lil::recording::checksum(archive.recording.record));
  assert(!ack.payload.stored && !ack.payload.stationEpochMs && ack.header.sequence == 99);
  const auto sendsBeforeArchive = sends;
  upload.payload = archive.recording;
  lil::protocol::finalize(upload, lil::recording::kRecordMessage, archive.sequence);
  auto event = queueControl(upload, sizeof(upload));
  event.data[sizeof(upload) - 1] ^= 1;
  gateway.handle(event);
  assert(gateway.archiveQueue_->data.empty());
  gateway.handle(queueControl(upload, sizeof(upload)));
  station::EspNowArchiveEvent queued{};
  assert(xQueueReceive(gateway.archiveQueue_, &queued, 0));
  assert(queued.generation == 1 && queued.sequence == archive.sequence);
  assert(!memcmp(&queued.recording, &archive.recording, sizeof(queued.recording)));
  assert(sends == sendsBeforeArchive);
  reply.generation = 0;
  gateway.handle(reply);
  assert(sends == sendsBeforeArchive);
  reply.generation = 1;
  gateway.handle(reply);
  assert(sends == sendsBeforeArchive + 1);
  driverBusy = false;
  testSendCallback(nullptr, ESP_NOW_SEND_SUCCESS);
  status.payload.type = sample.sensorType;
  status.payload.session = archive.recording.record.session;
  lil::protocol::finalize(status, lil::recording::kStatusMessage, 50);
  gateway.handle(queueControl(status, sizeof(status)));
  assert(sends == sendsBeforeArchive + 2);
  driverBusy = false;
  testSendCallback(nullptr, ESP_NOW_SEND_SUCCESS);
  // End-to-end 4-slot batch recording pipeline: RX pool -> persist pool -> ACK + fault/exhaustion checks.
  {
    using namespace lil::recording;
    constexpr size_t kWidth = size(lil::protocol::EnvironmentalSensorType::kTmp117);
    constexpr uint8_t kCount = 4;
    std::vector<uint8_t> wire(sizeof(lil::protocol::PacketHeader) + sizeof(BatchUploadHeader) + kCount * kWidth);
    BatchUploadHeader bh{};
    bh.totalRecords = 10; bh.durationMs = 5000; bh.sessionEpochMs = 1700000000000ULL;
    bh.type = lil::protocol::EnvironmentalSensorType::kTmp117;
    bh.recordCount = kCount; bh.recordWidth = static_cast<uint16_t>(kWidth);
    memcpy(wire.data() + sizeof(lil::protocol::PacketHeader), &bh, sizeof(bh));
    Record lastRec{};
    for (uint8_t i = 0; i < kCount; ++i) {
      lil::protocol::TelemetryPayload tp{};
      tp.sensorType = lil::protocol::EnvironmentalSensorType::kTmp117;
      tp.temperatureC = 20.0F + float(i);
      const auto rec = encode(0xCAFEBABE12345678ULL, i * 100, tp);
      memcpy(wire.data() + sizeof(lil::protocol::PacketHeader) + sizeof(bh) + i * kWidth, &rec, kWidth);
      lastRec = rec;
    }
    lil::protocol::finalizePacket(wire.data(), wire.size(), kRecordBatchMessage, 777,
                                  wire.size() - sizeof(lil::protocol::PacketHeader));

    // Fill all 4 RX pool slots simultaneously; 5th packet drops cleanly without leaking slots.
    const auto dropsBefore = gateway.droppedPackets();
    for (size_t s = 0; s < 4; ++s) {
      testReceiveCallback(&info, wire.data(), static_cast<int>(wire.size()));
    }
    testReceiveCallback(&info, wire.data(), static_cast<int>(wire.size()));
    assert(gateway.droppedPackets() == dropsBefore + 1);
    for (size_t s = 0; s < 4; ++s) assert(gateway.batchRxBusy_[s].load());

    // Drain 1st batch with corrupted CRC: must release RX slot and not enqueue to archive.
    station::EspNowRxEvent rxBatch{};
    assert(xQueueReceive(gateway.receiveQueue_, &rxBatch, 0) && rxBatch.batchRx);
    gateway.batchRxPool_[rxBatch.batchSlot * station::EspNowGateway::kBatchWireCapacity + wire.size() - 1] ^= 1;
    gateway.handle(rxBatch);
    assert(!gateway.batchRxBusy_[rxBatch.batchSlot].load());
    assert(gateway.archiveQueue_->data.empty());

    // Drain 2nd batch from unprovisioned MAC: must release RX slot cleanly.
    assert(xQueueReceive(gateway.receiveQueue_, &rxBatch, 0) && rxBatch.batchRx);
    rxBatch.sourceMac[5] ^= 0xFF;
    gateway.handle(rxBatch);
    assert(!gateway.batchRxBusy_[rxBatch.batchSlot].load());
    assert(gateway.archiveQueue_->data.empty());

    // Drain 3rd & 4th valid batches simultaneously into persist pool, then persist both -> 2 ACKs!
    for (int b = 0; b < 2; ++b) {
      assert(xQueueReceive(gateway.receiveQueue_, &rxBatch, 0) && rxBatch.batchRx);
      gateway.handle(rxBatch);
      assert(!gateway.batchRxBusy_[rxBatch.batchSlot].load());
    }
    for (int b = 0; b < 2; ++b) {
      station::EspNowArchiveEvent archEv{};
      assert(xQueueReceive(gateway.archiveQueue_, &archEv, 0) && archEv.isBatch);
      assert(gateway.batchPersistBusy_[archEv.batchSlot].load());
      const unsigned appendsBefore = batchAppends;
      gateway.persistArchive(archEv);
      assert(batchAppends == appendsBefore + 1);
      assert(!gateway.batchPersistBusy_[archEv.batchSlot].load());
      station::EspNowRxEvent batchReply{};
      assert(xQueueReceive(gateway.receiveQueue_, &batchReply, 0) && batchReply.archiveReply && !batchReply.batchRx);
      AckPacket ack{};
      memcpy(&ack, batchReply.data, sizeof(ack));
      assert(lil::protocol::validate(ack, batchReply.length, kAckMessage));
      assert(ack.payload.stored == 1 && ack.payload.session == lastRec.session &&
             ack.payload.sampleMs == lastRec.sampleMs && ack.payload.recordCrc == checksum(lastRec));
      const unsigned sendsBefore = sends;
      gateway.handle(batchReply);
      assert(sends == sendsBefore + 1);
      driverBusy = false;
      testSendCallback(nullptr, ESP_NOW_SEND_SUCCESS);
    }
    // Verify ZERO leaked slots across both pools!
    for (size_t s = 0; s < 4; ++s) {
      assert(!gateway.batchRxBusy_[s].load());
      assert(!gateway.batchPersistBusy_[s].load());
    }
    // Negative length passed to receiveCallback must be rejected safely.
    const auto invBefore = gateway.invalidPackets();
    testReceiveCallback(&info, wire.data(), -5);
    assert(gateway.invalidPackets() == invBefore + 1);
  }

  const auto lateReceive = testReceiveCallback;
  const auto lateSend = testSendCallback;
  const auto beforePause = notifications;
  const auto beforeInvalid = gateway.invalidPackets();
  gateway.pauseForReset();
  lateReceive(nullptr, nullptr, 0);
  lateSend(nullptr, ESP_NOW_SEND_SUCCESS);
  assert(notifications == beforePause && gateway.invalidPackets() == beforeInvalid);
  delete[] gateway.batchRxPool_;
  delete[] gateway.batchPersistPool_;
  vQueueDelete(gateway.receiveQueue_);
  vQueueDelete(gateway.persistenceQueue_);
  vQueueDelete(gateway.archiveQueue_);
}
