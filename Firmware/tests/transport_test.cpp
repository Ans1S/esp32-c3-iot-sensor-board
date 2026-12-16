#ifdef NDEBUG
#error "Regression assertions must be enabled"
#endif
#include <assert.h>
#include <functional>
#include <vector>
#include "espnow_transport.h"
#include <esp_wifi.h>
#include "WiFi.h"
#include "protocol_counter.h"

struct Event { uint32_t due; std::function<void()> callback; };
std::vector<Event> events;
std::vector<uint8_t> channels;
std::vector<std::vector<uint8_t>> telemetryFrames;
std::vector<uint32_t> telemetryFrameTimes;
unsigned rejected = 0;
unsigned sends = 0, broadcasts = 0;
int idleStationChannel = 0, enrollingStationChannel = 0;
bool pending = false;
int completionDelay = 2;
int responseDelay = -1;
bool deliverySuccess = true;
unsigned badOtaReplies = 0;
bool wrongOtaSource = false, legacyStation = false;
bool wrongRecordingSequence = false;
bool floodInvalidReplies = false;
size_t lastTelemetrySize = 0;
size_t lastOtaRequestSize = 0;
unsigned droppedTelemetryReplies = 0;
sensor::SensorRuntimeConfig config;

void testRadioTick() {
  ++testMillis;
  for (size_t i = 0; i < events.size();) {
    if (events[i].due <= testMillis) {
      auto event = events[i]; events.erase(events.begin() + i); event.callback();
    } else ++i;
  }
}
esp_err_t esp_wifi_set_channel(uint8_t channel, int) {
  assert(!pending); channels.push_back(channel); return ESP_OK;
}
esp_err_t esp_now_send(const uint8_t* destination, const uint8_t* bytes, size_t length) {
  if (rejected) { --rejected; return ESP_ERR_ESPNOW_NO_MEM; }
  assert(!pending); pending = true; ++sends;
  lil::protocol::PacketHeader wireHeader{};
  memcpy(&wireHeader, bytes, sizeof(wireHeader));
  if (wireHeader.type == lil::protocol::MessageType::kTelemetry) {
    assert(lil::protocol::validatePacket(bytes, length, wireHeader.type, wireHeader.payloadSize));
    telemetryFrames.emplace_back(bytes, bytes + length); telemetryFrameTimes.push_back(testMillis);
    if (destination[0] == 0xff) {
      ++broadcasts;
      for (bool offer : {false, true}) {
        const int channel = offer ? enrollingStationChannel : idleStationChannel;
        if (!channel || channels.empty() || channels.back() != channel) continue;
        events.push_back({testMillis + (offer ? 15U : 4U), [offer, channel, wireHeader] {
          lil::protocol::ConfigResponsePacket packet{};
          auto& p = packet.payload;
          p.stationMac[0] = offer ? 4 : 2; p.requestSequence = wireHeader.sequence;
          p.wifiChannel = channel; p.provisioned = offer; p.sleepIntervalSeconds = 600;
          p.batteryCalibrationFactor = 1; p.txPowerQuarterDbm = 52; p.revision = 1;
          lil::protocol::finalize(packet,lil::protocol::MessageType::kConfigResponse,wireHeader.sequence);
          RxControl control; esp_now_recv_info_t info{p.stationMac,&control};
          testReceiveCallback(&info,reinterpret_cast<const uint8_t*>(&packet),sizeof(packet));
        }});
      }
    }
  }
  if (completionDelay >= 0) {
    events.push_back({testMillis + uint32_t(completionDelay), [] {
      pending = false;
      testSendCallback(nullptr, deliverySuccess ? ESP_NOW_SEND_SUCCESS : ESP_NOW_SEND_FAIL);
    }});
  }
  if (responseDelay >= 0) {
    lil::protocol::PacketHeader header{}; memcpy(&header, bytes, sizeof(header));
    if (header.type == lil::ota::kMessageType) {
      lil::ota::Packet request{};
      assert(lil::ota::decodeRequest(bytes, length, request));
      lastOtaRequestSize = length;
      events.push_back({testMillis + uint32_t(responseDelay), [request] {
        lil::ota::Packet response{};
        response.payload.nonce = request.payload.nonce;
        response.payload.op = lil::ota::Op::Data;
        response.payload.offset = request.payload.offset;
        if (badOtaReplies) { --badOtaReplies; ++response.payload.nonce; }
        lil::protocol::finalize(response, lil::ota::kMessageType, request.header.sequence);
        uint8_t spoofed[6] = {8, 0, 0, 0, 0, 0};
        RxControl control;
        esp_now_recv_info_t info{wrongOtaSource ? spoofed : config.stationMac, &control};
        if (floodInvalidReplies) {
          lil::ota::Packet invalid{};
          for (int i = 0; i < 4; ++i)
            testReceiveCallback(&info, reinterpret_cast<const uint8_t*>(&invalid), sizeof(invalid));
        }
        testReceiveCallback(&info, reinterpret_cast<const uint8_t*>(&response), sizeof(response));
      }});
      return ESP_OK;
    }
    if (header.type == lil::recording::kStatusMessage) {
      lil::recording::StatusPacket request{}; memcpy(&request, bytes, sizeof(request));
      events.push_back({testMillis + uint32_t(responseDelay), [request] {
        lil::recording::AckPacket response{};
        response.payload.session = request.payload.session;
        response.payload.sampleMs = request.payload.elapsedMs;
        response.payload.stationEpochMs = 1700000000000ULL;
        lil::protocol::finalize(response, lil::recording::kAckMessage,
            request.header.sequence - (wrongRecordingSequence ? 1 : 0));
        RxControl control; esp_now_recv_info_t info{config.stationMac, &control};
        testReceiveCallback(&info, reinterpret_cast<const uint8_t*>(&response), sizeof(response));
      }});
      return ESP_OK;
    }
    lil::protocol::TelemetryPacket request{};
    assert(length <= sizeof(request));
    memcpy(&request, bytes, length);
    lastTelemetrySize = length;
    if (droppedTelemetryReplies) { --droppedTelemetryReplies; return ESP_OK; }
    assert(lil::protocol::validatePacket(bytes, length, lil::protocol::MessageType::kTelemetry,
                                         request.header.payloadSize));
    if (legacyStation && length != sizeof(lil::protocol::PacketHeader) + lil::protocol::kLegacyTelemetryPayloadSize)
      return ESP_OK; // 4.0.0 delivers a MAC ACK but ignores an extended packet.
    events.push_back({testMillis + uint32_t(responseDelay), [request] {
      lil::protocol::ConfigResponsePacket response{};
      response.payload.requestSequence = request.header.sequence;
      memcpy(response.payload.stationMac, config.stationMac, 6);
      lil::protocol::finalize(response, lil::protocol::MessageType::kConfigResponse,
                              request.header.sequence);
      RxControl control;
      esp_now_recv_info_t info{config.stationMac, &control};
      if (floodInvalidReplies) {
        lil::protocol::ConfigResponsePacket invalid{};
        for (int i = 0; i < 4; ++i)
          testReceiveCallback(&info, reinterpret_cast<const uint8_t*>(&invalid), sizeof(invalid));
      }
      testReceiveCallback(&info, reinterpret_cast<const uint8_t*>(&response), sizeof(response));
    }});
  }
  return ESP_OK;
}
void reset() {
  idleStationChannel = enrollingStationChannel = 0; broadcasts = 0; rateChanges = 0;
  events.clear(); channels.clear(); sends = 0; pending = false; testMillis = 0;
  testQueueTimedReceives = 0;
  telemetryFrames.clear(); telemetryFrameTimes.clear();
  completionDelay = 2; responseDelay = -1; deliverySuccess = true;
  badOtaReplies = 0; wrongOtaSource = false; legacyStation = false;
  lastTelemetrySize = lastOtaRequestSize = 0;
  config = sensor::SensorRuntimeConfig{};
  config.provisioned = config.stationKnown = true;
  config.stationMac[0] = 2; config.wifiChannel = 6;
  WiFi.shutdowns = 0; droppedTelemetryReplies = 0;
  wrongRecordingSequence = floodInvalidReplies = false;
}
void testEnrollmentRadio() {
  for (unsigned sequence = 0; sequence < 13; ++sequence) {
    for (uint8_t channel = 1; channel <= 13; ++channel) {
      reset();
      config.provisioned = config.stationKnown = false;
      enrollingStationChannel = channel;
      sensor::EspNowTransport radio; assert(radio.begin());
      lil::protocol::TelemetryPacket packet{}; packet.header.sequence = sequence;
      const auto result = radio.exchange(packet,config);
      assert(result.configReceived && result.config.provisioned && result.config.wifiChannel == channel);
      assert(!rateChanges && broadcasts == sends && sends <= 13 && channels.front() == 6);
      bool seen[14]{};
      for (const uint8_t ch : channels) { assert(ch && ch <= 13 && !seen[ch]); seen[ch] = true; }
      radio.end();
    }
  }
  for (unsigned scenario = 0; scenario < 6; ++scenario) {
    reset();
    idleStationChannel = 6; enrollingStationChannel = scenario == 0 ? 6 : 13;
    if (scenario == 3 || scenario == 4) {
      // Both flags may be set in a damaged V6 blob.
      if (scenario == 3) memset(config.stationMac,0,6);
      else { config.stationMac[0] = 0xff; config.wifiChannel = 14; }
      idleStationChannel = 0;
    } else config.provisioned = config.stationKnown = false;
    sensor::EspNowTransport radio; assert(radio.begin());
    lil::protocol::TelemetryPacket packet{}; packet.header.sequence = (scenario == 2 || scenario == 5) ? 3 : 4;
    testTelemetryFinalizations = 0;
    const auto result = radio.exchange(packet,config,false,false,scenario == 5);
    assert(result.configReceived && result.config.provisioned == (scenario != 2));
    assert(testTelemetryFinalizations == 1 && broadcasts == sends && sends <= 13);
    if (scenario == 0) assert(testMillis == 15 && broadcasts == 1);
    if (scenario == 2) assert(broadcasts == 1);
    for (const auto ch : channels) assert(ch >= 1 && ch <= 13);
    radio.end();
  }
  for (bool differentStation : {false,true}) {
    reset(); responseDelay = 4; config.stationMac[0] = differentStation ? 4 : 2;
    sensor::EspNowTransport radio; assert(radio.begin());
    lil::protocol::TelemetryPacket receipt{}; receipt.header.sequence = 87;
    receipt.payload.flags = lil::protocol::kDiscoveryBeacon; receipt.payload.appliedConfigRevision = 12;
    lil::protocol::ConfigResponsePayload owner{}; owner.stationMac[0] = 2; owner.wifiChannel = 6;
    const auto confirm = radio.acknowledgeReset(receipt,owner);
    assert(confirm.configReceived == !differentStation && sends == 1 && broadcasts == 0);
    assert(channels.size() == 1 && channels.front() == 6);
    radio.end();
  }
  puts("Onboarding radio: all 169 channel/rotation combinations, two stations on one or different channels, and corrupt pairing passed");
}

int main() {
  {
    reset();
    sensor::EspNowTransport radio;
    WiFi.failStation = true;
    assert(!radio.begin() && WiFi.getMode() == WIFI_OFF && sends == 0);
    WiFi.failStation = false;
    assert(radio.begin());
    radio.end();
  }
  testEnrollmentRadio();
  {
    reset();
    sensor::EspNowTransport radio;
    const auto queues = testQueueCreates;
    const auto queueBytes = testQueueDataBytes;
    assert(radio.begin());
    assert(testQueueCreates - queues == (FLOW_OPTIMIZED ? 1 : 2));
    assert(testQueueDataBytes - queueBytes == (FLOW_OPTIMIZED ? 224 : 1124));
    lil::protocol::TelemetryPacket telemetry{};
    telemetry.header.sequence = 700;
    telemetry.payload.sensorType = lil::protocol::EnvironmentalSensorType::kBme280;
    testTelemetryFinalizations = testTelemetryCrcBytes = 0;
    assert(!radio.exchangeLpChannel(telemetry, config, 6, true).configReceived);
    const size_t wireBytes = sizeof(lil::protocol::PacketHeader) + lil::protocol::kLegacyTelemetryPayloadSize;
    assert(sends == 1 && testTelemetryFinalizations == (FLOW_OPTIMIZED ? 1 : 2));
    assert(testTelemetryCrcBytes == wireBytes * (FLOW_OPTIMIZED ? 1 : 2));
    printf("Radio one-attempt telemetry: %zu CRC finalizations / %zu bytes, %zu queues / %zu queue data bytes at begin\n",
           testTelemetryFinalizations, testTelemetryCrcBytes, testQueueCreates - queues, testQueueDataBytes - queueBytes);
    radio.end();
  }
  if (FLOW_OPTIMIZED) {
    reset();
    sensor::EspNowTransport radio;
    const auto queues = testQueueCreates;
    testQueueCreateFailAt = queues + 2;
    assert(radio.begin()); // OTA memory pressure cannot disable base telemetry.
    lil::ota::Packet request{}, response{};
    request.payload.nonce = 42; request.payload.op = lil::ota::Op::Read; request.payload.offset = 192;
    lil::protocol::finalize(request, lil::ota::kMessageType, 123);
    assert(!radio.otaExchange(config.stationMac, request, response) && sends == 0);
    testQueueCreateFailAt = 0; responseDelay = 4;
    assert(radio.otaExchange(config.stationMac, request, response) && sends == 1);
    const auto allocated = testQueueCreates;
    assert(radio.otaExchange(config.stationMac, request, response) && testQueueCreates == allocated);
    radio.end();
  }
  for (const auto type : {lil::protocol::EnvironmentalSensorType::kBme280,
                         lil::protocol::EnvironmentalSensorType::kAutoDetect,
                         lil::protocol::EnvironmentalSensorType::kMax30102}) {
    reset(); sensor::EspNowTransport radio;
    lil::protocol::TelemetryPacket original{};
    original.header.sequence = 991; original.payload.sensorType = type;
    if (type == lil::protocol::EnvironmentalSensorType::kAutoDetect)
      original.payload.capabilities = lil::protocol::kMotion;
    original.payload.live.count = 2; original.payload.live.acquisitionAgeMs = 100;
    original.payload.live.estimateAgeMs = UINT16_MAX;
    original.payload.live.optical[0] = {12345, 23456, 65530};
    original.payload.live.optical[1] = {34567, 45678, UINT16_MAX};
    original.payload.live.optical[2].ageMs = 42; // An unused slot is immutable.
    assert(radio.begin());
    assert(!radio.exchangeLpChannel(original, config, 6).configReceived && telemetryFrames.size() == 2);
    for (size_t i = 0; i < telemetryFrames.size(); ++i) {
      auto expected = original;
      const auto addAge = [&](uint16_t age) { return age == UINT16_MAX ? age :
          uint16_t(std::min(uint32_t(65534), uint32_t(age) + telemetryFrameTimes[i])); };
      expected.payload.live.acquisitionAgeMs = addAge(original.payload.live.acquisitionAgeMs);
      expected.payload.live.estimateAgeMs = addAge(original.payload.live.estimateAgeMs);
      for (size_t frame = 0; frame < original.payload.live.count; ++frame)
        expected.payload.live.optical[frame].ageMs = addAge(original.payload.live.optical[frame].ageMs);
      const size_t length = telemetryFrames[i].size();
      lil::protocol::finalizePacket(&expected, length, lil::protocol::MessageType::kTelemetry,
                                  original.header.sequence, length - sizeof(lil::protocol::PacketHeader));
      assert(!memcmp(&expected, telemetryFrames[i].data(), length));
    }
    assert(original.payload.live.acquisitionAgeMs == 100 && original.payload.live.optical[0].ageMs == 65530);
    radio.end();
  }
  puts("Radio wire: exact short, motion-prefix and full packet bytes across retries, saturated/unknown ages and unused slots passed");
  {
    sensor::EspNowTransport radio;
    lil::recording::StatusPacket request{};
    request.payload.session = 123; request.payload.elapsedMs = 1000;
    lil::protocol::finalize(request, lil::recording::kStatusMessage, 91);
    lil::recording::Ack ack{};
    reset(); responseDelay = 4; wrongRecordingSequence = true;
    assert(radio.begin());
    // Identical session/sample/checksum fields can recur in status requests.
    // A delayed ACK from an earlier request must not supply its old UTC anchor.
    assert(!radio.recordingExchange(config, &request, sizeof(request),
        123, 1000, 0, ack));
    assert(sends == 1 && testMillis >= 500);
    radio.end();
    reset();
    const uint32_t nearTickWrap = UINT32_MAX - 250;
    testMillis = nearTickWrap;
    assert(radio.begin());
    assert(!radio.recordingExchange(config, &request, sizeof(request), 123, 1000, 0, ack));
    const uint32_t elapsed = testMillis - nearTickWrap;
    printf("Missing recording ACK across tick rollover: %zu timed queue reads in %u simulated ms\n",
           testQueueTimedReceives, elapsed);
    assert(sends == 1 && elapsed == 500 && testQueueTimedReceives == 1);
    radio.end();
    reset(); responseDelay = 4;
    assert(radio.begin());
    assert(radio.recordingExchange(config, &request, sizeof(request),
        123, 1000, 0, ack) && ack.stationEpochMs == 1700000000000ULL);
    // Finish the MAC callback before shutting down the substitute.
    delay(5); radio.end();

    reset(); responseDelay = 1; completionDelay = 5;
    assert(radio.begin());
    assert(radio.recordingExchange(config, &request, sizeof(request), 123, 1000, 0, ack));
    assert(pending && testMillis == 1);
    lil::protocol::finalize(request, lil::recording::kStatusMessage, 92);
    assert(radio.recordingExchange(config, &request, sizeof(request), 123, 1000, 0, ack));
    assert(sends == 2 && testMillis == 6);
    printf("Recording ACK before MAC completion: next request completed at %u simulated ms\n", testMillis);
    radio.end();

    reset(); responseDelay = 1; completionDelay = -1;
    assert(radio.begin());
    assert(radio.recordingExchange(config, &request, sizeof(request), 123, 1000, 0, ack));
    assert(!radio.recordingExchange(config, &request, sizeof(request), 123, 1000, 0, ack));
    assert(!radio.recordingExchange(config, &request, sizeof(request), 123, 1000, 0, ack));
    assert(sends == 1 && channels.size() == 1 && testMillis == 180);
    radio.end();
  }
  {
    sensor::EspNowTransport radio;
    lil::ota::Packet q{}, r{};
    q.payload.nonce = 42; q.payload.op = lil::ota::Op::Read; q.payload.offset = 192;
    lil::protocol::finalize(q, lil::ota::kMessageType, 123);
    reset(); responseDelay = 4; badOtaReplies = 2;
    assert(radio.begin());
    assert(radio.otaExchange(config.stationMac, q, r) && sends == 3);
    assert(r.payload.offset == 192 && r.payload.nonce == 42 && lastOtaRequestSize == sizeof(q));
    radio.end();
    reset(); responseDelay = 4; badOtaReplies = 1;
    lil::protocol::finalizePacket(&q, lil::ota::kCompactReadPacketSize, lil::ota::kMessageType,
                                  124, lil::ota::kCompactReadPayloadSize);
    assert(radio.begin());
    assert(radio.otaExchange(config.stationMac, q, r) && sends == 2);
    assert(lastOtaRequestSize == lil::ota::kCompactReadPacketSize && r.payload.offset == 192);
    radio.end();
    lil::protocol::finalize(q, lil::ota::kMessageType, 123);
    reset(); responseDelay = 4; floodInvalidReplies = true;
    assert(radio.begin());
    assert(radio.otaExchange(config.stationMac, q, r) && sends == 1);
    radio.end();
    reset(); responseDelay = 4; wrongOtaSource = true;
    assert(radio.begin());
    assert(!radio.otaExchange(config.stationMac, q, r) && sends == 5);
    radio.end();
    reset(); completionDelay = -1;
    assert(radio.begin());
    assert(!radio.otaExchange(config.stationMac, q, r) && sends == 1);
    radio.end();
    reset();
    assert(radio.begin());
    assert(!radio.otaExchange(config.stationMac, q, r) && sends == 5);
    printf("Missing OTA response: %zu timed queue reads in %u simulated ms\n", testQueueTimedReceives, testMillis);
    assert(testMillis == 3500 && testQueueTimedReceives == 5);
    radio.end();
  }
  lil::protocol::TelemetryPacket packet{};
  lil::protocol::finalize(packet, lil::protocol::MessageType::kTelemetry, 17);
  sensor::EspNowTransport transport;
  reset(); responseDelay = 4; config.txPowerQuarterDbm = 44;
  assert(transport.begin());
  for (int i = 0; i < 2; ++i) assert(transport.exchange(packet, config).configReceived);
  assert(rateChanges == 1 && lastRate == WIFI_PHY_RATE_6M);
  testPeerExists = false;
  assert(transport.exchange(packet, config).configReceived);
  testPeerExists = true;
  assert(rateChanges == 2 && lastRate == WIFI_PHY_RATE_6M);
  packet.payload.lastStationRssi = -80;
  assert(transport.exchange(packet, config).configReceived);
  assert(rateChanges == 3 && lastRate == WIFI_PHY_RATE_1M_L);
  packet.payload.lastStationRssi = 0;
  transport.end();

  reset(); responseDelay = 4; rejected = 1; config.txPowerQuarterDbm = 44;
  assert(transport.begin());
  assert(transport.exchange(packet, config, false, true).configReceived);
  assert(sends == 1 && testLastTxPower == 44 && testMillis == 9);
  deliverySuccess = false; responseDelay = -1;
  assert(!transport.exchange(packet, config, false, true).delivered);
  deliverySuccess = true; responseDelay = 4;
  assert(transport.exchange(packet, config, false, true, false, 1).configReceived);
  assert(testLastTxPower == 56 && sends == 3);
  assert(transport.exchange(packet, config, false, true).configReceived);
  assert(testLastTxPower == 44 && sends == 4);
  transport.end();

  reset(); responseDelay = 4;
  assert(transport.begin());
  assert(transport.exchange(packet, config).configReceived && sends == 1);
  transport.end(); assert(WiFi.shutdowns == 1);

  reset(); responseDelay = 4; floodInvalidReplies = true;
  assert(transport.begin());
  assert(transport.exchangeLpChannel(packet, config, 6, true).configReceived && sends == 1);
  transport.end();

  reset(); deliverySuccess = false; responseDelay = 25;
  assert(transport.begin());
  assert(transport.exchange(packet, config).configReceived && sends == 1);
  transport.end();

  reset(); deliverySuccess = false;
  assert(transport.begin());
  assert(!transport.exchangeLpChannel(packet, config, 6, true).configReceived);
  printf("Failed unicast callback at 2 ms: %lu simulated ms through application-ACK grace\n",
         static_cast<unsigned long>(testMillis));
  assert(testMillis == 32 && sends == 1);
  transport.end();

  reset(); responseDelay = 1; completionDelay = 5;
  assert(transport.begin());
  assert(transport.exchange(packet, config).configReceived && pending);
  ++packet.header.sequence;
  assert(transport.exchange(packet, config).configReceived && sends == 2);
  assert(telemetryFrameTimes[1] == 5);
  transport.end();

  reset(); testTxPowerSets = 0; responseDelay = 267; // Arrives during the eight-ms retry backoff.
  assert(transport.begin());
  assert(transport.exchange(packet, config).configReceived && sends == 1);
  transport.end();

  assert(testTxPowerSets == 1);
  reset(); completionDelay = -1;
  assert(transport.begin());
  assert(!transport.exchange(packet, config).configReceived && sends == 1);
  assert(!transport.exchangeLpChannel(packet, config, 11, true).configReceived);
  assert(channels.size() == 1 && sends == 1 && testMillis <= 440);
  transport.end();

  reset(); completionDelay = -1; responseDelay = 445;
  assert(transport.begin());
  assert(!transport.exchange(packet, config).configReceived && sends == 1);
  delay(5);
  assert(transport.exchangeLpChannel(packet, config, 11, true).configReceived);
  assert(channels.size() == 1 && sends == 1);
  transport.end();

  reset(); completionDelay = 200; responseDelay = 250;
  assert(transport.begin());
  assert(transport.exchange(packet, config).configReceived && sends == 1);
  transport.end();

  reset(); config.provisioned = config.stationKnown = false;
  assert(transport.begin());
  testTelemetryFinalizations = testTelemetryCrcBytes = 0;
  assert(!transport.exchange(packet, config).configReceived);
  assert(sends == 13 && channels.size() == 13);
  printf("13-channel discovery: %zu CRC finalizations / %zu bytes\n",
         testTelemetryFinalizations, testTelemetryCrcBytes);
  assert(testTelemetryFinalizations == 1);
  for (const auto& frame : telemetryFrames) assert(frame == telemetryFrames.front());
  for (uint8_t channel = 1; channel <= 13; ++channel) {
    assert(std::count(channels.begin(), channels.end(), channel) == 1);
  }
  transport.end();
  reset(); responseDelay = 4; droppedTelemetryReplies = 3;
  assert(transport.begin());
  assert(transport.exchange(packet, config, true).configReceived && sends == 4);
  assert(testMillis < 6000);
  transport.end();
  reset(); responseDelay = 4; droppedTelemetryReplies = 100;
  assert(transport.begin());
  assert(!transport.exchange(packet, config, true).configReceived);
  assert(testMillis < 6500); // A missing application ACK never disables rollback.
  transport.end();

  // Reproduce the old station's exact-size receive gate. Both environmental
  // sensors must receive a configuration ACK, which enables boot confirmation.
  for (auto type : {lil::protocol::EnvironmentalSensorType::kBme280,
                    lil::protocol::EnvironmentalSensorType::kBme680,
                    lil::protocol::EnvironmentalSensorType::kDisabled}) {
    reset(); responseDelay = 4; legacyStation = true;
    packet.payload.sensorType = type;
    lil::protocol::finalize(packet, lil::protocol::MessageType::kTelemetry, 42);
    assert(transport.begin());
    assert(transport.exchange(packet, config).configReceived);
    assert(lastTelemetrySize == sizeof(lil::protocol::PacketHeader) + lil::protocol::kLegacyTelemetryPayloadSize);
    transport.end();
  }
  reset(); responseDelay = 4; legacyStation = true;
  packet.payload.sensorType = lil::protocol::EnvironmentalSensorType::kLsm6dsox;
  packet.payload.capabilities = lil::protocol::kMotion;
  lil::protocol::finalize(packet, lil::protocol::MessageType::kTelemetry, 43);
  assert(transport.begin());
  const auto incompatible = transport.exchange(packet, config);
  assert(incompatible.delivered && !incompatible.configReceived);
  assert(lastTelemetrySize == sizeof(packet));
  transport.end();
  reset(); responseDelay = 4;
  assert(transport.begin());
  assert(transport.exchange(packet, config).configReceived);
  transport.end();
  reset(); responseDelay = 4;
  packet.payload.sensorType = lil::protocol::EnvironmentalSensorType::kMax30102;
  packet.payload.capabilities = lil::protocol::kOptical | lil::protocol::kHeartRate;
  packet.payload.pulse.beatsPerMinute = 72;
  lil::protocol::finalize(packet, lil::protocol::MessageType::kTelemetry, 44);
  assert(transport.begin());
  assert(transport.exchange(packet, config).configReceived);
  assert(lastTelemetrySize == sizeof(packet));
  transport.end();
  reset();
  assert(transport.begin());
  rejectTxPower = true;
  assert(!transport.configureLink(6, 44));
  rejectTxPower = false;
  assert(transport.configureLink(6, 44));
  lil::ota::Packet otaReq{}, otaResp{};
  otaReq.payload.nonce = 99; otaReq.payload.op = lil::ota::Op::Read; otaReq.payload.offset = 0;
  lil::protocol::finalize(otaReq, lil::ota::kMessageType, 200);
  // OTA MAC failure shrinks wait to the 60 ms grace window and escalates TX power to 20 dBm.
  deliverySuccess = false;
  assert(!transport.otaExchange(config.stationMac, otaReq, otaResp) && sends == 5);
  assert(testMillis < 450 && testLastTxPower == 84);
  // OTA MAC failure with an application reply arriving inside the 60 ms grace window succeeds on attempt 0.
  reset(); deliverySuccess = false; responseDelay = 30;
  assert(transport.begin());
  transport.configureLink(6, 44);
  assert(transport.otaExchange(config.stationMac, otaReq, otaResp) && sends == 1);
  transport.end();
  // Recording exchange MAC failure fast-fails (~62 ms) and escalates TX power across retries.
  reset(); deliverySuccess = false; config.txPowerQuarterDbm = 44;
  assert(transport.begin());
  lil::recording::StatusPacket recReq{};
  recReq.payload.session = 555; recReq.payload.elapsedMs = 2000;
  lil::protocol::finalize(recReq, lil::recording::kStatusMessage, 301);
  lil::recording::Ack recAck{};
  assert(!transport.recordingExchange(config, &recReq, sizeof(recReq), 555, 2000, 0, recAck));
  assert(testMillis < 100 && testLastTxPower == 44);
  assert(!transport.recordingExchange(config, &recReq, sizeof(recReq), 555, 2000, 0, recAck));
  assert(testLastTxPower == 56);  // Escalated +3 dBm
  deliverySuccess = true; responseDelay = 4;
  assert(transport.recordingExchange(config, &recReq, sizeof(recReq), 555, 2000, 0, recAck));
  assert(testLastTxPower == 68);  // Escalated +6 dBm before succeeding
  delay(5);
  assert(transport.recordingExchange(config, &recReq, sizeof(recReq), 555, 2000, 0, recAck));
  assert(testLastTxPower == 44);  // Reset back to configured power after success
  delay(5);
  transport.end();
  puts("ESP-NOW timing and V5 environmental/IMU wire compatibility tests passed");
}
