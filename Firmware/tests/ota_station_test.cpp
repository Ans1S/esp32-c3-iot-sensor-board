#ifdef NDEBUG
#error "Regression assertions must be enabled"
#endif
#include "ota_service.h"
#include "identity_text.h"
#include "protocol_counter.h"
#include <mbedtls/sha256.h>
#include <cassert>
#include <cstdlib>
#include <new>
#include <vector>

bool failCacheAllocation = false, failVerifyAllocation = false, signatureAccepted = true;
size_t cacheAllocations = 0, signatureChecks = 0;
void* operator new[](size_t size, const std::nothrow_t&) noexcept {
  if (size == 8192 && failVerifyAllocation) return nullptr;
  if (size == 8 * lil::ota::kBlockSize) {
    ++cacheAllocations;
    if (failCacheAllocation) return nullptr;
  }
  return std::malloc(size);
}
void operator delete[](void* pointer) noexcept { std::free(pointer); }
void testRadioTick() { ++testMillis; }
bool lil::ota::verifyManifest(const Manifest& manifest) {
  ++signatureChecks; return signatureAccepted && validManifest(manifest);
}
namespace {
const uint8_t mac[6] = {2, 3, 4, 5, 6, 7};
using namespace lil::ota;
Packet hello(uint32_t nonce) {
  Packet request{}; request.header.sequence = 10;
  request.payload.nonce = nonce; request.payload.op = Op::Hello;
  Identity identity{}; identity.release = kRelease; identity.pcb = 4;
  identity.protocol = lil::protocol::kVersion; strcpy(identity.version, kVersion);
  request.payload.size = sizeof(identity); memcpy(request.payload.data, &identity, sizeof(identity));
  return request;
}
Packet send(station::OtaService& service, Packet request, bool success = true, bool compact = false) {
  const size_t length = compact ? kCompactReadPacketSize : sizeof(request);
  lil::protocol::finalizePacket(&request, length, kMessageType, request.header.sequence,
                                length - sizeof(lil::protocol::PacketHeader));
  Packet decoded{};
  assert(decodeRequest(reinterpret_cast<const uint8_t*>(&request), length, decoded));
  Packet response; memset(&response, 0xA5, sizeof(response));
  assert(service.respond(mac, decoded, response) == success);
  if (success) {
    assert(lil::protocol::validate(response, sizeof(response), kMessageType));
    assert(response.payload.state == State::Waiting && response.payload.size <= kBlockSize);
    for (size_t i = response.payload.size; i < kBlockSize; ++i) assert(!response.payload.data[i]);
  }
  return response;
}
void stage(station::OtaService& service, const std::vector<uint8_t>& image, uint32_t release,
           bool expected = true, bool damagePayload = false) {
  Manifest manifest{}; manifest.magic = kPackageMagic; manifest.format = 1;
  manifest.pcb = 4; manifest.protocol = lil::protocol::kVersion;
  manifest.imageSize = image.size(); manifest.release = release;
  manifest.signatureSize = 1; strcpy(manifest.version, "transfer-test");
  mbedtls_sha256_context hash;
  mbedtls_sha256_update(&hash, image.data(), image.size()); mbedtls_sha256_finish(&hash, manifest.sha256);
  std::vector<uint8_t> package(sizeof(manifest) + image.size());
  memcpy(package.data(), &manifest, sizeof(manifest)); memcpy(package.data() + sizeof(manifest), image.data(), image.size());
  if (damagePayload) package.back() ^= 1;
  String error;
  assert(service.startUpload(mac, error));
  for (size_t offset = 0; offset < package.size(); offset += 700)
    assert(service.upload(package.data() + offset, std::min(size_t(700), package.size() - offset)));
  const auto checked = signatureChecks;
  assert(service.finishUpload(error) == expected && signatureChecks > checked);
}
void checkData(const Packet& response, const std::vector<uint8_t>& image, size_t offset) {
  const size_t size = std::min(size_t(kBlockSize), image.size() - offset);
  assert(response.payload.op == Op::Data && response.payload.offset == offset && response.payload.size == size);
  assert(!memcmp(response.payload.data, image.data() + offset, size));
}
}
int main() {
  const uint8_t fingerprint[32] = {0, 1, 0x7f, 0x80, 0x90, 0xab, 0xcd, 0xff, 0xee};
  char prefix[17];
  station::formatBuildPrefix(fingerprint, prefix);
  assert(!strcmp(prefix, "00017f8090abcdff"));
  using namespace lil::ota;
  stationOtaPreferences.clear();
  station::OtaService service;
  assert(service.begin());
  failNextOtaPreferenceWrite = true;
  send(service, hello(91), false);
  send(service, hello(91));
  JsonDocument snapshot;
  service.json(snapshot.to<JsonObject>());
  const auto node = snapshot["nodes"][0];
  assert(node["version"].as<JsonString>().size() == strlen(kVersion));
  assert(node["version"] == kVersion && node["release"] == kRelease);
  String error;
  assert(service.startUpload(mac, error));
  assert(service.upload(nullptr, 0));
  assert(!service.upload(nullptr, 1));
  assert(!service.upload(mac, sizeof(mac)));
  assert(!service.finishUpload(error));
  std::vector<uint8_t> image(70000);
  for (size_t i = 0; i < image.size(); ++i) image[i] = uint8_t(i * 17 + 3);
  stage(service, image, kRelease + 1);
  const auto offer = send(service, hello(91));
  assert(offer.payload.op == Op::Offer && offer.payload.offset & kOfferCompactRead);
  stagingReads.clear(); cacheAllocations = 0;
  Packet request{}; request.payload.nonce = 91; request.payload.op = Op::Read;
  size_t packets = 0;
  for (size_t offset = 0; offset < image.size(); offset += kBlockSize) {
    request.payload.offset = offset; ++request.header.sequence;
    checkData(send(service, request), image, offset); ++packets;
  }
  size_t bytes = 0; for (const auto& read : stagingReads) bytes += read.size;
  assert(bytes == image.size());
  assert(stagingReads.size() == (FLOW_OPTIMIZED ? (packets + 7) / 8 : packets));
  assert(cacheAllocations == (FLOW_OPTIMIZED ? 1 : 0));
  printf("Station OTA 70000-byte image: %zu packets, %zu flash reads, %zu flash bytes, %zu cache allocations\n",
         packets, stagingReads.size(), bytes, cacheAllocations);
  const auto reads = stagingReads.size();
  checkData(send(service, request), image, request.payload.offset);
  assert(stagingReads.size() - reads == (FLOW_OPTIMIZED ? 0 : 1));
  request.payload.offset = 1; checkData(send(service, request), image, 1);
  request.payload.offset = 16384; checkData(send(service, request), image, 16384);
  request.payload.offset = 4000; failLargeStagingReadOnce = true;
  checkData(send(service, request), image, 4000); failLargeStagingReadOnce = false;
  request.payload.offset = 5000; failAllStagingReads = true;
  // Force the next request outside either cache to exercise both read errors.
  request.payload.offset = 30000;
  send(service, request, false); failAllStagingReads = false;
  checkData(send(service, request), image, 30000);
  Packet status{}; status.payload.nonce = 91; status.payload.op = Op::Status; status.payload.state = State::Paused;
  status.payload.offset = 16384;
  failNextOtaPreferenceWrite = true;
  send(service, status, false);
  send(service, status);
  // The durable offset is the last word of the station's saved job record.
  const auto& savedJob = stationOtaPreferences.at("job");
  uint32_t savedOffset;
  memcpy(&savedOffset, savedJob.data() + savedJob.size() - sizeof(savedOffset), sizeof(savedOffset));
  assert(savedOffset == status.payload.offset);
  failCacheAllocation = true; stagingReads.clear();
  for (size_t offset : {5000U, 5192U, 5384U}) {
    request.payload.offset = offset; checkData(send(service, request), image, offset);
  }
  assert(stagingReads.size() == 3); failCacheAllocation = false;
  bool declinedBusy = false;
  stagingReadHook = [&] { Packet response{}; declinedBusy = !service.respond(mac, request, response); };
  request.payload.offset = 60000; checkData(send(service, request), image, 60000);
  assert(declinedBusy);
  failNextOtaPreferenceWrite = true;
  assert(!service.cancel()); checkData(send(service, request), image, 60000);
  assert(service.cancel());
  assert(!service.startUpload(nullptr, error));
  failNextOtaPreferenceWrite = true;
  assert(!service.startUpload(mac, error));
  assert(!service.upload(mac, sizeof(mac)));
  for (auto& byte : image) byte ^= 0x7A;
  stage(service, image, kRelease + 2);
  // Stale reads carrying the previous session's nonce must be rejected until a
  // fresh Op::Hello handshake establishes a new active session nonce.
  request.payload.nonce = 91; request.payload.offset = 0;
  assert(send(service, request).payload.op == Op::Idle);
  assert(send(service, hello(102)).payload.op == Op::Offer);
  request.payload.nonce = 102; request.payload.offset = 0;
  checkData(send(service, request), image, 0);
  request.payload.nonce = 91; assert(send(service, request).payload.op == Op::Idle);
  station::OtaService reboot;
  assert(reboot.begin());
  // After reboot, nonce 0 must not bypass Op::Hello.
  request.payload.nonce = 0; request.payload.offset = 0;
  assert(send(reboot, request).payload.op == Op::Idle);
  assert(send(reboot, hello(103)).payload.op == Op::Offer);
  request.payload.nonce = 103; request.payload.offset = 16384;
  checkData(send(reboot, request), image, 16384);
  assert(reboot.cancel());
  signatureAccepted = false; stage(reboot, image, kRelease + 3, false);
  signatureAccepted = true; assert(send(reboot, hello(104)).payload.op == Op::Idle);
  failShaStart = true;
  stage(reboot, image, kRelease + 3, false);
  failShaStart = false;
  assert(send(reboot, hello(104)).payload.op == Op::Idle);
  failVerifyAllocation = true;
  stage(reboot, image, kRelease + 3, false, true);
  failVerifyAllocation = false;
  assert(send(reboot, hello(105)).payload.op == Op::Idle);
  image.resize(kSlotSize);
  for (size_t i = 0; i < image.size(); ++i) image[i] = uint8_t(i * 23 + 11);
  stage(reboot, image, kRelease + 4); assert(send(reboot, hello(106)).payload.op == Op::Offer);
  request.payload.nonce = 106; stagingReads.clear(); cacheAllocations = 0; packets = bytes = 0;
  for (size_t offset = 0; offset < image.size(); offset += kBlockSize) {
    request.payload.offset = offset; ++request.header.sequence;
    checkData(send(reboot, request, true, true), image, offset); ++packets;
  }
  for (const auto& read : stagingReads) bytes += read.size;
  assert(bytes == image.size() && stagingReads.size() == (FLOW_OPTIMIZED ? (packets + 7) / 8 : packets));
  printf("Station OTA full slot: %zu bytes, %zu packets, %zu flash reads, %zu flash bytes\n",
         image.size(), packets, stagingReads.size(), bytes);
  const auto endReads = stagingReads.size();
  request.payload.offset = image.size(); assert(send(reboot, request).payload.op == Op::Idle);
  request.payload.offset = UINT32_MAX; assert(send(reboot, request).payload.op == Op::Idle);
  assert(stagingReads.size() == endReads);
  // Exercise 1024-byte LargePacket wire framing, readPacketType and CRC validation.
  Packet largeReq{};
  largeReq.header.sequence = 9001;
  largeReq.payload.nonce = 106;
  largeReq.payload.op = Op::Read;
  largeReq.payload.offset = 0;
  largeReq.payload.size = kLargeBlockSize;
  lil::protocol::finalizePacket(&largeReq, kCompactReadPacketSize, kMessageType,
                                largeReq.header.sequence, kCompactReadPayloadSize);
  Packet decodedLargeReq{};
  assert(decodeRequest(reinterpret_cast<const uint8_t*>(&largeReq), kCompactReadPacketSize, decodedLargeReq));
  LargePacket largeWire;
  memset(&largeWire, 0xA5, sizeof(largeWire));
  assert(!reboot.respondWire(mac, decodedLargeReq, nullptr, sizeof(largeWire)));
  const size_t wireLen = reboot.respondWire(mac, decodedLargeReq,
                                            reinterpret_cast<uint8_t*>(&largeWire), sizeof(largeWire));
  assert(wireLen == sizeof(LargePacket));
  lil::protocol::MessageType wireType{};
  assert(lil::protocol::readPacketType(reinterpret_cast<const uint8_t*>(&largeWire), wireLen, wireType));
  assert(wireType == kMessageType);
  assert(lil::protocol::validatePacket(&largeWire, wireLen, kMessageType,
                                       wireLen - sizeof(lil::protocol::PacketHeader)));
  assert(largeWire.payload.op == Op::Data && largeWire.payload.size == kLargeBlockSize);
  assert(!memcmp(largeWire.payload.data, image.data(), kLargeBlockSize));
  assert(largeWire.payload.state == State::Waiting);
  decodedLargeReq.payload.offset = image.size() - 7;
  memset(&largeWire, 0xA5, sizeof(largeWire));
  const size_t tail = reboot.respondWire(mac, decodedLargeReq,
      reinterpret_cast<uint8_t*>(&largeWire), sizeof(largeWire));
  assert(tail == sizeof(lil::protocol::PacketHeader) + offsetof(LargePayload, data) + 7);
  assert(lil::protocol::validatePacket(&largeWire, tail, kMessageType,
                                       tail - sizeof(lil::protocol::PacketHeader)));
  assert(!memcmp(largeWire.payload.data, image.data() + image.size() - 7, 7));
  failNextOtaPreferenceWrite = true;
  assert(!reboot.forget(mac));
  assert(reboot.forget(mac));
  station::OtaService cleared;
  assert(cleared.begin());
  assert(!cleared.startUpload(mac, error));
  assert(send(cleared, hello(107)).payload.op == Op::Idle);
  puts("Station OTA: exact blocks/CRCs, tail/retry/resume, job replacement, nonce, busy lock, read/allocation fallbacks, durable cancel and signature/digest guards passed");
}
