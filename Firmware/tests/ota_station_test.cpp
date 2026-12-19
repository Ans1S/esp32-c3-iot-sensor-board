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

bool failCacheAllocation = false, signatureAccepted = true;
size_t cacheAllocations = 0, signatureChecks = 0;

void* operator new[](size_t size, const std::nothrow_t&) noexcept {
  if (size == station::OtaService::kChunkBytes) {
    ++cacheAllocations;
    if (failCacheAllocation) return nullptr;
  }
  return std::malloc(size);
}
void operator delete[](void* pointer) noexcept { std::free(pointer); }
void testRadioTick() { ++testMillis; }

bool lil::ota::verifyManifest(const Manifest& manifest) {
  ++signatureChecks;
  return signatureAccepted && validManifest(manifest);
}

namespace {
const uint8_t macV4a[6] = {2, 3, 4, 5, 6, 7};
const uint8_t macV4b[6] = {2, 3, 4, 5, 6, 8};
const uint8_t macV3a[6] = {2, 3, 4, 5, 6, 9};
const uint8_t macV3b[6] = {2, 3, 4, 5, 6, 10};

using namespace lil::ota;

Packet hello(uint32_t nonce, uint8_t pcb = 4, uint32_t release = kRelease,
             State state = State::Success) {
  Packet request{};
  request.header.sequence = 10;
  request.payload.nonce = nonce;
  request.payload.op = Op::Hello;
  request.payload.state = state;
  Identity identity{};
  identity.release = release;
  identity.pcb = pcb;
  identity.protocol = lil::protocol::kVersion;
  strcpy(identity.version, kVersion);
  request.payload.size = sizeof(identity);
  memcpy(request.payload.data, &identity, sizeof(identity));
  return request;
}

Packet sendFor(station::OtaService& service, const uint8_t mac[6],
               Packet request, bool success = true, bool compact = false) {
  const size_t length = compact ? kCompactReadPacketSize : sizeof(request);
  lil::protocol::finalizePacket(&request, length, kMessageType, request.header.sequence,
                                length - sizeof(lil::protocol::PacketHeader));
  Packet decoded{};
  assert(decodeRequest(reinterpret_cast<const uint8_t*>(&request), length, decoded));
  Packet response;
  memset(&response, 0xA5, sizeof(response));
  assert(service.respond(mac, decoded, response) == success);
  if (success) {
    assert(lil::protocol::validate(response, sizeof(response), kMessageType));
    assert(response.payload.state == State::Waiting && response.payload.size <= kBlockSize);
    for (size_t i = response.payload.size; i < kBlockSize; ++i) {
      assert(!response.payload.data[i]);
    }
  }
  return response;
}

bool stagePackage(station::OtaService& service, const uint8_t* targetMac,
                  uint8_t pcb, const std::vector<uint8_t>& image, uint32_t release,
                  const char* version = "transfer-test", bool damagePayload = false,
                  String* outError = nullptr) {
  Manifest manifest{};
  manifest.magic = kPackageMagic;
  manifest.format = 1;
  manifest.pcb = pcb;
  manifest.protocol = lil::protocol::kVersion;
  manifest.imageSize = static_cast<uint32_t>(image.size());
  manifest.release = release;
  manifest.signatureSize = 1;
  strcpy(manifest.version, version);
  mbedtls_sha256_context hash;
  mbedtls_sha256_init(&hash);
  mbedtls_sha256_starts(&hash, 0);
  mbedtls_sha256_update(&hash, image.data(), image.size());
  mbedtls_sha256_finish(&hash, manifest.sha256);
  mbedtls_sha256_free(&hash);

  std::vector<uint8_t> package(sizeof(manifest) + image.size());
  memcpy(package.data(), &manifest, sizeof(manifest));
  memcpy(package.data() + sizeof(manifest), image.data(), image.size());
  if (damagePayload) package.back() ^= 1;

  String error;
  if (!service.startUpload(targetMac, error)) {
    if (outError) *outError = error;
    return false;
  }
  bool uploaded = true;
  for (size_t offset = 0; uploaded && offset < package.size(); offset += 700) {
    uploaded = service.upload(package.data() + offset,
                              std::min(size_t(700), package.size() - offset));
  }
  if (!uploaded) {
    if (outError) *outError = service.uploadError();
    service.abortUpload();
    return false;
  }
  const bool ok = service.finishUpload(error);
  if (!ok && outError) *outError = error;
  return ok;
}

void checkData(const Packet& response, const std::vector<uint8_t>& image, size_t offset) {
  const size_t size = std::min(size_t(kBlockSize), image.size() - offset);
  assert(response.payload.op == Op::Data && response.payload.offset == offset &&
         response.payload.size == size);
  assert(!memcmp(response.payload.data, image.data() + offset, size));
}
}  // namespace

int main() {
  const uint8_t fingerprint[32] = {0, 1, 0x7f, 0x80, 0x90, 0xab, 0xcd, 0xff, 0xee};
  char prefix[17];
  station::formatBuildPrefix(fingerprint, prefix);
  assert(!strcmp(prefix, "00017f8090abcdff"));

  using namespace lil::ota;
  stationOtaPreferences.clear();
  std::fill(stagingFlash.begin(), stagingFlash.end(), 0xff);
  station::OtaService service;
  assert(service.begin());

  // 1. Register V3 and V4 nodes; verify NVS write failure rollback.
  failNextOtaPreferenceWrite = true;
  sendFor(service, macV4a, hello(91, 4), false);
  sendFor(service, macV4a, hello(91, 4));
  sendFor(service, macV4b, hello(92, 4));
  sendFor(service, macV3a, hello(93, 3));
  sendFor(service, macV3b, hello(94, 3));

  JsonDocument snapshot;
  service.json(snapshot.to<JsonObject>());
  assert(snapshot["dualSlot"] == true);
  assert(snapshot["nodes"].size() == 4);
  assert(snapshot["nodes"][0]["version"].as<JsonString>().size() == strlen(kVersion));
  assert(snapshot["nodes"][0]["version"] == kVersion && snapshot["nodes"][0]["release"] == kRelease);

  // 2. Reject empty/malformed uploads cleanly.
  String error;
  assert(service.startUpload(macV4a, error));
  assert(service.upload(nullptr, 0));
  assert(!service.upload(nullptr, 1));
  assert(!service.finishUpload(error));

  // 3. Stage BOTH PCB V3 and PCB V4 packages simultaneously for automatic fleet rollout!
  std::vector<uint8_t> imageV3(72000);
  std::vector<uint8_t> imageV4(70000);
  for (size_t i = 0; i < imageV3.size(); ++i) imageV3[i] = uint8_t((i * 13 + 7) & 0xFF);
  for (size_t i = 0; i < imageV4.size(); ++i) imageV4[i] = uint8_t((i * 17 + 3) & 0xFF);
  // Make one 32 KiB chunk of V3 incompressible (pseudo-random) to exercise mixed compressed + raw chunks.
  uint32_t prng = 0x12345678U;
  for (size_t i = 32768; i < 65536; ++i) {
    prng ^= prng << 13; prng ^= prng >> 17; prng ^= prng << 5;
    imageV3[i] = uint8_t(prng & 0xFF);
  }

  assert(stagePackage(service, nullptr, 3, imageV3, kRelease + 1, "4.4.18-v3"));
  assert(stagePackage(service, nullptr, 4, imageV4, kRelease + 1, "4.4.18-v4"));

  // All four nodes should need Hello!
  assert(service.needsHello(macV3a));
  assert(service.needsHello(macV3b));
  assert(service.needsHello(macV4a));
  assert(service.needsHello(macV4b));

  // 4. An untrusted signature upload must be rejected BEFORE erasing existing valid slots!
  signatureAccepted = false;
  assert(!stagePackage(service, nullptr, 4, imageV4, kRelease + 2, "4.4.19-bad"));
  signatureAccepted = true;
  assert(service.needsHello(macV4a));
  assert(service.needsHello(macV3a));

  // 5. V4a begins automatic download; verify 32 KiB chunk cache serves all 365 packets with only 3 flash reads!
  const auto offerV4a = sendFor(service, macV4a, hello(101, 4));
  assert(offerV4a.payload.op == Op::Offer && (offerV4a.payload.offset & kOfferCompactRead));
  stagingReads.clear();
  cacheAllocations = 0;
  Packet req{};
  req.payload.nonce = 101;
  req.payload.op = Op::Read;
  size_t packets = 0;
  for (size_t offset = 0; offset < imageV4.size(); offset += kBlockSize) {
    req.payload.offset = static_cast<uint32_t>(offset);
    ++req.header.sequence;
    checkData(sendFor(service, macV4a, req, true, true), imageV4, offset);
    ++packets;
    if (offset == 0) {
      // While V4a is actively transferring, V3a/V4b are throttled so radio doesn't collide!
      assert(!service.needsHello(macV3a));
      assert(!service.needsHello(macV4b));
      assert(sendFor(service, macV3a, hello(201, 3)).payload.op == Op::Idle);
    }
  }
  // 70,000 bytes = 3 chunks of 32 KiB => only 3 flash reads total for 365 ESP-NOW packets!
  assert(stagingReads.size() == 3);
  printf("Dual-slot V4 70000-byte image: %zu packets, %zu flash reads (32 KiB compressed chunks)\n",
         packets, stagingReads.size());

  // 6. V4a reports Verifying -> releases transfer lease IMMEDIATELY while keeping its nonce for Rebooting!
  Packet st{};
  st.payload.nonce = 101;
  st.payload.op = Op::Status;
  st.payload.state = State::Verifying;
  st.payload.offset = static_cast<uint32_t>(imageV4.size());
  sendFor(service, macV4a, st);
  // V3a can IMMEDIATELY start downloading while V4a verifies & reboots!
  assert(service.needsHello(macV3a));
  const auto offerV3a = sendFor(service, macV3a, hello(202, 3));
  assert(offerV3a.payload.op == Op::Offer);
  // Meanwhile V4a's Rebooting report with nonce 101 STILL succeeds!
  st.payload.state = State::Rebooting;
  sendFor(service, macV4a, st);
  // And V3a downloads its mixed compressed + raw chunks cleanly across chunk boundaries!
  Packet req3{};
  req3.payload.nonce = 202;
  req3.payload.op = Op::Read;
  for (size_t offset = 0; offset < imageV3.size(); offset += kBlockSize) {
    req3.payload.offset = static_cast<uint32_t>(offset);
    ++req3.header.sequence;
    checkData(sendFor(service, macV3a, req3, true, true), imageV3, offset);
  }
  // V4a finishes trial boot and confirms new release!
  assert(sendFor(service, macV4a, hello(102, 4, kRelease + 1, State::Success)).payload.op == Op::Idle);
  assert(!service.needsHello(macV4a));
  // V3a completes and reboots, then reports RolledBack -> station MUST NOT re-offer same release (no boot loop)!
  Packet st3{};
  st3.payload.nonce = 202; st3.payload.op = Op::Status; st3.payload.state = State::Rebooting;
  st3.payload.offset = static_cast<uint32_t>(imageV3.size());
  sendFor(service, macV3a, st3);
  assert(sendFor(service, macV3a, hello(203, 3, kRelease, State::RolledBack)).payload.op == Op::Idle);
  assert(!service.needsHello(macV3a));
  assert(sendFor(service, macV3a, hello(204, 3, kRelease, State::Success)).payload.op == Op::Idle);
  // V3b STILL automatically gets the V3 update!
  assert(service.needsHello(macV3b));
  assert(sendFor(service, macV3b, hello(205, 3)).payload.op == Op::Offer);
  // Explicit retryNode re-enables V3a!
  assert(service.retryNode(macV3a));
  assert(service.needsHello(macV3a));

  // 7. Reboot station: BOTH V3 and V4 slots persist cleanly across reboot; nonces reset safely!
  station::OtaService reboot;
  assert(reboot.begin());
  req3.payload.nonce = 0; req3.payload.offset = 0;
  assert(sendFor(reboot, macV3b, req3).payload.op == Op::Idle);
  assert(sendFor(reboot, macV3b, hello(301, 3)).payload.op == Op::Offer);
  assert(sendFor(reboot, macV4b, hello(302, 4)).payload.op == Op::Offer);
  // Verify unaligned / cross-chunk reads and 1024-byte LargePacket framing!
  req.payload.nonce = 302;
  req.payload.offset = 32700;  // Crosses 32 KiB chunk boundary!
  checkData(sendFor(reboot, macV4b, req), imageV4, 32700);
  Packet largeReq{};
  largeReq.header.sequence = 9001;
  largeReq.payload.nonce = 302;
  largeReq.payload.op = Op::Read;
  largeReq.payload.offset = 0;
  largeReq.payload.size = kLargeBlockSize;
  lil::protocol::finalizePacket(&largeReq, kCompactReadPacketSize, kMessageType,
                                largeReq.header.sequence, kCompactReadPayloadSize);
  Packet decodedLargeReq{};
  assert(decodeRequest(reinterpret_cast<const uint8_t*>(&largeReq),
                       kCompactReadPacketSize, decodedLargeReq));
  LargePacket largeWire;
  memset(&largeWire, 0xA5, sizeof(largeWire));
  assert(!reboot.respondWire(macV4b, decodedLargeReq, nullptr, sizeof(largeWire)));
  const size_t wireLen = reboot.respondWire(
      macV4b, decodedLargeReq, reinterpret_cast<uint8_t*>(&largeWire), sizeof(largeWire));
  assert(wireLen == sizeof(LargePacket));
  assert(lil::protocol::validatePacket(&largeWire, wireLen, kMessageType,
                                       wireLen - sizeof(lil::protocol::PacketHeader)));
  assert(largeWire.payload.op == Op::Data && largeWire.payload.size == kLargeBlockSize);
  assert(!memcmp(largeWire.payload.data, imageV4.data(), kLargeBlockSize));
  // Tail packet
  decodedLargeReq.payload.offset = static_cast<uint32_t>(imageV4.size() - 7);
  const size_t tail = reboot.respondWire(
      macV4b, decodedLargeReq, reinterpret_cast<uint8_t*>(&largeWire), sizeof(largeWire));
  assert(tail == sizeof(lil::protocol::PacketHeader) + offsetof(LargePayload, data) + 7);
  assert(!memcmp(largeWire.payload.data, imageV4.data() + imageV4.size() - 7, 7));

  // 8. Cancel ONLY V3 slot; V4 slot stays active and unaffected!
  assert(reboot.cancel(3));
  assert(!reboot.needsHello(macV3b));
  assert(reboot.needsHello(macV4b));
  assert(reboot.cancel(4));
  assert(!reboot.needsHello(macV4b));

  // 9. Corrupt payload digest must fail verification and leave slot empty.
  assert(!stagePackage(reboot, nullptr, 4, imageV4, kRelease + 3, "4.4.20-bad", true));
  assert(sendFor(reboot, macV4b, hello(401, 4)).payload.op == Op::Idle);

  // 10. Full 1.25 MiB (kSlotSize) firmware fits cleanly in 896 KiB compressed slot!
  std::vector<uint8_t> fullImage(kSlotSize);
  for (size_t i = 0; i < fullImage.size(); ++i) fullImage[i] = uint8_t(i * 23 + 11);
  assert(stagePackage(reboot, macV4b, 4, fullImage, kRelease + 4, "4.4.21-full"));
  assert(sendFor(reboot, macV4b, hello(501, 4)).payload.op == Op::Offer);
  // Single-target mode does NOT offer to V4a even if V4a is older!
  assert(!reboot.needsHello(macV4a));
  req.payload.nonce = 501;
  stagingReads.clear();
  for (size_t offset = 0; offset < fullImage.size(); offset += kBlockSize) {
    req.payload.offset = static_cast<uint32_t>(offset);
    ++req.header.sequence;
    checkData(sendFor(reboot, macV4b, req, true, true), fullImage, offset);
  }
  assert(stagingReads.size() == 40);  // 1.25 MiB = 40 compressed chunks of 32 KiB
  printf("Dual-slot full 1.25 MiB image: %zu flash reads across 6827 packets\n", stagingReads.size());

  // 11. Multi-update sequence on the same slot interleaved with the other slot:
  // verify chunk cache generation invalidation prevents stale bytes from leaking across upgrades.
  {
    std::vector<uint8_t> v3Img1(40000), v4ImgA(40000), v4ImgB(40000), v4ImgC(40000);
    for (size_t i = 0; i < 40000; ++i) {
      v3Img1[i] = uint8_t((i * 3 + 1) & 0xFF);
      v4ImgA[i] = uint8_t((i * 5 + 2) & 0xFF);
      v4ImgB[i] = uint8_t((i * 7 + 3) & 0xFF);
      v4ImgC[i] = uint8_t((i * 11 + 4) & 0xFF);
    }
    assert(stagePackage(reboot, nullptr, 3, v3Img1, kRelease + 5, "4.4.22-v3"));
    assert(stagePackage(reboot, nullptr, 4, v4ImgA, kRelease + 5, "4.4.22-v4a"));
    // Start downloading V4a -> caches V4 slot chunk 0, then switch cache to V3 slot chunk 0.
    const auto oA = sendFor(reboot, macV4a, hello(701, 4, kRelease + 1));
    assert(oA.payload.op == Op::Offer);
    req.payload.nonce = 701; req.payload.offset = 0;
    checkData(sendFor(reboot, macV4a, req, true, true), v4ImgA, 0);
    // Expire V4a lease so V3a can pull V3 chunk 0 (switches cachedSlot_ from V4 -> V3).
    testMillis += 6000;
    const auto o3 = sendFor(reboot, macV3a, hello(702, 3, kRelease));
    assert(o3.payload.op == Op::Offer);
    req3.payload.nonce = 702; req3.payload.offset = 0;
    checkData(sendFor(reboot, macV3a, req3, true, true), v3Img1, 0);

    // Upgrade V4 slot twice in a row (+6 then +7) while V3 slot stays active and cachedSlot_ == V3.
    assert(stagePackage(reboot, nullptr, 4, v4ImgB, kRelease + 6, "4.4.23-v4b"));
    assert(stagePackage(reboot, nullptr, 4, v4ImgC, kRelease + 7, "4.4.24-v4c"));
    // V3 slot must be completely untouched and still serve exact v3Img1 bytes.
    testMillis += 6000;
    const auto o3b = sendFor(reboot, macV3a, hello(703, 3, kRelease));
    assert(o3b.payload.op == Op::Offer);
    req3.payload.nonce = 703; req3.payload.offset = 32768;
    checkData(sendFor(reboot, macV3a, req3, true, true), v3Img1, 32768);
    // V4a must receive every byte of v4ImgC (release +7), never stale v4ImgA/B bytes.
    testMillis += 6000;
    const auto oC = sendFor(reboot, macV4a, hello(704, 4, kRelease + 1));
    assert(oC.payload.op == Op::Offer);
    Manifest offeredC{};
    memcpy(&offeredC, oC.payload.data, sizeof(offeredC));
    assert(offeredC.release == kRelease + 7);
    req.payload.nonce = 704;
    for (size_t offset = 0; offset < v4ImgC.size(); offset += kBlockSize) {
      req.payload.offset = static_cast<uint32_t>(offset);
      ++req.header.sequence;
      checkData(sendFor(reboot, macV4a, req, true, true), v4ImgC, offset);
    }

    // 12. Stale RolledBack from an earlier release must NOT blacklist a freshly staged release (+8),
    // whereas rolling back AFTER transferring +8 MUST blacklist +8.
    std::vector<uint8_t> v4ImgD(40000);
    for (size_t i = 0; i < 40000; ++i) v4ImgD[i] = uint8_t((i * 19 + 5) & 0xFF);
    assert(stagePackage(reboot, nullptr, 4, v4ImgD, kRelease + 8, "4.4.25-v4d"));
    const auto staleRbOffer = sendFor(reboot, macV4a, hello(705, 4, kRelease + 1, State::RolledBack));
    assert(staleRbOffer.payload.op == Op::Offer);
    req.payload.nonce = 705; req.payload.offset = 0;
    checkData(sendFor(reboot, macV4a, req, true, true), v4ImgD, 0);
    Packet stRb{};
    stRb.payload.nonce = 705; stRb.payload.op = Op::Status;
    stRb.payload.state = State::Rebooting; stRb.payload.offset = static_cast<uint32_t>(v4ImgD.size());
    sendFor(reboot, macV4a, stRb);
    // Now rolling back after trying +8 MUST blacklist +8 to prevent a boot loop.
    assert(sendFor(reboot, macV4a, hello(706, 4, kRelease + 1, State::RolledBack)).payload.op == Op::Idle);
    assert(!reboot.needsHello(macV4a));

    // 13. Transfer lease expiry & kPausedDisplayTimeoutMs UI status transition.
    const auto o4b = sendFor(reboot, macV4b, hello(707, 4, kRelease));
    assert(o4b.payload.op == Op::Offer);
    req.payload.nonce = 707; req.payload.offset = 0;
    checkData(sendFor(reboot, macV4b, req, true, true), v4ImgD, 0);
    // While V4b is active, V3b is throttled by the radio lease.
    assert(!reboot.needsHello(macV3b));
    // After 5001 ms of silence, V3b can take the radio lease.
    testMillis += 5001;
    assert(reboot.needsHello(macV3b));
    // After >15000 ms total silence, V4b is shown as "paused" in json() instead of stuck "transferring".
    testMillis += 10500;
    JsonDocument pausedDoc;
    reboot.json(pausedDoc.to<JsonObject>());
    bool sawV4bPaused = false;
    for (JsonObject nodeObj : pausedDoc["nodes"].as<JsonArray>()) {
      if (nodeObj["mac"] == "02:03:04:05:06:08") {
        assert(nodeObj["state"] == stateName(State::Paused));
        sawV4bPaused = true;
      }
    }
    assert(sawV4bPaused);

    // 14. Fault scenarios: NVS failures in prepareUploadSlot() AND finishUpload(),
    // trailing bytes, wrong PCB, and aborted upload.
    String faultErr;
    // (a) NVS failure during prepareUploadSlot() must preserve the previously staged V4 (+8) slot!
    failNextOtaPreferenceWrite = true;
    assert(!stagePackage(reboot, nullptr, 4, v4ImgA, kRelease + 9, "4.4.26-prepfail", false, &faultErr));
    assert(faultErr.length() > 0);
    assert(reboot.needsHello(macV4b));
    assert(reboot.needsHello(macV3b));
    // (b) NVS failure during finishUpload() must roll back slot + progress cleanly while keeping V3 intact.
    {
      Manifest m{};
      m.magic = kPackageMagic; m.format = 1; m.pcb = 4;
      m.protocol = lil::protocol::kVersion; m.imageSize = static_cast<uint32_t>(v4ImgA.size());
      m.release = kRelease + 9; m.signatureSize = 1;
      strcpy(m.version, "4.4.26-finfail");
      mbedtls_sha256_context h;
      mbedtls_sha256_init(&h); mbedtls_sha256_starts(&h, 0);
      mbedtls_sha256_update(&h, v4ImgA.data(), v4ImgA.size());
      mbedtls_sha256_finish(&h, m.sha256); mbedtls_sha256_free(&h);
      std::vector<uint8_t> pkg(sizeof(m) + v4ImgA.size());
      memcpy(pkg.data(), &m, sizeof(m));
      memcpy(pkg.data() + sizeof(m), v4ImgA.data(), v4ImgA.size());
      String finErr;
      assert(reboot.startUpload(nullptr, finErr));
      assert(reboot.upload(pkg.data(), pkg.size()));
      failNextOtaPreferenceWrite = true;
      assert(!reboot.finishUpload(finErr));
      assert(finErr.length() > 0);
      assert(!reboot.needsHello(macV4b));
      assert(reboot.needsHello(macV3b));
    }
    // Trailing extra bytes past manifest.imageSize must fail upload cleanly.
    {
      Manifest m{};
      m.magic = kPackageMagic; m.format = 1; m.pcb = 4;
      m.protocol = lil::protocol::kVersion; m.imageSize = 4096;
      m.release = kRelease + 10; m.signatureSize = 1;
      strcpy(m.version, "4.4.27-extra");
      std::vector<uint8_t> buf(sizeof(m) + 4096 + 16, 0x33);
      memcpy(buf.data(), &m, sizeof(m));
      String uerr;
      assert(reboot.startUpload(nullptr, uerr));
      assert(!reboot.upload(buf.data(), buf.size()));
      assert(reboot.uploadError().length() > 0);
      reboot.abortUpload();
    }
    // Invalid PCB value (9) in manifest must be rejected before erasing any valid slot.
    {
      std::vector<uint8_t> smallImg(4096, 0x44);
      faultErr = "";
      assert(!stagePackage(reboot, nullptr, 9, smallImg, kRelease + 11, "4.4.28-badpcb", false, &faultErr));
      assert(faultErr.length() > 0);
      assert(reboot.needsHello(macV3b));
    }
  }

  // 15. Factory forget clears everything cleanly.
  assert(reboot.forget(nullptr));
  station::OtaService cleared;
  assert(cleared.begin());
  assert(!cleared.startUpload(macV4b, error));
  assert(sendFor(cleared, macV4b, hello(601, 4)).payload.op == Op::Idle);

  // 16. Full 19-node fleet capacity (10 V3 + 9 V4), 20th-node graceful rejection,
  // per-slot JSON accounting, and single-node forget(mac) isolation.
  {
    stationOtaPreferences.clear();
    std::fill(stagingFlash.begin(), stagingFlash.end(), 0xff);
    station::OtaService fleet;
    assert(fleet.begin());
    uint8_t fleetMacs[20][6]{};
    for (size_t i = 0; i < 20; ++i) {
      fleetMacs[i][0] = 0x02;
      fleetMacs[i][1] = 0xAA;
      fleetMacs[i][5] = static_cast<uint8_t>(i + 1);
    }
    for (size_t i = 0; i < 19; ++i) {
      const uint8_t pcb = i < 10 ? 3 : 4;
      sendFor(fleet, fleetMacs[i], hello(static_cast<uint32_t>(800 + i), pcb, kRelease));
    }
    // 20th distinct node must not overflow nodes_[19] and returns Op::Idle cleanly.
    assert(sendFor(fleet, fleetMacs[19], hello(899, 4, kRelease)).payload.op == Op::Idle);

    std::vector<uint8_t> fImg3(8192, 0x5A), fImg4(8192, 0xA5);
    assert(stagePackage(fleet, nullptr, 3, fImg3, kRelease + 1, "4.4.18-f3"));
    assert(stagePackage(fleet, nullptr, 4, fImg4, kRelease + 1, "4.4.18-f4"));
    // Mark one V3 node updated and one V4 node rejected.
    assert(sendFor(fleet, fleetMacs[0], hello(900, 3, kRelease + 1, State::Success)).payload.op == Op::Idle);
    const auto rejOffer = sendFor(fleet, fleetMacs[10], hello(901, 4, kRelease));
    assert(rejOffer.payload.op == Op::Offer);
    Packet rejSt{};
    rejSt.payload.nonce = 901; rejSt.payload.op = Op::Status;
    rejSt.payload.state = State::Rejected; rejSt.payload.size = 1;
    rejSt.payload.data[0] = static_cast<uint8_t>(Failure::ManifestInvalid);
    sendFor(fleet, fleetMacs[10], rejSt);

    JsonDocument fdoc;
    fleet.json(fdoc.to<JsonObject>());
    assert(fdoc["nodes"].size() == 19);
    assert(fdoc["packages"][0]["pcb"] == 3 && fdoc["packages"][0]["eligible"] == 10 &&
           fdoc["packages"][0]["updated"] == 1 && fdoc["packages"][0]["pending"] == 9);
    assert(fdoc["packages"][1]["pcb"] == 4 && fdoc["packages"][1]["eligible"] == 9 &&
           fdoc["packages"][1]["failed"] == 1 && fdoc["packages"][1]["pending"] == 8);

    // Forget a single node -> frees a slot so the 20th node can now register!
    assert(fleet.forget(fleetMacs[18]));
    assert(sendFor(fleet, fleetMacs[19], hello(902, 4, kRelease)).payload.op == Op::Offer);
  }

  puts("Station OTA dual-slot V3+V4: multi-update, fault rollback, fleet capacity, radio lease, rollback guard, reboot recovery and full 1.25 MiB slot passed");
}
