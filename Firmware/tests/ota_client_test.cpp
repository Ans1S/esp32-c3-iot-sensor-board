#include "ota_test_platform.h"
#include "power_options.h"
#include <cstdio>
#include "protocol_counter.h"
#include <cstdlib>
#include <new>
bool failOtaBufferAllocation = false;
size_t otaBufferAllocations = 0;
void* operator new[](size_t size, const std::nothrow_t&) noexcept {
  if (size == lil::ota::kSectorSize) {
    ++otaBufferAllocations;
    if (failOtaBufferAllocation) return nullptr;
  }
  return std::malloc(size);
}
void operator delete[](void* pointer) noexcept { std::free(pointer); }
bool lil::ota::verifyManifest(const Manifest& m) { return validManifest(m) && sensor::signatureValid; }
using namespace sensor;
void reset() {
  hashStarts = failHashStartAt = 0;
  failOtaBufferAllocation = false; otaBufferAllocations = 0;
  failPrefixReadAt = 0; prefixReadSizes.clear();
  testTime=0; readDelayMs=0;
  offerCompactRead=false; offerLargeBlock=false;
  largeFailAt=idleOnceAt=idleCancelAt=UINT32_MAX;
  readRequestBytes=readRequests=largeRequests=helloRequests=0;
  failCheckpointSave=false; lastStatusOffset=0;
  kHardware.pcbVersion = 4; updateBattery = {}; writeSizes.clear();
  values.clear(); states.clear(); failures.clear(); image.resize(70000);
  for(size_t i=0;i<image.size();++i) image[i]=uint8_t(i*17);
  offer={}; offer.magic=lil::ota::kPackageMagic; offer.format=1; offer.pcb=4;
  offer.protocol=5; offer.release=lil::ota::kRelease+1; offer.imageSize=image.size();
  strcpy(offer.version,"4.0.1"); offer.signatureSize=1;
  mbedtls_sha256_context hash; mbedtls_sha256_update(&hash,image.data(),image.size()); mbedtls_sha256_finish(&hash,offer.sha256);
  began=0; resumed=breakAt=UINT32_MAX; selected=aborted=failWrite=failEnd=false;
  signatureValid=offerEnabled=true; bootState=ESP_OTA_IMG_VALID; bootConfirmed=rolledBack=false;
  beginOtaBootGuard();
}
BatteryReading run(uint16_t millivolts=4000) { EspNowTransport radio; SensorRuntimeConfig config; AdcReader adc; BatteryReading battery{true,millivolts}; checkOta(radio,config,adc,battery); return battery; }
void complete() { bool restarted=false; try {run();} catch(Restart&) {restarted=true;} assert(restarted&&selected); assert(std::equal(image.begin(),image.end(),flash.begin())); }
int main() {
  reset(); linkReady = false; run();
  assert(!helloRequests && !readRequests && !began && !selected);
  linkReady = true;
  reset(); failHashStartAt = 1; run();
  assert(!began && !selected && failures.back() == lil::ota::Failure::FlashBegin);
  reset(); breakAt = 20000; run();
  assert(hashStarts == 1);
  flash[0] ^= 1;
  breakAt = UINT32_MAX;
  failHashStartAt = 3;
  run();
  assert(hashStarts == 3 && began == 1 && resumed == UINT32_MAX && !selected);
  assert(failures.back() == lil::ota::Failure::FlashBegin);
  reset(); offerCompactRead=true; breakAt=20000; run();
  prefixReadSizes.clear(); breakAt=UINT32_MAX; complete();
  const size_t chunk = FLOW_OPTIMIZED ? 4096 : 1024;
  assert(resumed == 16384 && prefixReadSizes.size() == 16384 / chunk);
  size_t prefixBytes = 0;
  for (const auto size : prefixReadSizes) { assert(size == chunk); prefixBytes += size; }
  assert(prefixBytes == 16384);
  printf("OTA verified resume prefix: %zu reads, %zu bytes, same durable 16384-byte checkpoint\n", prefixReadSizes.size(), prefixBytes);
  reset(); breakAt=20000; run(); prefixReadSizes.clear();
  failPrefixReadAt=1; breakAt=UINT32_MAX; complete();
  assert(began == 2 && resumed == UINT32_MAX); // Failed prefix verification never resumes.
  reset(); breakAt = 20000; run();
  Preferences::failReadAfterCopy = true;
  breakAt = UINT32_MAX; complete();
  Preferences::failReadAfterCopy = false;
  assert(began == 2 && resumed == UINT32_MAX);
  reset(); failOtaBufferAllocation=true; run();
  assert(!began && !selected && states.back()==lil::ota::State::Paused && failures.back()==lil::ota::Failure::FlashBegin);
  lil::ota::Identity identity{};
  identity.pcb=4; identity.protocol=lil::protocol::kVersion;
  memset(identity.version,'x',sizeof(identity.version));
  assert(!lil::ota::validIdentity(identity));
  identity.version[sizeof(identity.version)-1]='\0';
  assert(lil::ota::validIdentity(identity));
  identity.pcb=9; assert(!lil::ota::validIdentity(identity));
  reset(); complete(); assert(began==1 && !values["attempted"].empty());
  assert(readRequestBytes == readRequests * sizeof(lil::ota::Packet));
  assert(otaBufferAllocations == 1);
  assert(writeSizes.size() == (image.size() + 4095) / 4096);
  for (size_t i = 0; i + 1 < writeSizes.size(); ++i) assert(writeSizes[i] == 4096);
  assert(writeSizes.back() == image.size() % 4096);
  printf("Buffered OTA: %zu writes for %zu bytes (previously at least %zu packet writes)\n",
         writeSizes.size(), image.size(), (image.size() + 191) / 192);
  reset(); image.resize(lil::ota::kSlotSize);
  offerCompactRead=true;
  for (size_t i=0;i<image.size();++i) image[i]=uint8_t(i*23+11);
  offer.imageSize=image.size();
  mbedtls_sha256_context fullHash;
  mbedtls_sha256_update(&fullHash,image.data(),image.size()); mbedtls_sha256_finish(&fullHash,offer.sha256);
  complete(); assert(writeSizes.size()==image.size()/4096 && otaBufferAllocations==1);
  printf("OTA full-slot pull: %zu requests, %zu bytes across read requests\n", readRequests, readRequestBytes);
  assert(readRequests == (image.size() + lil::ota::kBlockSize - 1) / lil::ota::kBlockSize);
  assert(readRequestBytes == readRequests * lil::ota::kCompactReadPacketSize);
  printf("OTA full-slot client: %zu bytes, %zu sector writes, one existing 4096-byte buffer\n", image.size(), writeSizes.size());
  // An interruption with a partly filled RAM sector must resume from the
  // preceding durable checkpoint, never from the acknowledged RAM tail.
  reset(); breakAt=21000; run(); assert(aborted && cursor == 20480 && lastStatusOffset == 16384);
  breakAt=UINT32_MAX; complete(); assert(resumed==16384);
  reset(); failCheckpointSave=true; run();
  assert(aborted && cursor == 16384 && lastStatusOffset == 0 && failures.back() == lil::ota::Failure::FlashWrite);
  failCheckpointSave=false; complete(); assert(began == 2 && resumed == UINT32_MAX);

  reset(); readDelayMs=600; complete(); assert(testTime > 180000 && testTime < 600000);
  reset(); readDelayMs=2000; run();
  assert(aborted && !selected && failures.back()==lil::ota::Failure::SessionTimeout);
  readDelayMs=0; complete(); assert(resumed > 0);
  reset(); breakAt=20000; run(); assert(aborted&&!selected);
  breakAt=UINT32_MAX; complete(); assert(resumed==16384 && began==1);
  reset(); breakAt=20000; run(); flash[10]^=1; breakAt=UINT32_MAX; complete(); assert(began==2 && resumed==UINT32_MAX);
  reset(); signatureValid=false; run(); assert(!began&&!selected && states.back()==lil::ota::State::Rejected && failures.back()==lil::ota::Failure::ManifestInvalid);
  reset(); offer.pcb=3; run(); assert(!began&&!selected);
  reset(); offer.imageSize = lil::ota::kSlotSize + 1; run();
  assert(!began && !selected && failures.back() == lil::ota::Failure::ManifestInvalid);
  for (uint8_t pcb : {3, 4}) {
    const uint16_t minimum = pcb == 4 ? 2800 : 3350;
    reset(); kHardware.pcbVersion=pcb; offer.pcb=pcb;
    run(minimum - 1);
    assert(!began&&!selected && states.back()==lil::ota::State::LowBattery && failures.back()==lil::ota::Failure::LowBattery);
    reset(); kHardware.pcbVersion=pcb; offer.pcb=pcb;
    updateBattery.millivolts=minimum;
    bool restarted=false; try { run(minimum); } catch(Restart&) { restarted=true; }
    assert(restarted && selected); // Equality is accepted at start and during transfer.
    reset(); kHardware.pcbVersion=pcb; offer.pcb=pcb;
    updateBattery.millivolts=minimum - 1;
    const auto measured = run(minimum);
    assert(measured.valid && measured.millivolts == minimum - 1);
    assert(began && aborted && !selected);
    if (minimum - 1 < SENSOR_LOW_BATTERY_PAUSE_MV) assert(states.empty());
    else assert(states.back()==lil::ota::State::LowBattery);
  }
  reset(); failWrite=true; run(); assert(aborted&&!selected && failures.back()==lil::ota::Failure::FlashWrite);
  reset(); failEnd=true; run(); assert(!selected && states.back()==lil::ota::State::Rejected && failures.back()==lil::ota::Failure::ImageValidation);
  reset(); offer.sha256[0]^=1; run(); assert(aborted&&!selected && failures.back()==lil::ota::Failure::DigestMismatch);
  reset(); bootState=ESP_OTA_IMG_PENDING_VERIFY; beginOtaBootGuard();
  try {finishOtaBootGuard();} catch(Restart&) {} assert(rolledBack&&!bootConfirmed);
  reset(); bootState=ESP_OTA_IMG_PENDING_VERIFY; beginOtaBootGuard(); offerEnabled=false;
  Preferences p; p.putUInt("attempted",lil::ota::kRelease); run(); assert(bootConfirmed&&!otaBootPending());
  reset(); bootState=ESP_OTA_IMG_PENDING_VERIFY; beginOtaBootGuard();
  run(); assert(otaBootPending() && !bootConfirmed && !began);
  try {finishOtaBootGuard();} catch(Restart&) {} assert(rolledBack);
  puts("OTA production client: transfer, resume, corrupt checkpoint, rejection, low battery, flash failure and boot guard passed");
  reset(); bootState=ESP_OTA_IMG_PENDING_VERIFY; beginOtaBootGuard();
  assert(!confirmOtaBootAfterContact());
  p.putUInt("attempted",lil::ota::kRelease);
  assert(confirmOtaBootAfterContact() && bootConfirmed && !otaBootPending());
  assert(!began && states.empty()); // No OTA request on a battery-only wake.

  // Full 1024-byte LargePacket OTA transfer succeeds cleanly.
  reset(); offerCompactRead=true; offerLargeBlock=true;
  complete();
  assert(largeRequests == (image.size() + lil::ota::kLargeBlockSize - 1) / lil::ota::kLargeBlockSize);
  assert(readRequests == 0);

  // Mid-session LargePacket transport loss automatically falls back to 192-byte
  // blocks at the failing offset and completes in the same wake.
  reset(); offerCompactRead=true; offerLargeBlock=true; largeFailAt=20480;
  complete();
  assert(largeRequests == 21 && readRequests > 0 && !aborted);

  // Mid-session station reboot (single Op::Idle) triggers one bounded Hello
  // re-handshake and finishes seamlessly in the same wake.
  reset(); offerCompactRead=true; offerLargeBlock=true; idleOnceAt=20480;
  complete();
  assert(helloRequests == 2 && !aborted);

  // Mid-session station cancellation (Op::Idle followed by Idle on Hello) stops cleanly.
  reset(); offerCompactRead=true; offerLargeBlock=true; idleCancelAt=20480;
  run();
  assert(aborted && !selected && helloRequests == 2);

  // V4 ADC divider MOSFET power-leak guard: aborting between battery measurement
  // start (57344) and finish (65536) MUST turn off ADC power via AdcMeasurementGuard.
  for (bool large : {false, true}) {
    reset();
    offerCompactRead = true;
    offerLargeBlock = large;
    adcPowerActive = false;
    breakAt = 59392;
    run();
    assert(aborted && !selected && !adcPowerActive);
  }
  // Same guarantee when aborted by station cancel between 57344 and 65536.
  reset();
  offerCompactRead = true;
  offerLargeBlock = true;
  adcPowerActive = false;
  idleCancelAt = 59392;
  run();
  assert(aborted && !selected && !adcPowerActive);

  // Mid-resume superseded by a newer release: client must discard the old
  // checkpoint cleanly and flash the newer image from offset 0.
  reset();
  offerCompactRead = true;
  offerLargeBlock = true;
  breakAt = 24000;
  run();
  assert(aborted && !selected && cursor >= 16384);
  // Station now serves release + 2 with different contents and size.
  std::vector<uint8_t> imageV2(74500);
  for (size_t i = 0; i < imageV2.size(); ++i) imageV2[i] = uint8_t((i * 29 + 7) & 0xFF);
  image = imageV2;
  offer.release = lil::ota::kRelease + 2;
  offer.imageSize = static_cast<uint32_t>(image.size());
  strcpy(offer.version, "4.0.2");
  mbedtls_sha256_context hashV2;
  mbedtls_sha256_init(&hashV2);
  mbedtls_sha256_update(&hashV2, image.data(), image.size());
  mbedtls_sha256_finish(&hashV2, offer.sha256);
  breakAt = UINT32_MAX;
  aborted = selected = false;
  resumed = UINT32_MAX;
  complete();
  assert(began == 2 && resumed == UINT32_MAX && !adcPowerActive);

  // Sequential multi-update lifecycle: complete release +1, confirm boot, then apply release +2.
  reset();
  offerCompactRead = true;
  offerLargeBlock = true;
  complete();
  assert(began == 1 && !adcPowerActive);
  // Simulate booting the new firmware and confirming trial boot.
  bootState = ESP_OTA_IMG_PENDING_VERIFY;
  beginOtaBootGuard();
  offerEnabled = false;
  Preferences confirmPrefs;
  confirmPrefs.putUInt("attempted", lil::ota::kRelease);
  run();
  assert(bootConfirmed && !otaBootPending());
  // Now station stages release +3; client pulls and flashes it completely.
  std::vector<uint8_t> imageV3(81920);
  for (size_t i = 0; i < imageV3.size(); ++i) imageV3[i] = uint8_t((i * 31 + 13) & 0xFF);
  image = imageV3;
  offer.release = lil::ota::kRelease + 3;
  offer.imageSize = static_cast<uint32_t>(image.size());
  strcpy(offer.version, "4.0.3");
  mbedtls_sha256_context hashV3;
  mbedtls_sha256_init(&hashV3);
  mbedtls_sha256_update(&hashV3, image.data(), image.size());
  mbedtls_sha256_finish(&hashV3, offer.sha256);
  offerEnabled = true;
  selected = aborted = false;
  complete();
  assert(began == 2 && !adcPowerActive);
  puts("OTA client: ADC leak guard, superseded resume and sequential multi-update passed");
}
