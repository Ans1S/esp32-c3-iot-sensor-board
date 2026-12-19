#ifdef NDEBUG
#error "Concurrency stress assertions must be enabled"
#endif
#include <ArduinoJson.h>
#include <esp_timer.h>
#include <mbedtls/sha256.h>
#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

#include "filesystem_guard.h"
#include "history_binary.h"
#include "ota_service.h"
#include "paged_history.h"
#include "recording_archive.h"
#include "sensor_registry.h"

bool lil::ota::verifyManifest(const lil::ota::Manifest& manifest) {
  return validManifest(manifest);
}

namespace {

uint8_t otaPatternByte(uint32_t release, uint8_t pcb, size_t offset) {
  const uint32_t mix = release * 131U + uint32_t(pcb) * 17U + static_cast<uint32_t>(offset) * 7U;
  return static_cast<uint8_t>((mix ^ (mix >> 8)) & 0xFFU);
}

std::vector<uint8_t> makeOtaImage(uint32_t release, uint8_t pcb, size_t size) {
  std::vector<uint8_t> image(size);
  for (size_t i = 0; i < size; ++i) {
    image[i] = otaPatternByte(release, pcb, i);
  }
  return image;
}

bool stageOta(station::OtaService& service, uint8_t pcb, uint32_t release, size_t size) {
  using namespace lil::ota;
  const auto image = makeOtaImage(release, pcb, size);
  Manifest manifest{};
  manifest.magic = kPackageMagic;
  manifest.format = 1;
  manifest.pcb = pcb;
  manifest.protocol = lil::protocol::kVersion;
  manifest.imageSize = static_cast<uint32_t>(image.size());
  manifest.release = release;
  manifest.signatureSize = 1;
  std::snprintf(manifest.version, sizeof(manifest.version), "4.5.%u",
                static_cast<unsigned>(release - kRelease));
  mbedtls_sha256_context hash;
  mbedtls_sha256_init(&hash);
  mbedtls_sha256_starts(&hash, 0);
  mbedtls_sha256_update(&hash, image.data(), image.size());
  mbedtls_sha256_finish(&hash, manifest.sha256);
  mbedtls_sha256_free(&hash);

  std::vector<uint8_t> package(sizeof(manifest) + image.size());
  std::memcpy(package.data(), &manifest, sizeof(manifest));
  std::memcpy(package.data() + sizeof(manifest), image.data(), image.size());

  String err;
  if (!service.startUpload(nullptr, err)) return false;
  for (size_t off = 0; off < package.size(); off += 1373) {
    if (!service.upload(package.data() + off, std::min(size_t(1373), package.size() - off))) {
      service.abortUpload();
      return false;
    }
  }
  return service.finishUpload(err);
}

void stressOtaDualCore() {
  using namespace lil::ota;
  {
    std::lock_guard<std::mutex> lock(testPreferencesMutex);
    testPreferencesMap.clear();
  }
  {
    std::lock_guard<std::mutex> lock(stagingFlashMutex);
    std::fill(stagingFlash.begin(), stagingFlash.end(), 0xff);
  }

  station::OtaService service;
  assert(service.begin());

  const uint8_t macs[4][6] = {
      {2, 10, 0, 0, 0, 1},  // V3a
      {2, 10, 0, 0, 0, 2},  // V3b
      {2, 10, 0, 0, 0, 3},  // V4a
      {2, 10, 0, 0, 0, 4},  // V4b
  };
  const uint8_t pcbs[4] = {3, 3, 4, 4};

  auto makeHello = [](uint32_t nonce, uint8_t pcb) {
    Packet req{};
    req.header.sequence = static_cast<uint16_t>(nonce & 0xFFFFU);
    req.payload.nonce = nonce;
    req.payload.op = Op::Hello;
    req.payload.state = State::Success;
    Identity id{};
    id.release = kRelease;
    id.pcb = pcb;
    id.protocol = lil::protocol::kVersion;
    std::strcpy(id.version, kVersion);
    req.payload.size = sizeof(id);
    std::memcpy(req.payload.data, &id, sizeof(id));
    return req;
  };

  // Register all 4 nodes before concurrent stress begins.
  for (size_t i = 0; i < 4; ++i) {
    Packet resp{};
    assert(service.respond(macs[i], makeHello(static_cast<uint32_t>(100 + i), pcbs[i]), resp));
  }

  std::atomic<bool> adminDone{false};
  std::atomic<size_t> verifiedSmallBlocks{0};
  std::atomic<size_t> verifiedLargeBlocks{0};
  std::atomic<size_t> offersReceived{0};

  // Core 1 simulator: repeatedly stages multi-update releases, cancels, aborts, reads JSON/errors.
  std::thread adminThread([&]() {
    for (uint32_t step = 1; step <= 14; ++step) {
      const uint8_t pcb = (step & 1U) ? 3 : 4;
      const uint32_t rel = kRelease + step;
      const size_t imgSize = 36000 + (step % 4) * 3500;  // Crosses 32 KiB chunk boundary!
      assert(stageOta(service, pcb, rel, imgSize));

      for (int j = 0; j < 4; ++j) {
        JsonDocument doc;
        service.json(doc.to<JsonObject>());
        assert(doc["dualSlot"] == true);
        (void)service.uploadError();
        testMillis.fetch_add(1600, std::memory_order_relaxed);
        std::this_thread::yield();
      }
      if (step % 5 == 0) {
        String err;
        if (service.startUpload(nullptr, err)) {
          const uint8_t junk[32]{};
          (void)service.upload(junk, sizeof(junk));
          service.abortUpload();
        }
      }
      if (step % 6 == 0) {
        (void)service.cancel(pcb);
        (void)service.retryNode(macs[pcb == 3 ? 0 : 2]);
      }
    }
    adminDone.store(true, std::memory_order_release);
  });

  // Core 0 simulator: continuously drives ESP-NOW needsHello / Hello / Read / LargeRead / Status.
  std::thread radioThread([&]() {
    uint32_t nonce = 1000;
    uint32_t offeredRelease[4]{};
    uint32_t offeredSize[4]{};
    uint32_t activeNonce[4]{};
    uint32_t nextOffset[4]{};
    LargePacket wireBuf{};

    while (!adminDone.load(std::memory_order_acquire) ||
           (verifiedSmallBlocks.load() + verifiedLargeBlocks.load() < 200)) {
      for (size_t i = 0; i < 4; ++i) {
        (void)service.needsHello(macs[i]);
        if (activeNonce[i] == 0) {
          ++nonce;
          Packet resp{};
          if (service.respond(macs[i], makeHello(nonce, pcbs[i]), resp) &&
              resp.payload.op == Op::Offer && resp.payload.size == sizeof(Manifest)) {
            Manifest m{};
            std::memcpy(&m, resp.payload.data, sizeof(m));
            assert(m.pcb == pcbs[i] && m.release > kRelease && m.imageSize > 0);
            offeredRelease[i] = m.release;
            offeredSize[i] = m.imageSize;
            activeNonce[i] = nonce;
            nextOffset[i] = 0;
            offersReceived.fetch_add(1, std::memory_order_relaxed);
          }
        } else {
          const bool useLarge = (nextOffset[i] & 1024U) != 0;
          Packet req{};
          req.header.sequence = static_cast<uint16_t>((nonce + nextOffset[i]) & 0xFFFFU);
          req.payload.nonce = activeNonce[i];
          req.payload.op = Op::Read;
          req.payload.offset = nextOffset[i];
          req.payload.size = useLarge ? kLargeBlockSize : kBlockSize;

          if (useLarge) {
            const size_t len = service.respondWire(
                macs[i], req, reinterpret_cast<uint8_t*>(&wireBuf), sizeof(wireBuf));
            if (len > 0 && wireBuf.payload.op == Op::Data) {
              assert(wireBuf.payload.offset == nextOffset[i]);
              assert(wireBuf.payload.size > 0 && wireBuf.payload.size <= kLargeBlockSize);
              for (size_t b = 0; b < wireBuf.payload.size; ++b) {
                const uint8_t expected = otaPatternByte(offeredRelease[i], pcbs[i],
                                                        nextOffset[i] + b);
                assert(wireBuf.payload.data[b] == expected);
              }
              nextOffset[i] += wireBuf.payload.size;
              verifiedLargeBlocks.fetch_add(1, std::memory_order_relaxed);
              if (nextOffset[i] >= offeredSize[i]) activeNonce[i] = 0;
            } else if (len > 0 && wireBuf.payload.op == Op::Idle) {
              activeNonce[i] = 0;
            }
          } else {
            Packet resp{};
            if (service.respond(macs[i], req, resp)) {
              if (resp.payload.op == Op::Data) {
                assert(resp.payload.offset == nextOffset[i]);
                assert(resp.payload.size > 0 && resp.payload.size <= kBlockSize);
                for (size_t b = 0; b < resp.payload.size; ++b) {
                  const uint8_t expected = otaPatternByte(offeredRelease[i], pcbs[i],
                                                          nextOffset[i] + b);
                  assert(resp.payload.data[b] == expected);
                }
                nextOffset[i] += resp.payload.size;
                verifiedSmallBlocks.fetch_add(1, std::memory_order_relaxed);
                if (nextOffset[i] >= offeredSize[i]) activeNonce[i] = 0;
              } else if (resp.payload.op == Op::Idle) {
                activeNonce[i] = 0;
              }
            }
          }
        }
      }
      std::this_thread::yield();
      if (adminDone.load(std::memory_order_acquire) && offersReceived.load() > 0 &&
          (verifiedSmallBlocks.load() + verifiedLargeBlocks.load() >= 40)) {
        break;
      }
    }
  });

  adminThread.join();
  radioThread.join();
  assert(offersReceived.load() > 0);
  assert(verifiedSmallBlocks.load() + verifiedLargeBlocks.load() > 0);
  printf("Concurrency stress [OtaService]: %zu offers, %zu small + %zu large blocks verified byte-exact across 14 releases\n",
         offersReceived.load(), verifiedSmallBlocks.load(), verifiedLargeBlocks.load());
}

void stressPagedHistoryDualCore() {
  using namespace lil::protocol;
  station::SensorConfig configs[station::kMaxSensors]{};
  for (size_t i = 0; i < 2; ++i) {
    configs[i].occupied = configs[i].provisioned = true;
    configs[i].mac[0] = 2;
    configs[i].mac[5] = static_cast<uint8_t>(i + 1);
    configs[i].sleepSeconds = 1;
    configs[i].environmentalSensorType = EnvironmentalSensorType::kBme280;
  }

  assert(station::pagedHistory.begin(true));
  station::pagedHistory.configure(configs, station::kMaxSensors);

  constexpr uint32_t kBaseEpoch = 1792886400U;
  constexpr uint32_t kTotalRows = 600;
  std::atomic<bool> writerDone{false};
  std::atomic<size_t> completedStreams{0};
  std::atomic<size_t> totalStreamedPoints{0};

  // Core 0 writer: continuously appends and flushes across both nodes.
  std::thread writer([&]() {
    TelemetryPayload payload{};
    payload.sensorType = EnvironmentalSensorType::kBme280;
    payload.capabilities = kTemperature | kBattery;
    for (uint32_t r = 1; r <= kTotalRows; ++r) {
      payload.temperatureC = 20.0F + float(r % 100) * 0.1F;
      payload.batteryMillivolts = static_cast<uint16_t>(3700 + (r % 400));
      for (size_t n = 0; n < 2; ++n) {
        assert(station::pagedHistory.append(configs[n].mac, kBaseEpoch + r, payload, 1));
      }
      if (r % 29 == 0) {
        assert(station::pagedHistory.flush(configs[r & 1U].mac));
      }
      if (r % 7 == 0) std::this_thread::yield();
    }
    assert(station::pagedHistory.flush(configs[0].mac));
    assert(station::pagedHistory.flush(configs[1].mac));
    writerDone.store(true, std::memory_order_release);
  });

  // Core 1 HTTP reader: repeatedly streams binary WCH2 chunks with yields between chunks.
  std::thread reader([&]() {
    alignas(4) uint8_t scratch[320];  // Forces multiple chunks per stream!
    size_t iter = 0;
    while (!writerDone.load(std::memory_order_acquire) || iter < 40) {
      const size_t node = iter & 1U;
      ++iter;
      const auto snap = station::pagedHistory.info(configs[node].mac);
      if (snap.points == 0) {
        std::this_thread::yield();
        continue;
      }
      struct VerifyCtx {
        uint32_t prevTs = 0;
        uint32_t firstTs = 0;
        uint32_t count = 0;
      } ctx;
      auto emit = [](const uint8_t* data, size_t len, void* raw) -> bool {
        auto* c = static_cast<VerifyCtx*>(raw);
        size_t off = 0;
        while (off < len) {
          assert(off + sizeof(station::BinaryHistoryChunkHeader) <= len);
          station::BinaryHistoryChunkHeader ch{};
          std::memcpy(&ch, data + off, sizeof(ch));
          off += sizeof(ch);
          const size_t rsz = station::wireHistoryRowSize(ch.kind);
          assert(rsz > 0 && off + size_t(ch.count) * rsz <= len);
          for (uint16_t k = 0; k < ch.count; ++k, off += rsz) {
            uint32_t ts = 0;
            std::memcpy(&ts, data + off, sizeof(ts));
            if (c->count == 0) c->firstTs = ts;
            else assert(ts > c->prevTs);
            c->prevTs = ts;
            ++c->count;
          }
        }
        assert(off == len);
        std::this_thread::yield();
        return true;
      };
      const auto res = station::pagedHistory.streamBinary(
          configs[node].mac, 0, snap.newest, snap.oldest, 0,
          scratch, sizeof(scratch), emit, &ctx);
      if (res.ok) {
        assert(!res.stale && !res.readError && res.nextAfter == 0);
        assert(res.count == ctx.count);
        // Every consecutive timestamp from snap.oldest..snap.newest must be present (zero gaps!).
        assert(ctx.firstTs == snap.oldest && ctx.prevTs == snap.newest);
        assert(ctx.count == (snap.newest - snap.oldest + 1));
        completedStreams.fetch_add(1, std::memory_order_relaxed);
        totalStreamedPoints.fetch_add(ctx.count, std::memory_order_relaxed);
      } else {
        // Only a concurrent rollover/stale snapshot is acceptable; never readError.
        assert(res.stale && !res.readError);
      }
      if (writerDone.load(std::memory_order_acquire) && completedStreams.load() >= 20) break;
    }
  });

  writer.join();
  reader.join();
  assert(completedStreams.load() >= 10);
  printf("Concurrency stress [PagedHistory::streamBinary]: %zu complete streams, %zu gap-free points verified\n",
         completedStreams.load(), totalStreamedPoints.load());
}

void stressRecordingArchiveDualCore() {
  using namespace lil;
  const uint8_t mac[6] = {2, 20, 30, 40, 50, 60};
  station::RecordingArchive archive;
  assert(archive.begin());

  constexpr uint64_t kSession = 777ULL;
  constexpr uint32_t kTotal = 200;
  constexpr size_t kWidth = recording::size(protocol::EnvironmentalSensorType::kLsm6dsox);
  std::atomic<bool> writerDone{false};
  std::atomic<size_t> readerPolls{0};

  auto makeRow = [](uint32_t i) {
    protocol::TelemetryPayload p{};
    p.sensorType = protocol::EnvironmentalSensorType::kLsm6dsox;
    p.capabilities = protocol::kMotion;
    p.motion.accelerationG[0] = float(i) * 0.005F;
    p.motion.accelerationG[2] = 1.0F;
    return recording::encode(kSession, i * 50, p);
  };

  std::thread writer([&]() {
    uint32_t i = 0;
    while (i < kTotal) {
      if ((i % 24) == 0) {
        // Single-record upload path.
        recording::Upload up{};
        up.totalRecords = kTotal;
        up.durationMs = kTotal * 50;
        up.sessionEpochMs = 1700000000000ULL;
        up.record = makeRow(i);
        assert(archive.append(mac, up));
        ++i;
      } else {
        // Batch upload path (up to 8 records at once + occasional replay).
        const uint8_t count = static_cast<uint8_t>(std::min<uint32_t>(8, kTotal - i));
        recording::BatchUploadHeader hdr{};
        hdr.totalRecords = kTotal;
        hdr.durationMs = kTotal * 50;
        hdr.sessionEpochMs = 1700000000000ULL;
        hdr.type = protocol::EnvironmentalSensorType::kLsm6dsox;
        hdr.recordCount = count;
        hdr.recordWidth = static_cast<uint16_t>(kWidth);
        uint8_t packed[8 * kWidth]{};
        for (uint8_t k = 0; k < count; ++k) {
          const auto rec = makeRow(i + k);
          std::memcpy(packed + size_t(k) * kWidth, &rec, kWidth);
        }
        assert(archive.appendBatch(mac, hdr, packed, size_t(count) * kWidth));
        if ((i % 16) == 0) {
          // Idempotent batch replay while reader is active.
          assert(archive.appendBatch(mac, hdr, packed, size_t(count) * kWidth));
        }
        i += count;
      }
      testTimeUs.fetch_add(25000, std::memory_order_relaxed);
      std::this_thread::yield();
    }
    writerDone.store(true, std::memory_order_release);
  });

  std::thread reader([&]() {
    uint32_t lastSeenStored = 0;
    recording::Record buf[32]{};
    while (!writerDone.load(std::memory_order_acquire) || readerPolls.load() < 30) {
      (void)archive.freeBytes();
      const auto sessions = archive.list(mac);
      if (!sessions.empty()) {
        assert(sessions.size() == 1 && !sessions[0].readError);
        assert(sessions[0].stored >= lastSeenStored);
        lastSeenStored = sessions[0].stored;
        uint32_t offset = lastSeenStored > 16 ? lastSeenStored - 16 : 0;
        station::RecordingInfo info{};
        const size_t n = archive.read(mac, kSession, offset, buf, 32, info);
        assert(!info.readError);
        for (size_t k = 0; k < n; ++k) {
          assert(recording::valid(buf[k]));
          assert(buf[k].session == kSession);
          assert((buf[k].sampleMs % 50) == 0);
        }
      }
      readerPolls.fetch_add(1, std::memory_order_relaxed);
      std::this_thread::yield();
      if (writerDone.load(std::memory_order_acquire) && lastSeenStored == kTotal) break;
    }
  });

  writer.join();
  reader.join();
  const auto finalList = archive.list(mac);
  assert(finalList.size() == 1 && finalList[0].stored == kTotal && !finalList[0].readError);
  assert(archive.remove(mac, kSession));
  printf("Concurrency stress [RecordingArchive]: %u rows written (single+batch) across %zu concurrent reader polls\n",
         kTotal, readerPolls.load());
}

void stressAtomicBatchSlotPool() {
  // Mirrors EspNowGateway::batchRxBusy_[4] / batchPersistBusy_[4] lock-free slot ownership.
  constexpr size_t kSlots = 4;
  constexpr size_t kIterationsPerProducer = 20000;
  struct SlotPayload {
    uint32_t producer = 0;
    uint32_t seq = 0;
    uint32_t checksum = 0;
  };
  SlotPayload slots[kSlots]{};
  std::atomic<bool> busy[kSlots]{};
  std::mutex queueMtx;
  std::queue<uint8_t> queue;
  std::atomic<size_t> produced{0}, consumed{0}, poolFullDrops{0};
  std::atomic<bool> producersDone{false};

  auto producerFn = [&](uint32_t id) {
    for (uint32_t seq = 1; seq <= kIterationsPerProducer; ++seq) {
      int claimed = -1;
      for (size_t s = 0; s < kSlots; ++s) {
        bool expected = false;
        if (busy[s].compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
          claimed = static_cast<int>(s);
          break;
        }
      }
      if (claimed < 0) {
        poolFullDrops.fetch_add(1, std::memory_order_relaxed);
        std::this_thread::yield();
        continue;
      }
      slots[claimed].producer = id;
      slots[claimed].seq = seq;
      slots[claimed].checksum = (id * 2654435761U) ^ (seq * 40503U);
      {
        std::lock_guard<std::mutex> lock(queueMtx);
        queue.push(static_cast<uint8_t>(claimed));
      }
      produced.fetch_add(1, std::memory_order_relaxed);
    }
  };

  std::thread p1(producerFn, 1);
  std::thread p2(producerFn, 2);
  std::thread consumer([&]() {
    while (true) {
      uint8_t idx = 0xFF;
      {
        std::lock_guard<std::mutex> lock(queueMtx);
        if (!queue.empty()) {
          idx = queue.front();
          queue.pop();
        }
      }
      if (idx != 0xFF) {
        assert(idx < kSlots);
        const auto& s = slots[idx];
        assert(s.checksum == ((s.producer * 2654435761U) ^ (s.seq * 40503U)));
        busy[idx].store(false, std::memory_order_release);
        consumed.fetch_add(1, std::memory_order_relaxed);
      } else if (producersDone.load(std::memory_order_acquire)) {
        std::lock_guard<std::mutex> lock(queueMtx);
        if (queue.empty()) break;
      } else {
        std::this_thread::yield();
      }
    }
  });

  p1.join();
  p2.join();
  producersDone.store(true, std::memory_order_release);
  consumer.join();

  assert(produced.load() == consumed.load() && produced.load() > 0);
  for (size_t s = 0; s < kSlots; ++s) {
    assert(!busy[s].load(std::memory_order_acquire));
  }
  printf("Concurrency stress [Atomic 4-slot pool]: %zu produced == %zu consumed, %zu bounded drops, 0 leaks\n",
         produced.load(), consumed.load(), poolFullDrops.load());
}

}  // namespace

int main() {
  stressOtaDualCore();
  stressPagedHistoryDualCore();
  stressRecordingArchiveDualCore();
  stressAtomicBatchSlotPool();
  puts("All dual-core concurrency & race-condition stress tests passed");
  return 0;
}
