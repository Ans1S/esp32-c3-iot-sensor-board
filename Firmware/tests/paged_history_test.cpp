#ifdef NDEBUG
#error "Regression assertions must be enabled"
#endif
#include <cassert>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <vector>
#include <LittleFS.h>
#include <esp_heap_caps.h>
#include "paged_history.h"
#include "history_binary.h"
#include "sensor_registry.h"
#include "filesystem_guard.h"

int64_t testTimeUs = 0;
void testRadioTick() { ++testMillis; }
namespace {
constexpr uint32_t epoch = 1792886400;
station::SensorConfig configs[station::kMaxSensors];
void configure(size_t count, uint32_t interval = 1) {
  for (size_t i = 0; i < station::kMaxSensors; ++i) {
    configs[i] = {};
    configs[i].occupied = configs[i].provisioned = i < count;
    configs[i].mac[0] = 2; configs[i].mac[5] = i + 1;
    configs[i].sleepSeconds = interval;
    configs[i].environmentalSensorType = lil::protocol::EnvironmentalSensorType::kBme280;
  }
}
void clearFiles() {
  for (const auto& entry : std::filesystem::directory_iterator(NORMAL_HISTORY_MOUNT_PATH))
    std::filesystem::remove(entry.path());
  LittleFS.extraUsed = 0;
}
std::vector<station::NormalHistoryPoint> read(station::PagedHistory& store, size_t index,
                                            uint32_t ceiling = 0) {
  const auto before = store.info(configs[index].mac);
  std::vector<station::NormalHistoryPoint> result;
  station::NormalHistoryPoint batch[37];
  uint32_t after = 0;
  bool stale, error;
  while (true) {
    const auto count = store.read(configs[index].mac, after, ceiling ? ceiling : before.newest,
                                 before.oldest, batch, 37, stale, error);
    assert(!stale && !error);
    if (!count) break;
    result.insert(result.end(), batch, batch + count);
    after = batch[count - 1].timestamp;
  }
  return result;
}
}
int main() {
  using namespace lil::protocol;
  // A long-idle archive reserve must not revive when 32-bit millis wraps.
  testTimeUs = 100000;
  station::noteArchiveWork();
  assert(station::historyWorkspaceReserve() == 320U * 1024U);
  testTimeUs += 60000LL * 1000;
  assert(station::historyWorkspaceReserve() == 256U * 1024U);
  testTimeUs += (uint64_t(UINT32_MAX) + 1) * 1000;
  assert(station::historyWorkspaceReserve() == 256U * 1024U);
  clearFiles(); configure(1);
  {
    station::PagedHistory imported;
    assert(imported.begin(true));
    imported.configure(configs, station::kMaxSensors);
    station::HistorySample legacy{};
    legacy.sensorType = static_cast<uint8_t>(EnvironmentalSensorType::kBme280);
    legacy.capabilities = kTemperature | kBattery;
    legacy.temperatureCentiC = 2125;
    legacy.batteryMillivolts = 3805;
    assert(!imported.appendLegacy(configs[0].mac, legacy, 1));
    legacy.timestamp = epoch;
    assert(imported.appendLegacy(configs[0].mac, legacy, 1));
    assert(imported.flush(configs[0].mac));
    const auto samples = read(imported, 0);
    assert(samples.size() == 1 && samples[0].telemetry.temperatureC == 21.25F);
    assert(samples[0].telemetry.batteryMillivolts == 3805);
  }
  clearFiles();
  station::PagedHistory history;
  assert(history.begin(true)); history.configure(configs, station::kMaxSensors);
  TelemetryPayload value{};
  value.sensorType = EnvironmentalSensorType::kBme280;
  value.capabilities = kTemperature | kBattery;
  value.temperatureC = 21.25F; value.batteryMillivolts = 3805;
  assert(history.append(configs[0].mac, epoch, value, 1));
  assert(history.info(configs[0].mac).pendingPoints == 1);
  assert(read(history, 0).at(0).telemetry.batteryMillivolts == 3805);
  testMillis = 31000;
  history.flushDue();
  assert(history.info(configs[0].mac).durablePoints == 1);
  // A fixed snapshot ceiling excludes measurements appended during pagination.
  for (uint32_t i = 1; i <= 201; ++i) assert(history.append(configs[0].mac, epoch + i, value, 1));
  assert(history.flush(configs[0].mac));
  assert(read(history, 0, epoch + 100).size() == 101);
  assert(read(history, 0).size() == 202);
  // A selected page must retain every row while avoiding per-row seeks.
  station::NormalHistoryPoint measuredPage[80];
  bool pageStale, pageError;
  testFileReadCount = testFileSeekCount = 0;
  assert(history.read(configs[0].mac, 0, epoch + 79, epoch,
                      measuredPage, 80, pageStale, pageError) == 80);
  const size_t pageSeeks = testFileSeekCount;
  assert(!pageStale && !pageError && measuredPage[79].timestamp == epoch + 79);
  printf("History page: %zu file reads and %zu seeks for 80 rows\n", testFileReadCount, pageSeeks);
  assert(testFileReadCount == 8 && pageSeeks == 1);
  testFileReadCount = testFileSeekCount = 0;
  assert(history.read(configs[0].mac, epoch + 10, epoch + 12, epoch,
                      measuredPage, 80, pageStale, pageError) == 2);
  printf("Bounded history window: %zu file reads for two requested rows\n", testFileReadCount);
  assert(!pageStale && !pageError && measuredPage[0].timestamp == epoch + 11 &&
         measuredPage[1].timestamp == epoch + 12);
  assert(testFileReadCount == 2 && testFileSeekCount == 1);
  assert(history.append(configs[0].mac, epoch, value, 1));
  assert(history.info(configs[0].mac).points == 202); // Duplicate radio delivery.
  // A transient header read failure must not delete existing history.
  testFileReadFailAt = testFileReadCount + 1;
  station::PagedHistory headerFailure;
  assert(headerFailure.begin(true));
  headerFailure.configure(configs, station::kMaxSensors);
  assert(!headerFailure.info(configs[0].mac).available);
  assert(!headerFailure.read(configs[0].mac, 0, 0, 0, measuredPage, 80, pageStale, pageError));
  assert(pageError && !pageStale);
  assert(!headerFailure.append(configs[0].mac, epoch + 202, value, 1));
  testFileReadFailAt = 0;
  testFileReadFailAt = testFileReadCount + 2;
  station::PagedHistory rowFailure;
  assert(rowFailure.begin(true));
  rowFailure.configure(configs, station::kMaxSensors);
  assert(!rowFailure.info(configs[0].mac).available);
  testFileReadFailAt = 0;
  station::PagedHistory reboot;
  assert(reboot.begin(true)); reboot.configure(configs, station::kMaxSensors);
  assert(read(reboot, 0).size() == 202);
  assert(read(reboot, 0).back().telemetry.temperatureC == 21.25F);

  // CRC recovery retains the valid prefix, ignores a torn tail, then resumes.
  auto tail = std::filesystem::path();
  for (const auto& entry : std::filesystem::directory_iterator(NORMAL_HISTORY_MOUNT_PATH))
    if (entry.path().filename().string() > tail.filename().string()) tail = entry.path();
  FILE* file = fopen(tail.string().c_str(), "r+b"); assert(file);
  assert(!fseek(file, -1, SEEK_END)); const uint8_t corrupt = 0xa5;
  assert(fwrite(&corrupt, 1, 1, file) == 1); fclose(file);
  station::PagedHistory recovered;
  assert(recovered.begin(true)); recovered.configure(configs, station::kMaxSensors);
  assert(read(recovered, 0).size() == 201);
  assert(recovered.append(configs[0].mac, epoch + 202, value, 1));
  assert(recovered.flush(configs[0].mac));
  assert(read(recovered, 0).size() == 202);

  clearFiles(); configure(1);
  configs[0].environmentalSensorType = EnvironmentalSensorType::kTmp117;
  station::PagedHistory precision;
  assert(precision.begin(true)); precision.configure(configs, station::kMaxSensors);
  value.sensorType = EnvironmentalSensorType::kTmp117; value.temperatureC = 21.123046875F;
  assert(precision.append(configs[0].mac, epoch, value, 1));
  assert(precision.flush(configs[0].mac));
  assert(read(precision, 0).at(0).telemetry.temperatureC == value.temperatureC);
  value.flags = kBatteryReadFailed;
  assert(precision.append(configs[0].mac, epoch + 1, value, 1));
  assert(!(read(precision, 0).back().telemetry.capabilities & kBattery));
  value.flags = kSensorReadFailed;
  assert(precision.append(configs[0].mac, epoch + 2, value, 1));
  assert(read(precision, 0).back().telemetry.live.flags & kLiveGap);
  value = {}; value.sensorType = EnvironmentalSensorType::kLsm6dsox;
  value.capabilities = kMotion; value.motion.accelerationG[0] = 0.123456F;
  assert(precision.append(configs[0].mac, epoch + 3, value, 1));
  assert(precision.flush(configs[0].mac));
  assert(read(precision, 0).back().telemetry.motion.accelerationG[0] == value.motion.accelerationG[0]);

  clearFiles(); configure(station::kMaxSensors);
  station::PagedHistory full;
  assert(full.begin(true)); full.configure(configs, station::kMaxSensors);
  value = {}; value.sensorType = EnvironmentalSensorType::kBme280;
  value.capabilities = kBattery; value.batteryMillivolts = 3805;
  file = fopen(NORMAL_HISTORY_MOUNT_PATH "/saved-recording.bin", "wb"); assert(file);
  const uint8_t sentinel = 0x42; assert(fwrite(&sentinel, 1, 1, file) == 1); fclose(file);
  for (uint32_t row = 0; row < 1400; ++row)
    for (size_t node = 0; node < station::kMaxSensors; ++node)
      assert(full.append(configs[node].mac, epoch + row, value, 1));
  for (size_t node = 0; node < station::kMaxSensors; ++node) {
    assert(full.flush(configs[node].mac));
    const auto info = full.info(configs[node].mac);
    assert(info.points > 900 && info.points < 1400 && info.oldest > epoch);
    assert(info.points <= info.capacityPoints);
    const auto points = read(full, node);
    assert(points.size() == info.points && points.front().timestamp == info.oldest &&
           points.back().timestamp == info.newest && info.newest == epoch + 1399);
  }
  assert(LittleFS.totalBytes() - LittleFS.usedBytes() >= station::PagedHistory::kReserveBytes);
  bool stale, error; station::NormalHistoryPoint batch[2];
  assert(full.read(configs[0].mac, 0, 0, epoch, batch, 2, stale, error) == 0 && stale && !error);
  file = fopen(NORMAL_HISTORY_MOUNT_PATH "/saved-recording.bin", "rb"); assert(file);
  assert(fgetc(file) == sentinel); fclose(file);
  const auto before = full.info(configs[0].mac).points;
  LittleFS.extraUsed = LittleFS.totalBytes();
  for (uint32_t i = 1400; i < 1440; ++i) full.append(configs[0].mac, epoch + i, value, 1);
  assert(full.info(configs[0].mac).writeFailed);
  assert(full.info(configs[0].mac).pendingPoints <= 91);
  assert(full.info(configs[0].mac).dropped > 0);
  assert(full.info(configs[0].mac).points <= before + 91);
  file = fopen(NORMAL_HISTORY_MOUNT_PATH "/saved-recording.bin", "rb"); assert(file);
  assert(fgetc(file) == sentinel); fclose(file);
  LittleFS.extraUsed = 0;
  assert(full.flush(configs[0].mac));
  assert(!full.info(configs[0].mac).writeFailed);
  station::PagedHistory unavailable;
  assert(unavailable.begin(false)); unavailable.configure(configs, station::kMaxSensors);
  assert(!unavailable.append(configs[0].mac, epoch, value, 1));
  assert(!unavailable.info(configs[0].mac).available);

  // At global space pressure pick the oldest page of the largest owner,
  // including retained pages from a sensor that is no longer configured.
  clearFiles(); configure(4);
  testSpiramFreeBytes = 4 * 1024 * 1024;
  station::PagedHistory eviction;
  assert(eviction.begin(true)); eviction.configure(configs, station::kMaxSensors);
  uint32_t nextTime[2] = {epoch, epoch};
  for (size_t owner : {1, 0, 0, 1, 0, 1}) {
    for (size_t row = 0; row < 91; ++row)
      assert(eviction.append(configs[owner].mac, nextTime[owner]++, value, 1));
  }
  configs[1].provisioned = false;
  eviction.configure(configs, station::kMaxSensors);
  const auto retiredFirst = std::filesystem::path(NORMAL_HISTORY_MOUNT_PATH) / "hist2-020000000002-00000001.bin";
  const auto activeFirst = std::filesystem::path(NORMAL_HISTORY_MOUNT_PATH) / "hist2-020000000001-00000002.bin";
  const auto activeSecond = std::filesystem::path(NORMAL_HISTORY_MOUNT_PATH) / "hist2-020000000001-00000003.bin";
  assert(std::filesystem::exists(retiredFirst) && std::filesystem::exists(activeFirst));
  LittleFS.extraUsed = LittleFS.totalBytes() - LittleFS.usedBytes() -
      station::historyWorkspaceReserve() - station::PagedHistory::kPageBytes;
  assert(eviction.append(configs[2].mac, epoch, value, 1) && eviction.flush(configs[2].mac));
  assert(!std::filesystem::exists(retiredFirst) && std::filesystem::exists(activeFirst));
  assert(eviction.append(configs[3].mac, epoch, value, 1) && eviction.flush(configs[3].mac));
  assert(!std::filesystem::exists(activeFirst) && std::filesystem::exists(activeSecond));
  assert(eviction.info(configs[0].mac).durablePoints == 182 &&
         eviction.info(configs[0].mac).oldest == epoch + 91);

  // Refuse allocation under memory pressure, then resume without formatting
  // storage or presenting the rejected sample as a retained measurement.
  clearFiles(); configure(1);
  station::PagedHistory memoryPressure;
  assert(memoryPressure.begin(true)); memoryPressure.configure(configs, station::kMaxSensors);
  testSpiramFreeBytes = 0; testInternalFreeBytes = 32 * 1024;
  assert(!memoryPressure.append(configs[0].mac, epoch, value, 1));
  assert(memoryPressure.info(configs[0].mac).points == 0);
  assert(memoryPressure.info(configs[0].mac).writeFailed && memoryPressure.info(configs[0].mac).dropped == 1);
  testInternalFreeBytes = 1024 * 1024; testHeapAllocationFailures = 1;
  assert(!memoryPressure.append(configs[0].mac, epoch + 1, value, 1));
  assert(memoryPressure.info(configs[0].mac).points == 0);
  assert(memoryPressure.append(configs[0].mac, epoch + 2, value, 1));
  assert(memoryPressure.flush(configs[0].mac));
  assert(read(memoryPressure, 0).size() == 1);
  assert(read(memoryPressure, 0)[0].timestamp == epoch + 2);
  assert(!memoryPressure.info(configs[0].mac).writeFailed);

  // Exercise full PSRAM pages as well as the smaller internal-RAM fallback.
  clearFiles(); configure(1);
  configs[0].environmentalSensorType = EnvironmentalSensorType::kTmp117;
  testSpiramFreeBytes = 4 * 1024 * 1024;
  station::PagedHistory fullBuffers;
  assert(fullBuffers.begin(true)); fullBuffers.configure(configs, station::kMaxSensors);
  value = {}; value.sensorType = EnvironmentalSensorType::kTmp117;
  value.capabilities = kTemperature; value.temperatureC = 21.123046875F;
  for (uint32_t i = 0; i < 127; ++i) assert(fullBuffers.append(configs[0].mac, epoch + i, value, 1));
  assert(fullBuffers.info(configs[0].mac).durablePoints == 126);
  assert(fullBuffers.info(configs[0].mac).pendingPoints == 1);
  value = {}; value.sensorType = EnvironmentalSensorType::kLsm6dsox;
  value.capabilities = kMotion; value.motion.accelerationG[0] = .123456F;
  for (uint32_t i = 127; i < 254; ++i) assert(fullBuffers.append(configs[0].mac, epoch + i, value, 1));
  assert(fullBuffers.flush(configs[0].mac));
  const auto mixed = read(fullBuffers, 0);
  assert(mixed.size() == 254 && mixed[126].telemetry.temperatureC == 21.123046875F);
  assert(mixed[127].telemetry.motion.accelerationG[0] == .123456F);
  assert(mixed.back().timestamp == epoch + 253);

  value = {}; value.sensorType = EnvironmentalSensorType::kTmp117;
  value.capabilities = kTemperature; value.temperatureC = 21.123046875F;
  for (uint32_t i = 254; i < 379; ++i) assert(fullBuffers.append(configs[0].mac, epoch + i, value, 1));
  const auto narrower = fullBuffers.info(configs[0].mac);
  printf("TMP117 after 64-byte rows: %lu pending points out of 125\n",
         static_cast<unsigned long>(narrower.pendingPoints));
  assert(narrower.durablePoints == 254 && narrower.pendingPoints == 125);
  assert(fullBuffers.flush(configs[0].mac));
  assert(read(fullBuffers, 0).size() == 379);
  configs[0].provisioned = false;
  fullBuffers.configure(configs, station::kMaxSensors);
  assert(!fullBuffers.info(configs[0].mac).available);
  configs[0].provisioned = true;
  fullBuffers.configure(configs, station::kMaxSensors);
  const auto reenabled = fullBuffers.info(configs[0].mac);
  assert(reenabled.durablePoints == 379 && reenabled.oldest == epoch && reenabled.newest == epoch + 378);

  // Corruption discovered by an active reader must stop a page with an error.
  tail.clear();
  for (const auto& entry : std::filesystem::directory_iterator(NORMAL_HISTORY_MOUNT_PATH))
    if (tail.empty() || entry.path().filename().string() < tail.filename().string()) tail = entry.path();
  file = fopen(tail.string().c_str(), "r+b"); assert(file);
  assert(!fseek(file, 64 + 10 * 32, SEEK_SET));
  const int oldByte = fgetc(file); assert(oldByte != EOF);
  assert(!fseek(file, -1, SEEK_CUR)); assert(fputc(oldByte ^ 1, file) != EOF); assert(!fclose(file));
  station::NormalHistoryPoint corruptPage[128];
  assert(fullBuffers.read(configs[0].mac, 0, epoch + 8, epoch, corruptPage, 128, stale, error) == 9);
  assert(!error && !stale);
  assert(fullBuffers.read(configs[0].mac, 0, epoch + 253, epoch, corruptPage, 128, stale, error) == 10);
  assert(error && !stale);
  // A short batch can contain complete rows and an unreadable partial row.
  std::filesystem::resize_file(tail, 64 + 10 * 32 + 15);
  assert(fullBuffers.read(configs[0].mac, 0, epoch + 8, epoch, corruptPage, 128, stale, error) == 9);
  assert(!error && !stale);
  assert(fullBuffers.read(configs[0].mac, 0, epoch + 253, epoch, corruptPage, 128, stale, error) == 10);
  assert(error && !stale);
  // A missing second page stops deletion after the first successful unlink.
  std::filesystem::path second;
  for (const auto& entry : std::filesystem::directory_iterator(NORMAL_HISTORY_MOUNT_PATH))
    if (entry.path() != tail && (second.empty() || entry.path() < second)) second = entry.path();
  assert(!second.empty());
  const auto hidden = second.string() + ".hidden";
  std::filesystem::rename(second, hidden);
  assert(!fullBuffers.clear(configs[0].mac));
  assert(!std::filesystem::exists(tail));
  std::filesystem::rename(hidden, second);
  assert(fullBuffers.info(configs[0].mac).durablePoints == 379 - 126);
  assert(fullBuffers.clear(configs[0].mac));
  const auto cleared = fullBuffers.info(configs[0].mac);
  assert(cleared.available && !cleared.points && !cleared.oldest && !cleared.newest);
  assert(fullBuffers.append(configs[0].mac, epoch + 4, value, 1));
  assert(fullBuffers.flush(configs[0].mac));
  const auto afterClear = fullBuffers.info(configs[0].mac);
  assert(afterClear.durablePoints == 1 && afterClear.oldest == epoch + 4 && afterClear.newest == epoch + 4);

  // Two years of hourly samples remain readable across reboot. When the
  // bounded ring eventually fills, the oldest page rolls over and snapshots
  // that depended on that page are rejected rather than silently truncated.
  clearFiles(); configure(1, 3600);
  testSpiramFreeBytes = 4 * 1024 * 1024;
  station::PagedHistory years;
  assert(years.begin(true)); years.configure(configs, station::kMaxSensors);
  value = {}; value.sensorType = EnvironmentalSensorType::kBme280;
  value.capabilities = kTemperature | kBattery; value.temperatureC = 22.25F; value.batteryMillivolts = 3805;
  for (uint32_t i = 0; i < 17520; ++i) assert(years.append(configs[0].mac, epoch + i * 3600, value, 3600));
  assert(years.flush(configs[0].mac));
  auto infoYears = years.info(configs[0].mac);
  assert(infoYears.points == 17520 && infoYears.oldest == epoch && infoYears.newest == epoch + 17519 * 3600);
  station::PagedHistory yearsReboot;
  assert(yearsReboot.begin(true)); yearsReboot.configure(configs, station::kMaxSensors);
  const auto restoredYears = read(yearsReboot, 0);
  assert(restoredYears.size() == 17520 && restoredYears.front().timestamp == epoch &&
         restoredYears.back().timestamp == epoch + 17519 * 3600);
  for (uint32_t i = 17520; i < 24500; ++i) assert(yearsReboot.append(configs[0].mac, epoch + i * 3600, value, 3600));
  assert(yearsReboot.flush(configs[0].mac));
  infoYears = yearsReboot.info(configs[0].mac);
  assert(infoYears.oldest > epoch && infoYears.newest == epoch + 24499 * 3600 && infoYears.points <= infoYears.capacityPoints);
  assert(yearsReboot.read(configs[0].mac, 0, 0, epoch, batch, 2, stale, error) == 0 && stale && !error);
  printf("Long history: 17,520 hourly points recovered after reboot; bounded rollover and stale snapshot passed\n");

  // Binary history streaming (WCH2): single-pass multi-thousand-point stream,
  // mixed kinds, extended sensors, binary-search slicing, stale & CRC checks.
  {
    // First stream the large rolled-over yearsReboot ring in a single pass.
    const auto yInfo = yearsReboot.info(configs[0].mac);
    struct ByteCounter { size_t bytes = 0; size_t chunks = 0; } counter;
    auto countEmit = [](const uint8_t*, size_t n, void* ctx) -> bool {
      auto* c = static_cast<ByteCounter*>(ctx);
      c->bytes += n;
      ++c->chunks;
      return true;
    };
    alignas(4) uint8_t bigScratch[2864];
    auto yres = yearsReboot.streamBinary(configs[0].mac, 0, yInfo.newest, yInfo.oldest, 0,
                                         bigScratch, sizeof(bigScratch), countEmit, &counter);
    assert(yres.ok && !yres.stale && !yres.readError && yres.count == yInfo.points &&
           yres.nextAfter == 0);
    printf("Binary stream (WCH2): %lu points in %zu chunks (%zu bytes, %.1f B/pt)\n",
           static_cast<unsigned long>(yres.count), counter.chunks, counter.bytes,
           double(counter.bytes) / double(yres.count));
    // Expanding a window passes an `until` that falls in the middle of a durable page.
    // Must complete in a single pass with ok=true, stale=false (both non-empty and empty).
    const uint32_t midUntil = yInfo.oldest + 150 * 3600 + 1800;
    counter = {};
    auto midRes = yearsReboot.streamBinary(configs[0].mac, yInfo.oldest + 100 * 3600,
                                           midUntil, yInfo.oldest, 0,
                                           bigScratch, sizeof(bigScratch), countEmit, &counter);
    assert(midRes.ok && !midRes.stale && !midRes.readError && midRes.count == 50 &&
           midRes.nextAfter == 0);
    counter = {};
    auto emptyMidRes = yearsReboot.streamBinary(configs[0].mac, yInfo.oldest + 150 * 3600 + 100,
                                                midUntil, yInfo.oldest, 0,
                                                bigScratch, sizeof(bigScratch), countEmit, &counter);
    assert(emptyMidRes.ok && !emptyMidRes.stale && !emptyMidRes.readError &&
           emptyMidRes.count == 0 && emptyMidRes.nextAfter == 0);
    assert(yearsReboot.clear(configs[0].mac));

    clearFiles(); configure(1, 10);
    testSpiramFreeBytes = 4 * 1024 * 1024;
    station::PagedHistory binHist;
    assert(binHist.begin(true)); binHist.configure(configs, station::kMaxSensors);
    // 1) Env row (BME680)
    TelemetryPayload tEnv{};
    tEnv.sensorType = EnvironmentalSensorType::kBme680;
    tEnv.capabilities = kTemperature | kHumidity | kPressure | kIaq | kGasResistance | kBattery;
    tEnv.temperatureC = 23.45F; tEnv.humidityPercent = 48.20F; tEnv.pressureHpa = 1013.25F;
    tEnv.iaq = 75.5F; tEnv.iaqAccuracy = 3; tEnv.gasResistanceOhms = 123456.0F;
    tEnv.batteryMillivolts = 3920;
    assert(binHist.append(configs[0].mac, epoch + 10, tEnv, 10));
    // 2) Precision temperature row (TMP117)
    TelemetryPayload tTmp{};
    tTmp.sensorType = EnvironmentalSensorType::kTmp117;
    tTmp.capabilities = kTemperature | kBattery;
    tTmp.temperatureC = 21.123046875F; tTmp.batteryMillivolts = 3850;
    assert(binHist.append(configs[0].mac, epoch + 20, tTmp, 10));
    // 3) Motion row (LSM6DSOX)
    TelemetryPayload tMot{};
    tMot.sensorType = EnvironmentalSensorType::kLsm6dsox;
    tMot.capabilities = kMotion | kBattery;
    tMot.motion.accelerationG[0] = 0.0125F; tMot.motion.accelerationG[1] = -0.0250F;
    tMot.motion.accelerationG[2] = 0.9985F; tMot.motion.angularRateDps[0] = 1.5F;
    tMot.motion.angularRateDps[1] = -2.25F; tMot.motion.angularRateDps[2] = 0.5F;
    tMot.motion.peakAccelerationG = 1.05F; tMot.motion.peakAngularRateDps = 3.25F;
    tMot.motion.sampleCount = 42; tMot.batteryMillivolts = 3780;
    assert(binHist.append(configs[0].mac, epoch + 30, tMot, 10));
    assert(binHist.flush(configs[0].mac));
    // 4) Extended row (AS7341) left in pending buffer
    TelemetryPayload tExt{};
    tExt.sensorType = EnvironmentalSensorType::kAs7341;
    tExt.capabilities = kSpectral | kBattery;
    for (size_t c = 0; c < 10; ++c) tExt.extended.spectral.channels[c] = uint16_t(100 + c * 17);
    tExt.extended.spectral.gainCode = 4; tExt.extended.spectral.integrationMs = 100;
    tExt.batteryMillivolts = 3710;
    assert(binHist.append(configs[0].mac, epoch + 40, tExt, 10));

    const auto bInfo = binHist.info(configs[0].mac);
    assert(bInfo.points == 4 && bInfo.durablePoints == 3 && bInfo.pendingPoints == 1);
    std::vector<uint8_t> streamBytes;
    auto collectBytes = [](const uint8_t* p, size_t n, void* ctx) -> bool {
      auto* vec = static_cast<std::vector<uint8_t>*>(ctx);
      vec->insert(vec->end(), p, p + n);
      return true;
    };
    alignas(4) uint8_t scratch[256];
    auto sres = binHist.streamBinary(configs[0].mac, 0, bInfo.newest, bInfo.oldest, 0,
                                     scratch, sizeof(scratch), collectBytes, &streamBytes);
    assert(sres.ok && !sres.stale && !sres.readError && sres.count == 4 && sres.nextAfter == 0);
    // Decode chunks and verify every row kind and exact values.
    size_t off = 0, decoded = 0;
    while (off < streamBytes.size()) {
      assert(off + sizeof(station::BinaryHistoryChunkHeader) <= streamBytes.size());
      station::BinaryHistoryChunkHeader ch{};
      memcpy(&ch, streamBytes.data() + off, sizeof(ch));
      off += sizeof(ch);
      const size_t rowSize = station::wireHistoryRowSize(ch.kind);
      assert(rowSize > 0 && off + size_t(ch.count) * rowSize <= streamBytes.size());
      for (uint16_t r = 0; r < ch.count; ++r, off += rowSize, ++decoded) {
        if (decoded == 0) {
          assert(ch.kind == 1);
          station::WireHistoryEnvRow row{};
          memcpy(&row, streamBytes.data() + off, sizeof(row));
          assert(row.timestamp == epoch + 10 && row.temperatureCentiC == 2345 &&
                 row.humidityCentiPct == 4820 && row.iaqAccuracy == 3 && row.batteryMv == 3920);
        } else if (decoded == 1) {
          assert(ch.kind == 2);
          station::WireHistoryTempRow row{};
          memcpy(&row, streamBytes.data() + off, sizeof(row));
          assert(row.timestamp == epoch + 20 && row.batteryMv == 3850 &&
                 std::fabs(row.temperatureC - 21.123046875F) < 1e-6F);
        } else if (decoded == 2) {
          assert(ch.kind == 3);
          station::WireHistoryMotionRow row{};
          memcpy(&row, streamBytes.data() + off, sizeof(row));
          assert(row.timestamp == epoch + 30 && row.batteryMv == 3780 &&
                 std::fabs(row.az - 0.9985F) < 1e-6F &&
                 std::fabs(row.peakAccel - 1.05F) < 1e-6F);
        } else if (decoded == 3) {
          assert(ch.kind == 4);
          station::WireHistoryExtendedRow row{};
          memcpy(&row, streamBytes.data() + off, sizeof(row));
          lil::protocol::ExtendedReading ext{};
          memcpy(&ext, row.extended, sizeof(ext));
          assert(row.timestamp == epoch + 40 && row.batteryMv == 3710 &&
                 ext.spectral.channels[0] == 100 && ext.spectral.channels[9] == 253);
        }
      }
    }
    assert(decoded == 4 && off == streamBytes.size());

    // Window slicing with binary search (after=epoch+15, until=epoch+35 -> only +20 and +30)
    streamBytes.clear();
    sres = binHist.streamBinary(configs[0].mac, epoch + 15, epoch + 35, bInfo.oldest, 0,
                                scratch, sizeof(scratch), collectBytes, &streamBytes);
    assert(sres.ok && !sres.stale && !sres.readError && sres.count == 2 && sres.nextAfter == 0);

    // Bounded limit sets nextAfter properly
    streamBytes.clear();
    sres = binHist.streamBinary(configs[0].mac, 0, bInfo.newest, bInfo.oldest, 2,
                                scratch, sizeof(scratch), collectBytes, &streamBytes);
    assert(sres.ok && !sres.stale && !sres.readError && sres.count == 2 &&
           sres.nextAfter == epoch + 20);

    // Stale snapshot detection
    auto noopEmit = [](const uint8_t*, size_t, void*) -> bool { return true; };
    sres = binHist.streamBinary(configs[0].mac, 0, bInfo.newest, epoch, 0,
                                scratch, sizeof(scratch), noopEmit, nullptr);
    assert(!sres.ok && sres.stale && !sres.readError && sres.count == 0);

    // Cold-disk CRC corruption must flag readError and stop streaming
    std::filesystem::path firstBin;
    for (const auto& entry : std::filesystem::directory_iterator(NORMAL_HISTORY_MOUNT_PATH))
      if (firstBin.empty() || entry.path().filename().string() < firstBin.filename().string())
        firstBin = entry.path();
    FILE* cf = fopen(firstBin.string().c_str(), "r+b"); assert(cf);
    assert(!fseek(cf, 64, SEEK_SET));
    const int orig = fgetc(cf); assert(orig != EOF);
    assert(!fseek(cf, -1, SEEK_CUR)); assert(fputc(orig ^ 0x55, cf) != EOF); assert(!fclose(cf));
    sres = binHist.streamBinary(configs[0].mac, 0, bInfo.newest, bInfo.oldest, 0,
                                scratch, sizeof(scratch), noopEmit, nullptr);
    assert(!sres.ok && !sres.stale && sres.readError && sres.count == 0);

    // Concurrent mid-stream flush (full flush AND partial-page memmove), mid-stream
    // clear/removal (must report stale, never silent truncation), emit abort, and
    // unaligned/undersized scratch rejection.
    clearFiles(); configure(1, 1);
    testSpiramFreeBytes = 4 * 1024 * 1024;
    station::PagedHistory raceHist;
    assert(raceHist.begin(true)); raceHist.configure(configs, station::kMaxSensors);
    TelemetryPayload envRow{};
    envRow.sensorType = EnvironmentalSensorType::kBme280;
    envRow.capabilities = kTemperature | kBattery;
    envRow.temperatureC = 20.5F; envRow.batteryMillivolts = 3900;

    // Seed 85 durable rows into page 1 (Env page capacity = 91 -> 6 slots free in page 1).
    for (uint32_t i = 0; i < 85; ++i) assert(raceHist.append(configs[0].mac, epoch + i, envRow, 1));
    assert(raceHist.flush(configs[0].mac));
    // Add 20 pending rows (epoch+85 .. epoch+104).
    for (uint32_t i = 85; i < 105; ++i) assert(raceHist.append(configs[0].mac, epoch + i, envRow, 1));
    const auto rInfo = raceHist.info(configs[0].mac);
    assert(rInfo.durablePoints == 85 && rInfo.pendingPoints == 20 && rInfo.points == 105);

    auto decodeTimestamps = [](const std::vector<uint8_t>& bytes) {
      std::vector<uint32_t> ts;
      size_t p = 0;
      while (p < bytes.size()) {
        assert(p + sizeof(station::BinaryHistoryChunkHeader) <= bytes.size());
        station::BinaryHistoryChunkHeader ch{};
        memcpy(&ch, bytes.data() + p, sizeof(ch));
        p += sizeof(ch);
        const size_t rsz = station::wireHistoryRowSize(ch.kind);
        assert(rsz > 0 && p + size_t(ch.count) * rsz <= bytes.size());
        for (uint16_t k = 0; k < ch.count; ++k, p += rsz) {
          uint32_t t = 0;
          memcpy(&t, bytes.data() + p, sizeof(t));
          ts.push_back(t);
        }
      }
      assert(p == bytes.size());
      return ts;
    };

    // (a) Partial flush memmove inside emit: emit 4 pending rows (85..88), then trigger
    //     a partial flush that moves 6 rows (85..90) into durable page 1 and memmoves
    //     rows 91..104 down to pending index 0 (new page blocked by space pressure).
    struct PartialFlushCtx {
      station::PagedHistory* hist;
      const uint8_t* mac;
      std::vector<uint8_t> out;
      bool triggered = false;
    } pfCtx{&raceHist, configs[0].mac, {}, false};
    auto pfEmit = [](const uint8_t* data, size_t len, void* raw) -> bool {
      auto* c = static_cast<PartialFlushCtx*>(raw);
      c->out.insert(c->out.end(), data, data + len);
      if (!c->triggered) {
        c->triggered = true;
        // Block creating a second page so flush() extends page 1 by 6 rows and memmoves 14 pending rows.
        LittleFS.extraUsed = LittleFS.totalBytes() - LittleFS.usedBytes() -
                             station::historyWorkspaceReserve() + 1;
        (void)c->hist->flush(c->mac);
        LittleFS.extraUsed = 0;
      }
      return true;
    };
    alignas(4) uint8_t tinyScratch[104];  // 8-byte header + 4 * 24-byte Env rows
    auto pfRes = raceHist.streamBinary(configs[0].mac, epoch + 84, rInfo.newest, rInfo.oldest, 0,
                                       tinyScratch, sizeof(tinyScratch), pfEmit, &pfCtx);
    assert(pfRes.ok && !pfRes.stale && !pfRes.readError && pfRes.count == 20 && pfRes.nextAfter == 0);
    const auto pfTs = decodeTimestamps(pfCtx.out);
    assert(pfTs.size() == 20);
    for (size_t k = 0; k < 20; ++k) assert(pfTs[k] == epoch + 85 + k);

    // (b) Full flush mid-stream inside emit must also preserve every timestamp with zero gaps.
    for (uint32_t i = 105; i < 125; ++i) assert(raceHist.append(configs[0].mac, epoch + i, envRow, 1));
    const auto fInfo = raceHist.info(configs[0].mac);
    struct FullFlushCtx {
      station::PagedHistory* hist;
      const uint8_t* mac;
      std::vector<uint8_t> out;
      bool triggered = false;
    } ffCtx{&raceHist, configs[0].mac, {}, false};
    auto ffEmit = [](const uint8_t* data, size_t len, void* raw) -> bool {
      auto* c = static_cast<FullFlushCtx*>(raw);
      c->out.insert(c->out.end(), data, data + len);
      if (!c->triggered) {
        c->triggered = true;
        assert(c->hist->flush(c->mac));
      }
      return true;
    };
    auto ffRes = raceHist.streamBinary(configs[0].mac, epoch + 104, fInfo.newest, fInfo.oldest, 0,
                                       tinyScratch, sizeof(tinyScratch), ffEmit, &ffCtx);
    assert(ffRes.ok && !ffRes.stale && !ffRes.readError && ffRes.count == 20 && ffRes.nextAfter == 0);
    const auto ffTs = decodeTimestamps(ffCtx.out);
    assert(ffTs.size() == 20);
    for (size_t k = 0; k < 20; ++k) assert(ffTs[k] == epoch + 105 + k);

    // (c) Mid-stream clear() inside emit must report stale=true (never silent truncation).
    struct ClearCtx {
      station::PagedHistory* hist;
      const uint8_t* mac;
      bool cleared = false;
    } clCtx{&raceHist, configs[0].mac, false};
    auto clearEmit = [](const uint8_t*, size_t, void* raw) -> bool {
      auto* c = static_cast<ClearCtx*>(raw);
      if (!c->cleared) {
        c->cleared = true;
        assert(c->hist->clear(c->mac));
      }
      return true;
    };
    auto clRes = raceHist.streamBinary(configs[0].mac, 0, fInfo.newest, fInfo.oldest, 0,
                                       tinyScratch, sizeof(tinyScratch), clearEmit, &clCtx);
    assert(!clRes.ok && clRes.stale && !clRes.readError);

    // (d) Mid-stream node de-provisioning inside emit must report stale=true.
    for (uint32_t i = 0; i < 20; ++i) assert(raceHist.append(configs[0].mac, epoch + i, envRow, 1));
    const auto dInfo = raceHist.info(configs[0].mac);
    struct RemoveCtx {
      station::PagedHistory* hist;
      bool removed = false;
    } rmCtx{&raceHist, false};
    auto removeEmit = [](const uint8_t*, size_t, void* raw) -> bool {
      auto* c = static_cast<RemoveCtx*>(raw);
      if (!c->removed) {
        c->removed = true;
        configs[0].provisioned = false;
        c->hist->configure(configs, station::kMaxSensors);
      }
      return true;
    };
    auto rmRes = raceHist.streamBinary(configs[0].mac, 0, dInfo.newest, dInfo.oldest, 0,
                                       tinyScratch, sizeof(tinyScratch), removeEmit, &rmCtx);
    assert(!rmRes.ok && rmRes.stale && !rmRes.readError);
    configs[0].provisioned = true;
    raceHist.configure(configs, station::kMaxSensors);

    // (e) Mid-stream emit failure (disconnected socket) stops cleanly without marking stale/readError.
    auto failEmit = [](const uint8_t*, size_t, void*) -> bool { return false; };
    auto abRes = raceHist.streamBinary(configs[0].mac, 0, dInfo.newest, dInfo.oldest, 0,
                                       tinyScratch, sizeof(tinyScratch), failEmit, nullptr);
    assert(!abRes.ok && !abRes.stale && !abRes.readError);

    // (f) Undersized or misaligned scratch buffers are rejected safely without UB.
    auto smallRes = raceHist.streamBinary(configs[0].mac, 0, dInfo.newest, dInfo.oldest, 0,
                                          tinyScratch, 16, noopEmit, nullptr);
    assert(!smallRes.ok && !smallRes.stale && !smallRes.readError);
    auto unalignedRes = raceHist.streamBinary(configs[0].mac, 0, dInfo.newest, dInfo.oldest, 0,
                                              tinyScratch + 1, sizeof(tinyScratch) - 1, noopEmit, nullptr);
    assert(!unalignedRes.ok && !unalignedRes.stale && !unalignedRes.readError);
  }
  testSpiramFreeBytes = testInternalFreeBytes = 1024 * 1024;
  puts("paged history: bounded retention, precision, paging, recovery and reserves passed");
}
