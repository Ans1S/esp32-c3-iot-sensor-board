// Enable the station cache implementation in this translation unit only.
// The protocol translation unit still uses its portable reference CRC.
#define ESP_PLATFORM
#include "../station/src/paged_history.cpp"
#include <cassert>

int64_t testTimeUs = 0;
void testRadioTick() { ++testMillis; }
int main() {
  using namespace station;
  constexpr uint32_t epoch = 1792886400;
  testSpiramFreeBytes = 4 * 1024 * 1024;
  SensorConfig config{};
  config.occupied = config.provisioned = true;
  config.mac[0] = 2;
  config.sleepSeconds = 1;
  config.environmentalSensorType = lil::protocol::EnvironmentalSensorType::kTmp117;
  lil::protocol::TelemetryPayload value{};
  value.sensorType = config.environmentalSensorType;
  value.capabilities = lil::protocol::kTemperature;
  PagedHistory store;
  assert(store.begin(true));
  store.configure(&config, 1);
  NormalHistoryPoint points[40];
  auto verify = [&](size_t count, size_t reads) {
    bool stale, error;
    testFileReadCount = 0;
    assert(store.read(config.mac, 0, 0, epoch, points, count, stale, error) == count);
    assert(!error && !stale && testFileReadCount == reads);
    for (size_t i = 0; i < count; ++i) {
      assert(points[i].timestamp == epoch + i);
      assert(points[i].telemetry.temperatureC == float(i) / 128);
    }
  };
  for (uint32_t i = 0; i < 40; ++i) {
    value.temperatureC = float(i) / 128;
    assert(store.append(config.mac, epoch + i, value, 1));
    if (i == 19) {
      assert(store.flush(config.mac));
      verify(20, 0);  // New verified page is cached.
    }
  }
  assert(store.flush(config.mac));  // Extension updates the cached copy in-place.
  verify(40, 0);  // Extended page stays warm in PSRAM with zero flash reads.
  // Exercise cold-cache fallback, partial read and corruption recovery on a
  // fresh store whose PSRAM allocation is initially denied during startup.
  testHeapAllocationFailures = 1;
  PagedHistory cold;
  assert(cold.begin(true));
  cold.configure(&config, 1);
  auto verifyCold = [&](size_t count, size_t reads) {
    bool stale, error;
    testFileReadCount = 0;
    assert(cold.read(config.mac, 0, 0, epoch, points, count, stale, error) == count);
    assert(!error && !stale && testFileReadCount == reads);
    for (size_t i = 0; i < count; ++i) {
      assert(points[i].timestamp == epoch + i);
      assert(points[i].telemetry.temperatureC == float(i) / 128);
    }
  };
  testHeapAllocationFailures = 1;
  verifyCold(40, 3);  // Streaming fallback with a 512-byte buffer.
  verifyCold(10, 1);  // A partial response must not populate the cache.
  testFileReadCount = 0;
  testFileReadCorruptAt = 1;
  testFileReadCorruptOffset = 11 * 32;
  bool stale, error;
  assert(cold.read(config.mac, 0, 0, epoch, points, 40, stale, error) == 11);
  assert(error && !stale);
  testFileReadCorruptAt = 0;
  verifyCold(40, 1);
  verifyCold(40, 0);
  PagedHistory reboot;
  assert(reboot.begin(true));
  reboot.configure(&config, 1);
  testFileReadCount = 0;
  assert(reboot.read(config.mac, 0, 0, epoch, points, 40, stale, error) == 40);
  assert(!stale && !error && !testFileReadCount);
  puts("History cache: new page, extension, low RAM, partial read, CRC, retry and restart passed");
}
