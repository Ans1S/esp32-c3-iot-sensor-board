#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "sparkline_cache.h"

using namespace station;
using namespace lil::protocol;

namespace {

void testQuantizeLinearAndWrap() {
  int16_t raw[SparklineCache::kPoints]{};
  // Push 30 increasing values into a 24-slot ring so head wraps to 6.
  uint8_t head = 0;
  uint8_t count = 0;
  for (int i = 0; i < 30; ++i) {
    raw[head] = static_cast<int16_t>(-500 + i * 100);  // -5.00 C .. +24.00 C
    head = static_cast<uint8_t>((head + 1) % SparklineCache::kPoints);
    if (count < SparklineCache::kPoints) ++count;
  }
  assert(head == 6);
  assert(count == 24);

  uint8_t out[SparklineCache::kPoints]{};
  spark_hw::quantizeRing<SparklineCache::kPoints>(
      raw, head, count, spark_hw::minSpanForMetric(SparkMetric::kTemperature), out);

  // Oldest element is i=6 (100), newest is i=29 (2400). Must be strictly monotonic 0..255.
  assert(out[0] == 0);
  assert(out[23] == 255);
  for (size_t i = 1; i < 24; ++i) {
    assert(out[i] >= out[i - 1]);
  }
}

void testQuantizeFlatMinSpan() {
  int16_t raw[SparklineCache::kPoints]{};
  // Pressure nearly flat: 9560, 9561, 9560, 9561 (0.1 hPa noise vs 3.0 hPa minSpan).
  for (size_t i = 0; i < 6; ++i) {
    raw[i] = static_cast<int16_t>(9560 + (i & 1));
  }
  uint8_t out[SparklineCache::kPoints]{};
  spark_hw::quantizeRing<SparklineCache::kPoints>(
      raw, 6, 6, spark_hw::minSpanForMetric(SparkMetric::kPressure), out);

  // Points should stay near the middle (~120..136), never pinned to 0 and 255.
  for (size_t i = 0; i < 6; ++i) {
    assert(out[i] >= 110 && out[i] <= 145);
  }
}

void testEncodeBinaryAndFilter() {
  SparklineCache cache;
  const uint8_t macA[6] = {0xAA, 0xBB, 0xCC, 0x01, 0x02, 0x03};
  const uint8_t macB[6] = {0xAA, 0xBB, 0xCC, 0x04, 0x05, 0x06};

  for (uint32_t i = 0; i < 5; ++i) {
    TelemetryPayload t{};
    t.sensorType = EnvironmentalSensorType::kBme680;
    t.capabilities = kTemperature | kHumidity | kPressure | kIaq | kGasResistance | kBattery;
    t.temperatureC = 20.0F + 0.5F * i;
    t.humidityPercent = 50.0F - 1.0F * i;
    t.pressureHpa = 956.0F + 0.2F * i;
    t.iaq = 60.0F + 15.0F * i;
    t.iaqAccuracy = 3;
    t.gasResistanceOhms = 200000U + i * 25000U;
    t.batteryMillivolts = static_cast<uint16_t>(4000U - i * 10U);
    cache.pushSample(macA, 1700000000UL + i * 600U, i + 1U, t);
  }

  // Only 1 sample for macB -> should not emit any series (< 2 points).
  TelemetryPayload single{};
  single.sensorType = EnvironmentalSensorType::kBme280;
  single.capabilities = kTemperature | kBattery;
  single.temperatureC = 21.0F;
  single.batteryMillivolts = 3900;
  cache.pushSample(macB, 1700000000UL, 1, single);

  uint8_t wire[SparklineCache::kMaxWireBytes]{};
  const size_t len = cache.encodeBinary(wire, sizeof(wire));
  assert(len > sizeof(SparklineWireHeader));

  SparklineWireHeader hdr{};
  memcpy(&hdr, wire, sizeof(hdr));
  assert(hdr.magic == kSparklineMagic);
  assert(hdr.version == kSparklineVersion);
  assert(hdr.sensorCount == 1);

  SparklineWireSensor sh{};
  memcpy(&sh, wire + sizeof(hdr), sizeof(sh));
  assert(memcmp(sh.mac, macA, 6) == 0);
  assert(sh.seriesCount == 6);
  assert(sh.revision == 5);

  // Verify idempotency when dirty flags are cleared.
  uint8_t wire2[SparklineCache::kMaxWireBytes]{};
  const size_t len2 = cache.encodeBinary(wire2, sizeof(wire2));
  assert(len2 == len);
  assert(memcmp(wire, wire2, len) == 0);

  // Filter for macB only -> 0 sensors encoded.
  const uint8_t filter[1][6] = {{0xAA, 0xBB, 0xCC, 0x04, 0x05, 0x06}};
  const size_t lenFiltered = cache.encodeBinary(wire2, sizeof(wire2), filter, 1);
  assert(lenFiltered == sizeof(SparklineWireHeader));
  memcpy(&hdr, wire2, sizeof(hdr));
  assert(hdr.sensorCount == 0);

  // Clear macA -> 0 sensors encoded.
  cache.clear(macA);
  const size_t lenCleared = cache.encodeBinary(wire2, sizeof(wire2));
  assert(lenCleared == sizeof(SparklineWireHeader));
}

void testBatteryProtectionAndTypeSwitch() {
  SparklineCache cache;
  const uint8_t mac[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};

  // Sensor under V4 battery protection only records battery, never env channels.
  for (uint32_t i = 0; i < 3; ++i) {
    TelemetryPayload t{};
    t.sensorType = EnvironmentalSensorType::kBme280;
    t.capabilities = kTemperature | kBattery;
    t.flags = kBatteryProtectionActive;
    t.temperatureC = 25.0F;
    t.batteryMillivolts = static_cast<uint16_t>(2750U - i * 20U);
    cache.pushSample(mac, 1700001000UL + i * 600U, i + 1U, t);
  }
  uint8_t wire[512]{};
  size_t len = cache.encodeBinary(wire, sizeof(wire));
  assert(len > sizeof(SparklineWireHeader));
  SparklineWireSensor sh{};
  memcpy(&sh, wire + sizeof(SparklineWireHeader), sizeof(sh));
  assert(sh.seriesCount == 1);
  SparklineWireSeriesHeader ser{};
  memcpy(&ser, wire + sizeof(SparklineWireHeader) + sizeof(sh), sizeof(ser));
  assert(ser.metricId == static_cast<uint8_t>(SparkMetric::kBattery));
  assert(ser.count == 3);

  // Switching sensor type resets old channels cleanly.
  for (uint32_t i = 0; i < 2; ++i) {
    TelemetryPayload t{};
    t.sensorType = EnvironmentalSensorType::kCcs811;
    t.capabilities = kAirQualityGas | kBattery;
    t.extended.airQuality.eco2Ppm = static_cast<uint16_t>(500U + i * 200U);
    t.extended.airQuality.tvocPpb = static_cast<uint16_t>(10U + i * 30U);
    t.batteryMillivolts = static_cast<uint16_t>(4100U - i * 10U);
    cache.pushSample(mac, 1700005000UL + i * 600U, 10U + i, t);
  }
  len = cache.encodeBinary(wire, sizeof(wire));
  memcpy(&sh, wire + sizeof(SparklineWireHeader), sizeof(sh));
  assert(sh.seriesCount == 3);
}

}  // namespace

int main() {
  testQuantizeLinearAndWrap();
  testQuantizeFlatMinSpan();
  testEncodeBinaryAndFilter();
  testBatteryProtectionAndTypeSwitch();
  puts("sparkline_cache_test OK");
  return 0;
}
