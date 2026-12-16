#include <cassert>
#include <cmath>
#include <cstdio>
#include <chrono>
#include <string>
#include <ArduinoJson.h>
#include "history_json.h"

int main() {
  using namespace lil::protocol;
  station::HistorySample legacy{};
  legacy.timestamp = UINT32_MAX;
  legacy.capabilities = kMotion | kTemperature | kHumidity | kPressure | kIaq | kGasResistance | kBattery;
  legacy.iaqAccuracy = 3;
  legacy.sensorType = legacy.pcbVersion = UINT8_MAX;
  legacy.temperatureCentiC = INT16_MIN;
  legacy.humidityCentiPercent = legacy.pressureDeciHpa = legacy.iaqDeci = UINT16_MAX;
  legacy.gasResistanceOhms = UINT32_MAX;
  legacy.peakAccelerationMilliG = legacy.peakAngularRateDeciDps = legacy.batteryMillivolts = UINT16_MAX;
  for (int i = 0; i < 3; ++i) legacy.accelerationMilliG[i] = legacy.angularRateDeciDps[i] = INT16_MIN;
  char row[512];
  size_t used = 0;
  assert(station::appendLegacyPoint(row, sizeof(row) - 1, used, legacy));
  JsonDocument decodedLegacy;
  assert(!deserializeJson(decodedLegacy, row, used));
  // Check decimal text before the JSON parser rounds it to binary floating point.
  assert(std::string(row, used) ==
      R"({"t":4294967295000,"sensorType":255,"pcbVersion":255,"iaqAccuracy":3,)"
      R"("ax":-32.768,"ay":-32.768,"az":-32.768,"gx":-3276.8,"gy":-3276.8,"gz":-3276.8,)"
      R"("peakAcceleration":65.535,"peakAngularRate":6553.5,"motionOverrun":false,)"
      R"("temperature":-327.68,"humidity":655.35,"pressure":6553.5,"iaq":6553.5,)"
      R"("gas":4294967.295,"battery":65.535})");
  for (size_t cap = 0; cap <= used; ++cap) {
    size_t pos = 0;
    row[cap] = '!';
    assert(!station::appendLegacyPoint(row, cap, pos, legacy) && row[cap] == '!');
  }
  legacy.iaqAccuracy = 0;
  legacy.timestamp = 0;
  used = 0;
  assert(station::appendLegacyPoint(row, sizeof(row), used, legacy));
  assert(!deserializeJson(decodedLegacy, row, used));
  assert(decodedLegacy["t"] == 0 && decodedLegacy["iaq"].isNull());
  station::NormalHistoryPoint points[4]{};
  assert(station::historyColumnMask(nullptr, 0) == 27);
  points[0].telemetry.capabilities = lil::protocol::kIaq;
  points[1].telemetry.iaqAccuracy = 3;
  assert(station::historyColumnMask(points, 2) == 27);
  points[0].telemetry.iaqAccuracy = 1;
  assert(station::historyColumnMask(points, 2) == (27 | (1U << 8)));
  points[0] = {};
  points[1] = {};
  for (unsigned i = 0; i < 4; ++i) {
    points[i].timestamp = 2208988800UL + i; // Beyond signed 32-bit epoch seconds.
    points[i].telemetry.sensorType = EnvironmentalSensorType::kBme280;
  }
  auto& a = points[0].telemetry;
  a.pcbVersion = 4; a.capabilities = kTemperature | kHumidity | kPressure | kIaq | kGasResistance | kBattery;
  a.temperatureC = -2.5F; a.humidityPercent = 0; a.pressureHpa = 1000.5F;
  a.iaq = 35.5F; a.iaqAccuracy = 3; a.gasResistanceOhms = 12345; a.batteryMillivolts = 3805;
  auto& b = points[1].telemetry;
  b.sensorType = EnvironmentalSensorType::kTmp117; b.capabilities = kTemperature;
  b.temperatureC = 36.123047F; b.live.flags = kLiveGap;
  auto& c = points[2].telemetry;
  c.sensorType = EnvironmentalSensorType::kLsm6dsox; c.capabilities = kMotion;
  c.motion.accelerationG[0] = -0.125F; c.motion.accelerationG[2] = 1.0F;
  c.motion.angularRateDps[0] = 2.25F; c.motion.peakAccelerationG = 1.1F;
  station::BinaryLiveRecord binary{};
  station::packBinaryLiveRecord(binary, c, UINT32_MAX - 2, 4);
  assert(binary.ageMs == 7 && binary.measurementAgeMs == 7 && binary.estimateAgeMs == 7);
  assert(binary.ax == -0.125F && binary.ay == 0 && binary.az == 1.0F &&
         binary.gx == 2.25F && binary.gy == 0 && binary.gz == 0 &&
         binary.peakAccel == 1.1F && binary.peakGyro == 0 && binary.heartRate == 0);
  {
    auto live = c;
    live.capabilities |= kTemperature | kHeartRate | kOptical | kBattery;
    live.live.flags = kLiveTimingKnown | kLiveSampleFresh | kLiveEstimateFresh | kMotionFeedbackPresent;
    live.live.acquisitionAgeMs = 8;
    live.live.estimateAgeMs = 11;
    live.live.count = kOpticalBatchSize;
    live.live.optical[0].red = 123;
    live.motionFeedback.steps = 42;
    live.temperatureC = 24.5F;
    live.batteryMillivolts = 3500;
    live.pulse.beatsPerMinute = 70;
    char data[2048];
    size_t n = 0;
    assert(station::appendLivePointJson(data, sizeof(data), n, live, UINT32_MAX - 2, 4));
    JsonDocument doc;
    assert(!deserializeJson(doc, data, n));
    assert(doc["ageMs"] == 7 && doc["measurementAgeMs"] == 15 && doc["estimateAgeMs"] == 18);
    assert(doc["wave"].size() == kOpticalBatchSize && doc["wave"][0]["red"] == 123);
    assert(doc["ax"] == -0.125 && doc["gx"] == 2.25 && doc["steps"] == 42);
    assert(doc["temperature"] == 24.5 && doc["heartRate"] == 70 && doc["battery"] == 3.5);
    for (size_t cap = 0; cap < n; ++cap) {
      size_t used = 0;
      data[cap] = '!';
      assert(!station::appendLivePointJson(data, cap, used, live, UINT32_MAX - 2, 4));
      assert(data[cap] == '!');
    }
    live.live.flags = kLiveTimingKnown;
    live.motion.fifoOverrun = 1;
    n = 0;
    assert(station::appendLivePointJson(data, sizeof(data), n, live, 1, 8));
    assert(!deserializeJson(doc, data, n));
    assert(doc["gap"] == true && doc["motionOverrun"] == true);
    assert(doc["temperature"].isNull() && doc["heartRate"].isNull() && doc["ax"].isNull());
  }
  struct Sample { uint32_t receivedMs; TelemetryPayload telemetry; };
  Sample batch[43]{};
  station::BinaryLiveRecord expected[43];
  for (unsigned i = 0; i < 43; ++i) {
    batch[i] = {UINT32_MAX - i, c};
    batch[i].telemetry.temperatureC = float(i);
    station::packBinaryLiveRecord(expected[i], batch[i].telemetry, batch[i].receivedMs, 4);
  }
  station::packLiveBatch(batch, 42, 4);
  assert(!memcmp(batch, expected, 42 * sizeof(expected[0])));
  station::packLiveBatch(batch + 42, 1, 4);
  assert(!memcmp(batch + 42, expected + 42, sizeof(expected[0])));
  auto& d = points[3].telemetry;
  d.capabilities = kIaq | kBattery; d.iaqAccuracy = 0; d.batteryMillivolts = 0;
  const uint32_t mask = station::historyColumnMask(points, 4);
  size_t legacyBytes = 0, compactBytes = 0;
  for (const auto& point : points) {
    JsonDocument legacy, compact, decoded;
    station::historyPointJson(legacy, point);
    station::compactHistoryPointJson(compact, legacy, mask);
    const JsonArrayConst values = compact.as<JsonArrayConst>();
    size_t column = 0;
    for (size_t i = 0; i < station::kHistoryColumnCount; ++i) {
      if (!(mask & (1UL << i))) continue;
      const JsonVariantConst value = values[column++];
      if (!value.isNull()) decoded[station::kHistoryColumns[i]] = value;
    }
    assert(column == values.size() && !legacy.overflowed() && !compact.overflowed());
    std::string expected, actual, array;
    serializeJson(legacy, expected); serializeJson(decoded, actual); serializeJson(compact, array);
    assert(expected == actual);
    char directBuf[256];
    size_t directLen = 0;
    assert(station::appendCompactHistoryPoint(directBuf, sizeof(directBuf), directLen, point, mask));
    directBuf[directLen] = '\0';
    JsonDocument directCompact, directDecoded;
    assert(!deserializeJson(directCompact, directBuf, directLen));
    const JsonArrayConst directValues = directCompact.as<JsonArrayConst>();
    size_t directCol = 0;
    for (size_t i = 0; i < station::kHistoryColumnCount; ++i) {
      if (!(mask & (1UL << i))) continue;
      const JsonVariantConst value = directValues[directCol++];
      if (!value.isNull()) {
        if (i >= 5) directDecoded[station::kHistoryColumns[i]] = value.as<float>();
        else directDecoded[station::kHistoryColumns[i]] = value;
      }
    }
    std::string directActual;
    serializeJson(directDecoded, directActual);
    assert(expected == directActual);
    assert(decoded["t"].as<uint64_t>() == uint64_t(point.timestamp) * 1000);
    legacyBytes += expected.size(); compactBytes += array.size();
  }
  JsonDocument zeroAccuracy; station::historyPointJson(zeroAccuracy, points[3]);
  assert(zeroAccuracy["iaq"].isNull());
  assert(!zeroAccuracy["battery"].isNull() && zeroAccuracy["battery"].as<float>() == 0);
  // Exercise integer millivolt formatter, maximum unsigned value and buffer bounds.
  {
    char buf[32];
    size_t len = 0;
    assert(station::appendMilliU32(buf, sizeof(buf), len, 3805));
    assert(std::string(buf, len) == "3.805");
    len = 0;
    assert(station::appendMilliU32(buf, sizeof(buf), len, 4000));
    assert(std::string(buf, len) == "4");
    len = 0;
    assert(station::appendMilliU32(buf, sizeof(buf), len, 50));
    assert(std::string(buf, len) == "0.05");
    len = 0;
    assert(station::appendMilliU32(buf, 4, len, 700));
    assert(std::string(buf, len) == "0.7");
    len = 0;
    assert(!station::appendMilliU32(buf, 5, len, 1));
    len = 0;
    assert(station::appendMilliU32(buf, 6, len, 1));
    assert(std::string(buf, len) == "0.001");
    len = 0;
    assert(station::appendU32(buf, sizeof(buf), len, UINT32_MAX));
    assert(std::string(buf, len) == "4294967295");
    len = 0;
    assert(!station::appendRawBytes(buf, 4, len, "1234", 4));
    len = SIZE_MAX;
    assert(!station::appendRawChar(buf, sizeof(buf), len, 'x'));
    assert(len == SIZE_MAX);
    for (float value : {4294967040.0F, -4294967040.0F, 5e9F, -5e9F}) {
      for (uint8_t digits = 0; digits <= 6; ++digits) {
        len = 0;
        assert(station::appendScaledFloatLarge(buf, sizeof(buf), len, value, digits));
        const int64_t expected = std::abs(value) > 4294967040.0F ? 4294967000LL : 4294967040LL;
        assert(std::string(buf, len) == std::to_string(value < 0 ? -expected : expected));
      }
    }
    for (uint8_t digits = 0; digits <= 6; ++digits) {
      const auto scale = static_cast<int64_t>(std::pow(10, digits));
      for (int step = 0; step < 8192; ++step) {
        const float value = 2001.0F + step / 8192.0F;
        const int64_t rounded = std::llround(double(value) * scale);
        std::string expected = "-" + std::to_string(rounded / scale);
        if (rounded % scale) {
          expected += "." + std::to_string(scale + rounded % scale).substr(1);
          while (expected.back() == '0') expected.pop_back();
        }
        len = 0;
        assert(station::appendScaledFloatLarge(buf, sizeof(buf), len, -value, digits));
        assert(std::string(buf, len) == expected);
      }
    }
    // Compare every fractional width, including leading and trailing zeros.
    for (unsigned digits = 0; digits <= 6; ++digits) {
      for (int i = -4096; i <= 4096; ++i) {
        const float value = i / 128.0F;
        len = 0;
        assert(station::appendScaledFloat(buf, sizeof(buf), len, value, digits));
        const int scale = int(std::pow(10, digits));
        const int rounded = int(std::round(value * scale));
        std::string expected = std::to_string(std::abs(rounded) / scale);
        if (rounded < 0) expected = "-" + expected;
        if (std::abs(rounded) % scale) {
          expected += "." + std::to_string(scale + std::abs(rounded) % scale).substr(1);
          while (expected.back() == '0') expected.pop_back();
        }
        assert(std::string(buf, len) == expected);
      }
    }
    len = 30;
    assert(!station::appendRawBytes(buf, 32, len, "123", SIZE_MAX - 10));

    // Exercise 32/64-bit integer and RFC-8259 JSON string formatters.
    char sbuf[128];
    len = 0;
    assert(station::appendI32(sbuf, sizeof(sbuf), len, INT32_MIN));
    assert(std::string(sbuf, len) == "-2147483648");
    len = 0;
    assert(station::appendI32(sbuf, sizeof(sbuf), len, -42));
    assert(std::string(sbuf, len) == "-42");
    len = 0;
    assert(station::appendU64(sbuf, sizeof(sbuf), len, UINT64_MAX));
    assert(std::string(sbuf, len) == "18446744073709551615");
    len = 0;
    assert(station::appendU64(sbuf, sizeof(sbuf), len, 1000000000000ULL));
    assert(std::string(sbuf, len) == "1000000000000");
    len = 0;
    assert(station::appendI64(sbuf, sizeof(sbuf), len, INT64_MIN));
    assert(std::string(sbuf, len) == "-9223372036854775808");
    len = 0;
    assert(station::appendI64(sbuf, sizeof(sbuf), len, -1));
    assert(std::string(sbuf, len) == "-1");

    const char tricky[] = "A\"B\\C\b\f\n\r\t\x01\x1fZ";
    len = 0;
    assert(station::appendJsonString(sbuf, sizeof(sbuf), len, tricky));
    assert(std::string(sbuf, len) ==
           "\"A\\\"B\\\\C\\b\\f\\n\\r\\t\\u0001\\u001fZ\"");
    JsonDocument parsedStr;
    assert(!deserializeJson(parsedStr, sbuf, len));
    assert(std::string(parsedStr.as<const char*>()) == std::string(tricky));
    for (size_t cap = 0; cap <= len; ++cap) {
      size_t pos = 0;
      sbuf[cap] = '!';
      assert(!station::appendJsonString(sbuf, cap, pos, tricky));
      assert(pos == 0 && sbuf[cap] == '!');
    }
    len = 0;
    assert(station::appendJsonString(sbuf, sizeof(sbuf), len, nullptr));
    assert(std::string(sbuf, len) == "\"\"");
  }
  printf("History JSON: four mixed point types round-trip exactly; objects %zu bytes, arrays %zu bytes\n", legacyBytes, compactBytes);

  // Host-only serializer comparison with one homogeneous environmental page.
  station::NormalHistoryPoint page[512]{};
  for (size_t i=0; i<512; ++i) {page[i]=points[0];page[i].timestamp+=i;}
  const uint32_t pageMask=station::historyColumnMask(page,512);
  auto measure=[&](bool arrays) {
    const auto start=std::chrono::steady_clock::now();size_t bytes=0;
    for(unsigned repeat=0;repeat<20;++repeat)for(const auto& p:page){
      JsonDocument row,small;station::historyPointJson(row,p);
      if(arrays)station::compactHistoryPointJson(small,row,pageMask);
      std::string text;serializeJson(arrays?small:row,text);bytes+=text.size();
    }
    const auto elapsed=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-start).count();
    return std::pair<size_t,long long>{bytes,elapsed};
  };
  const auto objects=measure(false),arrays=measure(true);
  printf("Host serializer (20 x 512 points): objects %zu bytes / %lld us; arrays %zu bytes / %lld us; header excluded\n",objects.first,objects.second,arrays.first,arrays.second);
  assert(arrays.first < objects.first);
}
