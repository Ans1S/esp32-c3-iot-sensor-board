#include "recording_json.h"
#include <cassert>
#include <string>
#include <vector>
#include <new>

struct CountedAppend {
  std::string& text;
  size_t calls = 0, failAt = 0;
  bool concat(const char* data, size_t size) {
    if (++calls == failAt) return false;
    text.append(data, size);
    return true;
  }
};

void testRadioTick() { ++testMillis; }
int main() {
  using namespace lil;
  assert(station::recordingSession("0123456789aBcDeF") == 0x0123456789ABCDEFULL);
  assert(station::recordingSession("FFFFFFFFFFFFFFFF") == UINT64_MAX);
  assert(!station::recordingSession("FFFFFFFFFFFFFFF"));
  assert(!station::recordingSession("FFFFFFFFFFFFFFFFF"));
  for (unsigned c = 0; c < 256; ++c) {
    if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f')) continue;
    std::string bad(16, '1');
    bad[8] = static_cast<char>(c);
    assert(!station::recordingSession(String(bad)));
  }
  for (uint32_t sample : {0U, 1U, 65535U, 2147483648U, UINT32_MAX}) {
    for (uint32_t age = 0; age <= UINT16_MAX; ++age) {
      char text[12]{};
      size_t used = 0;
      assert(station::appendSampleTime(text, sizeof(text), used, sample, age));
      assert(std::string(text, used) == std::to_string(int64_t(sample) - age));
      size_t shortUsed = 0;
      assert(!station::appendSampleTime(text, used, shortUsed, sample, age));
    }
  }
  {
    JsonDocument doc;
    doc["escaped"] = std::string(132, '"') + "\n\\";
    std::string expected;
    serializeJson(doc, expected);
    std::string output = "prefix";
    CountedAppend append{output};
    assert(station::appendJson(doc, append));
    assert(output == "prefix" + expected && append.calls == (expected.size() + 63) / 64);
    output = "prefix";
    append.calls = 0; append.failAt = 2;
    assert(!station::appendJson(doc, append));
    assert(output == "prefix" + expected.substr(0, 64) && append.calls == 2);
  }
  {
    station::RecordingInfo info{};
    info.stored = info.expected = 10;
    info.readError = true;
    JsonDocument doc;
    station::recordingInfoJson(doc.to<JsonObject>(), info);
    assert(doc["readError"].as<bool>() && !doc["complete"].as<bool>());
  }
  for (auto type : {protocol::EnvironmentalSensorType::kTmp117,
                   protocol::EnvironmentalSensorType::kLsm6dsox,
                   protocol::EnvironmentalSensorType::kMax30102}) {
    for (unsigned count : {0U, 1U, 16U, 128U}) {
      station::RecordingInfo info{42, 1700000000000ULL, count, count, count*1000, type};
      JsonDocument metadata; station::recordingInfoJson(metadata.to<JsonObject>(), info);
      metadata["nextOffset"] = count;
      std::string chunk; serializeJson(metadata, chunk); chunk.pop_back(); chunk += ",\"points\":[";
      CountedAppend append{chunk};
      std::string response; unsigned flushes = 0;
      size_t pointBytes = 0;
      for (unsigned i = 0; i < count; ++i) {
        protocol::TelemetryPayload payload{};
        payload.sensorType = type; payload.batteryMillivolts = 3900;
        payload.live.flags = protocol::kLiveTimingKnown | protocol::kLiveSampleFresh | protocol::kLiveEstimateFresh;
        payload.live.acquisitionAgeMs = 5; payload.live.estimateAgeMs = 10;
        if (type == protocol::EnvironmentalSensorType::kTmp117) {
          payload.capabilities = protocol::kTemperature; payload.temperatureC = 20 + i/128.0F;
        } else if (type == protocol::EnvironmentalSensorType::kLsm6dsox) {
          payload.capabilities = protocol::kMotion;
          payload.motion.accelerationG[0] = i/100.0F; payload.motion.accelerationG[2] = 1;
          payload.motion.angularRateDps[0] = i;
          payload.motion.fifoOverrun = (i & 2) != 0;
          if (i & 1) {
            payload.live.flags |= protocol::kMotionFeedbackPresent;
            payload.motionFeedback = {uint16_t(i), uint16_t(i + 10)};
          }
        } else {
          payload.capabilities = protocol::kOptical | protocol::kHeartRate;
          payload.pulse.beatsPerMinute = 75; payload.live.count = 2;
          payload.live.optical[0] = {123456, 234567, 40};
          payload.live.optical[1] = {123457, 234568, 0};
        }
        const auto record = recording::encode(info.session, i*1000, payload);
        JsonDocument point;
        // A packed record is valid at any byte address. Exercise all scalar
        // alignments against the actual ArduinoJson reference-taking API.
        alignas(4) unsigned char storage[sizeof(record) + 3];
        for (size_t offset = 0; offset < 4; ++offset) {
          const auto* packed = new (storage + offset) recording::Record(record);
          station::recordingPointJson(point, *packed);
          assert(point["sampleMs"].as<unsigned>() == i * 1000);
        }
        if (i) chunk += ',';
        std::string expected;
        serializeJson(point, expected);
        const size_t start = chunk.size();
        assert(station::appendJson(point, append));
        assert(chunk.compare(start, expected.size(), expected) == 0 && chunk.size() - start == expected.size());
        char directBuf[768];
        size_t directLen = 0;
        assert(station::appendRecordingPointJson(directBuf, sizeof(directBuf), directLen, record));
        if (i < 4) {
          char limited[sizeof(directBuf)];
          for (size_t cap = 0; cap <= directLen; ++cap) {
            limited[cap] = '!';
            size_t used = 0;
            assert(!station::appendRecordingPointJson(limited, cap, used, record));
            assert(used <= cap && limited[cap] == '!');
          }
        }
        directBuf[directLen] = '\0';
        JsonDocument directParsed;
        assert(!deserializeJson(directParsed, directBuf, directLen));
        assert(directParsed["sampleMs"].as<uint32_t>() == point["sampleMs"].as<uint32_t>());
        assert(directParsed["t"].as<int64_t>() == point["t"].as<int64_t>());
        assert(directParsed["estimateT"].as<int64_t>() == point["estimateT"].as<int64_t>());
        assert(directParsed["windowMs"].as<uint16_t>() == point["windowMs"].as<uint16_t>());
        assert(directParsed["gap"].as<bool>() == point["gap"].as<bool>());
        assert(directParsed["pulseStatus"].as<uint8_t>() == point["pulseStatus"].as<uint8_t>());
        assert(directParsed["quality"].as<uint8_t>() == point["quality"].as<uint8_t>());
        assert(fabsf(directParsed["battery"].as<float>() - point["battery"].as<float>()) < 1e-6F);
        assert(directParsed["wave"].size() == point["wave"].size());
        if (type == protocol::EnvironmentalSensorType::kTmp117) {
          assert(fabsf(directParsed["temperature"].as<float>() - point["temperature"].as<float>()) < 1e-5F);
        } else if (type == protocol::EnvironmentalSensorType::kLsm6dsox) {
          for (const char* axis : {"ax", "ay", "az", "gx", "gy", "gz", "peakAcceleration", "peakAngularRate"}) {
            assert(fabsf(directParsed[axis].as<float>() - point[axis].as<float>()) < 1e-4F);
          }
          assert(directParsed["steps"].isNull() == point["steps"].isNull());
          assert(directParsed["steps"].as<unsigned>() == point["steps"].as<unsigned>());
          assert(directParsed["activeSeconds"].as<unsigned>() == point["activeSeconds"].as<unsigned>());
          assert(directParsed["sampleCount"].as<uint16_t>() == point["sampleCount"].as<uint16_t>());
        } else {
          assert(fabsf(directParsed["heartRate"].as<float>() - point["heartRate"].as<float>()) < 1e-4F);
          for (size_t j = 0; j < directParsed["wave"].size(); ++j) {
            assert(directParsed["wave"][j]["t"].as<int64_t>() == point["wave"][j]["t"].as<int64_t>());
            assert(directParsed["wave"][j]["red"].as<uint32_t>() == point["wave"][j]["red"].as<uint32_t>());
            assert(directParsed["wave"][j]["infrared"].as<uint32_t>() == point["wave"][j]["infrared"].as<uint32_t>());
          }
        }
        pointBytes += expected.size();
        if (chunk.size() >= 4096) { response += chunk; chunk.clear(); ++flushes; }
      }
      chunk += "]}"; response += chunk;
      JsonDocument parsed; assert(!deserializeJson(parsed, response));
      assert(parsed["session"] == "000000000000002a");
      assert(parsed["nextOffset"].as<unsigned>() == count);
      assert(parsed["points"].size() == count);
      if (count == 128) {
        assert(flushes > 1 && append.calls < pointBytes / 32);
        printf("Recording type %u: %zu bytewise string appends reduced to %zu buffered appends\n",
               unsigned(type), pointBytes, append.calls);
      }
      for (unsigned i = 0; i < count; ++i) {
        auto point = parsed["points"][i];
        assert(point["sampleMs"].as<unsigned>() == i*1000);
        assert(point["t"].as<int64_t>() == int64_t(i*1000)-5);
        if (type == protocol::EnvironmentalSensorType::kTmp117) assert(fabsf(point["temperature"].as<float>() - (20+i/128.0F)) < .0001F);
        else if (type == protocol::EnvironmentalSensorType::kLsm6dsox) assert(fabsf(point["ax"].as<float>()-i/100.0F) < .0006F);
        else { assert(point["wave"].size() == 2); assert(point["heartRate"] == 75); }
      }
    }
  }
  {
    JsonDocument header;
    header["until"] = 42;
    for (size_t capacity : {size_t(32), size_t(48), size_t(4096)}) {
      char buffer[4096];
      std::string output;
      auto append = [](char* dst, size_t cap, size_t& used, size_t index) {
        return station::appendLit(dst, cap, used, "{\"t\":") &&
               station::appendU32(dst, cap, used, index) &&
               station::appendRawChar(dst, cap, used, '}');
      };
      auto emit = [&](const char* data, size_t len) { output.append(data, len); return true; };
      assert(station::writePointPage(header, 128, buffer, capacity, capacity - 4, append, emit));
      JsonDocument result;
      assert(!deserializeJson(result, output));
      assert(result["until"] == 42 && result["points"].size() == 128);
      for (unsigned i = 0; i < 128; ++i) assert(result["points"][i]["t"] == i);
      output.clear();
      assert(station::writePointPage(header, 0, buffer, capacity, capacity - 4, append, emit));
      assert(output == "{\"until\":42,\"points\":[]}");
      output.clear();
      assert(!station::writePointPage(header, 1, buffer, 12, 8, append, emit) && output.empty());
      assert(!station::writePointPage(header, 128, buffer, capacity, capacity - 4, append,
                                      [](const char*, size_t) { return false; }));
    }
  }
  // Malformed optical frame count above kOpticalBatchSize must be clamped.
  {
    recording::Record malformed{};
    malformed.type = protocol::EnvironmentalSensorType::kMax30102;
    malformed.values.optical.count = 255;
    JsonDocument point;
    station::recordingPointJson(point, malformed);
    assert(point["wave"].size() == protocol::kOpticalBatchSize);
    char directBuf[768];
    size_t directLen = 0;
    assert(station::appendRecordingPointJson(directBuf, sizeof(directBuf), directLen, malformed));
    JsonDocument directParsed;
    assert(!deserializeJson(directParsed, directBuf, directLen));
    assert(directParsed["wave"].size() == protocol::kOpticalBatchSize);
  }
  puts("Recording JSON: real ArduinoJson serializer, complete chunked pages and all three sensor types passed");
}
