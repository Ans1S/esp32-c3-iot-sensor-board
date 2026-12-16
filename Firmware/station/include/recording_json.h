#pragma once

#include <algorithm>
#include <cstring>
#include <ArduinoJson.h>
#include "history_json.h"
#include "identity_text.h"
#include "recording_archive.h"
#include "web_input.h"

namespace station {
inline uint64_t recordingSession(const String& text) {
  if (text.length() != 16) return 0;
  const char* digits = text.c_str();
  uint64_t session = 0;
  for (unsigned i = 0; i < 16; ++i) {
    const int nibble = webinput::hexDigit(digits[i]);
    if (nibble < 0) return 0;
    session = (session << 4) | nibble;
  }
  return session;
}

// Append directly to the response chunk. Buffer small serializer writes so
// the chunk only needs a length update and copy once per block of JSON.
template <typename Text>
class JsonAppendWriter {
 public:
  explicit JsonAppendWriter(Text& text) : text_(text) {}
  size_t write(uint8_t byte) {
    if (failed_) return 0;
    buffer_[used_++] = static_cast<char>(byte);
    return used_ != sizeof(buffer_) || flush();
  }
  size_t write(const uint8_t* bytes, size_t size) {
    size_t written = 0;
    while (!failed_ && written < size) {
      const size_t count = std::min(size - written, sizeof(buffer_) - used_);
      memcpy(buffer_ + used_, bytes + written, count);
      used_ += count;
      if (used_ == sizeof(buffer_) && !flush()) break;
      written += count;
    }
    return written;
  }
  bool flush() {
    if (used_ != 0 && !failed_) failed_ = !text_.concat(buffer_, used_);
    used_ = 0;
    return !failed_;
  }
 private:
  Text& text_;
  char buffer_[64];
  size_t used_ = 0;
  bool failed_ = false;
};

template <typename Text>
bool appendJson(const JsonDocument& document, Text& text) {
  if (document.overflowed()) return false;
  JsonAppendWriter<Text> writer(text);
  serializeJson(document, writer);
  return writer.flush();
}

// A failed append can leave a partial row. Flush only the complete prefix,
// then retry the row (including its separator) once in an empty chunk.
template <class Append, class Flush>
bool writePointPage(const JsonDocument& header, size_t count, char* buffer,
                    size_t capacity, size_t threshold, Append append, Flush flush) {
  if (header.overflowed()) return false;
  size_t used = serializeJson(header, buffer, capacity);
  if (used < 2 || used >= capacity || buffer[used - 1] != '}') return false;
  --used;
  if (!appendLit(buffer, capacity, used, ",\"points\":[")) return false;
  for (size_t i = 0; i < count; ++i) {
    auto writeRow = [&]() {
      return (!i || appendRawChar(buffer, capacity, used, ',')) &&
             append(buffer, capacity, used, i);
    };
    const size_t prefix = used;
    if (!writeRow()) {
      if (!prefix || !flush(buffer, prefix)) return false;
      used = 0;
      if (!writeRow()) return false;
    }
    if (used >= threshold) {
      if (!flush(buffer, used)) return false;
      used = 0;
    }
  }
  return appendLit(buffer, capacity, used, "]}") && flush(buffer, used);
}

inline void recordingInfoJson(JsonObject object, const RecordingInfo& info) {
  char session[17];
  formatSessionText(info.session, session);
  object["session"] = session; object["epochMs"] = info.epochMs;
  object["durationMs"] = info.durationMs; object["expected"] = info.expected;
  object["stored"] = info.stored; object["complete"] = !info.readError && info.stored == info.expected;
  if (info.readError) object["readError"] = true;
  object["sensorType"] = static_cast<uint8_t>(info.type);
  object["availableMs"] = info.availableMs;
}

inline void recordingPointJson(JsonDocument& point, const lil::recording::Record& record) {
  const auto t = lil::recording::decode(record);
  // ArduinoJson binds scalar arguments by reference. Materialize packed wire
  // fields as values so the library never receives an unaligned scalar reference.
  point["sampleMs"] = uint32_t(record.sampleMs);
  point["t"] = int64_t(record.sampleMs) - (record.ageMs == UINT16_MAX ? 0 : record.ageMs);
  point["estimateT"] = int64_t(record.sampleMs) - (t.live.estimateAgeMs == UINT16_MAX ? 0 : t.live.estimateAgeMs);
  point["windowMs"] = uint16_t(record.windowMs);
  point["gap"] = bool(record.flags & lil::protocol::kLiveGap) || t.motion.fifoOverrun;
  if ((t.capabilities & lil::protocol::kTemperature) && (t.live.flags & lil::protocol::kLiveSampleFresh)) point["temperature"] = float(t.temperatureC);
  if (t.capabilities & lil::protocol::kMotion) {
    const char* keys[] = {"ax","ay","az","gx","gy","gz"};
    for (int axis = 0; axis < 6; ++axis) point[keys[axis]] = float(axis < 3 ? t.motion.accelerationG[axis] : t.motion.angularRateDps[axis-3]);
    point["peakAcceleration"] = float(t.motion.peakAccelerationG); point["peakAngularRate"] = float(t.motion.peakAngularRateDps);
    point["sampleCount"] = uint16_t(t.motion.sampleCount);
    if (t.live.flags & lil::protocol::kMotionFeedbackPresent) {
      point["steps"] = uint16_t(t.motionFeedback.steps);
      point["activeSeconds"] = uint16_t(t.motionFeedback.activeSeconds);
    }
  }
  if ((t.capabilities & lil::protocol::kHeartRate) && (t.live.flags & lil::protocol::kLiveEstimateFresh)) point["heartRate"] = float(t.pulse.beatsPerMinute);
  point["pulseStatus"] = uint8_t(t.pulse.status); point["quality"] = uint8_t(t.pulse.quality);
  point["battery"] = record.batteryMv / 1000.0F;
  auto wave = point["wave"].to<JsonArray>();
  const uint8_t frameCount = std::min<uint8_t>(t.live.count, lil::protocol::kOpticalBatchSize);
  for (uint8_t j = 0; j < frameCount; ++j) {
    auto frame = wave.add<JsonObject>(); frame["t"] = int64_t(record.sampleMs) - t.live.optical[j].ageMs;
    frame["red"] = uint32_t(t.live.optical[j].red); frame["infrared"] = uint32_t(t.live.optical[j].infrared);
  }
}

// A 32-bit sample time minus a 16-bit age always has a 32-bit magnitude.
inline bool appendSampleTime(char* dst, size_t cap, size_t& len,
                             uint32_t sampleMs, uint16_t ageMs) {
  if (sampleMs >= ageMs) return appendU32(dst, cap, len, sampleMs - ageMs);
  return appendRawChar(dst, cap, len, '-') && appendU32(dst, cap, len, ageMs - sampleMs);
}

// Direct zero-DOM recording-point JSON serializer: avoids building and tearing
// down an ArduinoJson document per record when streaming up to 21,000 saved
// samples to the browser.
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2")]]
#endif
inline bool appendRecordingPointJson(char* dst, size_t cap, size_t& len,
                                     const lil::recording::Record& record) {
  using Type = lil::protocol::EnvironmentalSensorType;
  const auto flags = record.flags;
  const auto capabilities = record.capabilities;
  const auto* optical = record.type == Type::kMax30102 ? &record.values.optical : nullptr;
  const bool motion = record.type == Type::kLsm6dsox;
  const bool feedback = flags & lil::protocol::kMotionFeedbackPresent;
  const bool overrun = motion && (feedback ? bool(flags & lil::protocol::kMotionStoredOverrun)
                                          : bool(record.values.motion.fifoOverrun));
  const uint32_t sampleMs = uint32_t(record.sampleMs);
  const uint16_t age = record.ageMs == UINT16_MAX ? 0 : record.ageMs;
  const uint16_t estimateAge = !optical || optical->estimateAgeMs == UINT16_MAX
                                   ? 0 : optical->estimateAgeMs;
  const bool gap = bool(record.flags & lil::protocol::kLiveGap) || overrun;
  bool ok = appendLit(dst, cap, len, "{\"sampleMs\":") &&
            appendU32(dst, cap, len, sampleMs) &&
            appendLit(dst, cap, len, ",\"t\":") &&
            appendSampleTime(dst, cap, len, sampleMs, age) &&
            appendLit(dst, cap, len, ",\"estimateT\":") &&
            appendSampleTime(dst, cap, len, sampleMs, estimateAge) &&
            appendLit(dst, cap, len, ",\"windowMs\":") &&
            appendU32(dst, cap, len, uint16_t(record.windowMs)) &&
            (gap ? appendLit(dst, cap, len, ",\"gap\":true")
                 : appendLit(dst, cap, len, ",\"gap\":false"));
  if (ok && (capabilities & lil::protocol::kTemperature) &&
      (flags & lil::protocol::kLiveSampleFresh)) {
    ok = appendLit(dst, cap, len, ",\"temperature\":") &&
         appendScaledFloat(dst, cap, len, record.type == Type::kTmp117 ? record.values.temperature : 0.0F, 6);
  }
  if (ok && (capabilities & lil::protocol::kMotion)) {
    // Both stored IMU layouts have the same prefix through sampleCount.
    alignas(4) lil::recording::MotionWithFeedback values{};
    if (motion) memcpy(static_cast<void*>(&values), &record.values,
                       feedback ? sizeof(values) : lil::recording::kMotionPrefix);
    static constexpr char keys[][7] = {
        ",\"ax\":", ",\"ay\":", ",\"az\":", ",\"gx\":", ",\"gy\":", ",\"gz\":"};
    for (unsigned axis = 0; axis < 6; ++axis) {
      const float value = axis < 3 ? values.accelerationG[axis] : values.angularRateDps[axis - 3];
      if (!appendLit(dst, cap, len, keys[axis]) ||
          !appendScaledFloat(dst, cap, len, value, axis < 3 ? 6 : 4)) return false;
    }
    ok = appendLit(dst, cap, len, ",\"peakAcceleration\":") &&
         appendScaledFloat(dst, cap, len, float(values.peakAccelerationG), 6) &&
         appendLit(dst, cap, len, ",\"peakAngularRate\":") &&
         appendScaledFloat(dst, cap, len, float(values.peakAngularRateDps), 4) &&
         appendLit(dst, cap, len, ",\"sampleCount\":") &&
         appendU32(dst, cap, len, uint16_t(values.sampleCount));
    if (ok && feedback) {
      ok = appendLit(dst, cap, len, ",\"steps\":") &&
           appendU32(dst, cap, len, uint16_t(values.feedback.steps)) &&
           appendLit(dst, cap, len, ",\"activeSeconds\":") &&
           appendU32(dst, cap, len, uint16_t(values.feedback.activeSeconds));
    }
  }
  if (ok && (capabilities & lil::protocol::kHeartRate) &&
      (flags & lil::protocol::kLiveEstimateFresh)) {
    ok = appendLit(dst, cap, len, ",\"heartRate\":") &&
         appendScaledFloat(dst, cap, len, optical ? optical->pulse.beatsPerMinute : 0.0F, 4);
  }
  ok = ok && appendLit(dst, cap, len, ",\"pulseStatus\":") &&
       appendU32(dst, cap, len, optical ? optical->pulse.status : 0) &&
       appendLit(dst, cap, len, ",\"quality\":") &&
       appendU32(dst, cap, len, optical ? optical->pulse.quality : 0) &&
       appendLit(dst, cap, len, ",\"battery\":") &&
       appendMilliU32(dst, cap, len, uint16_t(record.batteryMv)) &&
       appendLit(dst, cap, len, ",\"wave\":[");
  const uint8_t frameCount =
      optical ? std::min<uint8_t>(optical->count, lil::protocol::kOpticalBatchSize) : 0;
  for (uint8_t j = 0; ok && j < frameCount; ++j) {
    ok = (!j || appendRawChar(dst, cap, len, ',')) &&
         appendLit(dst, cap, len, "{\"t\":") &&
         appendSampleTime(dst, cap, len, sampleMs, optical->frames[j].ageMs) &&
         appendLit(dst, cap, len, ",\"red\":") &&
         appendU32(dst, cap, len, uint32_t(optical->frames[j].red)) &&
         appendLit(dst, cap, len, ",\"infrared\":") &&
         appendU32(dst, cap, len, uint32_t(optical->frames[j].infrared)) &&
         appendRawChar(dst, cap, len, '}');
  }
  return ok && appendLit(dst, cap, len, "]}");
}
}  // namespace station
