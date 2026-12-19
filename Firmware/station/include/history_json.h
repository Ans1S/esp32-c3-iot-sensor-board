#pragma once

#include <ArduinoJson.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "paged_history.h"
#include "history_binary.h"

namespace station {

// Fast single-precision float-to-ASCII and integer formatters tuned for
// Xtensa LX7 (ESP32-S3): 2-digit LUT avoids 64-bit __udivdi3 and runtime
// divisions; FPU rounding avoids libm lroundf/vfprintf overhead.
inline constexpr char kDigits200[201] =
    "0001020304050607080910111213141516171819"
    "2021222324252627282930313233343536373839"
    "4041424344454647484950515253545556575859"
    "6061626364656667686970717273747576777879"
    "8081828384858687888990919293949596979899";

inline bool appendRawBytes(char* dst, size_t cap, size_t& len,
                           const char* src, size_t n) {
  if (len >= cap || n >= cap - len) return false;
  memcpy(dst + len, src, n);
  len += n;
  return true;
}

template <size_t N>
inline bool appendLit(char* dst, size_t cap, size_t& len, const char (&lit)[N]) {
  return appendRawBytes(dst, cap, len, lit, N - 1);
}

inline bool appendRawStr(char* dst, size_t cap, size_t& len, const char* s) {
  return appendRawBytes(dst, cap, len, s, strlen(s));
}

inline bool appendRawChar(char* dst, size_t cap, size_t& len, char c) {
  if (len >= cap || cap - len <= 1) return false;
  dst[len++] = c;
  return true;
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2")]]
#endif
inline bool appendU32(char* dst, size_t cap, size_t& len, uint32_t v) {
  if (v < 10U) return appendRawChar(dst, cap, len, static_cast<char>('0' + v));
  char tmp[10];
  size_t pos = sizeof(tmp);
  while (v >= 100U) {
    const uint32_t q = v / 100U;
    const uint32_t r = (v - q * 100U) * 2U;
    v = q;
    tmp[--pos] = kDigits200[r + 1U];
    tmp[--pos] = kDigits200[r];
  }
  if (v >= 10U) {
    const uint32_t r = v * 2U;
    tmp[--pos] = kDigits200[r + 1U];
    tmp[--pos] = kDigits200[r];
  } else {
    tmp[--pos] = static_cast<char>('0' + v);
  }
  return appendRawBytes(dst, cap, len, tmp + pos, sizeof(tmp) - pos);
}

inline bool appendI32(char* dst, size_t cap, size_t& len, int32_t v) {
  if (v < 0) {
    const size_t saved = len;
    if (!appendRawChar(dst, cap, len, '-') ||
        !appendU32(dst, cap, len, 0U - static_cast<uint32_t>(v))) {
      len = saved;
      return false;
    }
    return true;
  }
  return appendU32(dst, cap, len, static_cast<uint32_t>(v));
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
inline bool appendU64(char* dst, size_t cap, size_t& len, uint64_t v) {
  if (v <= UINT32_MAX) return appendU32(dst, cap, len, static_cast<uint32_t>(v));
  char tmp[20];
  size_t pos = sizeof(tmp);
  while (v >= 100ULL) {
    const uint64_t q = v / 100ULL;
    const uint32_t r = static_cast<uint32_t>(v - q * 100ULL) * 2U;
    v = q;
    tmp[--pos] = kDigits200[r + 1U];
    tmp[--pos] = kDigits200[r];
  }
  if (v >= 10ULL) {
    const uint32_t r = static_cast<uint32_t>(v) * 2U;
    tmp[--pos] = kDigits200[r + 1U];
    tmp[--pos] = kDigits200[r];
  } else {
    tmp[--pos] = static_cast<char>('0' + v);
  }
  return appendRawBytes(dst, cap, len, tmp + pos, sizeof(tmp) - pos);
}

inline bool appendI64(char* dst, size_t cap, size_t& len, int64_t v) {
  if (v < 0) {
    const size_t saved = len;
    if (!appendRawChar(dst, cap, len, '-') ||
        !appendU64(dst, cap, len, 0ULL - static_cast<uint64_t>(v))) {
      len = saved;
      return false;
    }
    return true;
  }
  return appendU64(dst, cap, len, static_cast<uint64_t>(v));
}

// RFC-8259 JSON string serializer (emits surrounding quotes and escapes
// quotation marks, backslashes, and all control characters < 0x20).
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
inline bool appendJsonString(char* dst, size_t cap, size_t& len, const char* s) {
  const size_t saved = len;
  if (!appendRawChar(dst, cap, len, '"')) return false;
  if (s) {
    static constexpr char kHex[] = "0123456789abcdef";
    const auto* p = reinterpret_cast<const unsigned char*>(s);
    while (*p != '\0') {
      const unsigned char* start = p;
      while (*p >= 0x20U && *p != '"' && *p != '\\') ++p;
      if (p > start) {
        if (!appendRawBytes(dst, cap, len, reinterpret_cast<const char*>(start),
                            static_cast<size_t>(p - start))) {
          len = saved;
          return false;
        }
      }
      if (*p == '\0') break;
      const unsigned char c = *p++;
      char esc[6];
      size_t escLen = 2;
      esc[0] = '\\';
      switch (c) {
        case '"':  esc[1] = '"'; break;
        case '\\': esc[1] = '\\'; break;
        case '\b': esc[1] = 'b'; break;
        case '\f': esc[1] = 'f'; break;
        case '\n': esc[1] = 'n'; break;
        case '\r': esc[1] = 'r'; break;
        case '\t': esc[1] = 't'; break;
        default:
          esc[1] = 'u';
          esc[2] = '0';
          esc[3] = '0';
          esc[4] = kHex[c >> 4];
          esc[5] = kHex[c & 0x0FU];
          escLen = 6;
          break;
      }
      if (!appendRawBytes(dst, cap, len, esc, escLen)) {
        len = saved;
        return false;
      }
    }
  }
  if (!appendRawChar(dst, cap, len, '"')) {
    len = saved;
    return false;
  }
  return true;
}

// Exact integer formatter for milli-scaled unsigned quantities (e.g. millivolts
// -> volts) without floating-point division or __divsf3 on Xtensa LX7.
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2")]]
#endif
inline bool appendMilliU32(char* dst, size_t cap, size_t& len, uint32_t milli) {
  const uint32_t whole = milli / 1000U;
  const uint32_t frac = milli - whole * 1000U;
  if (!appendU32(dst, cap, len, whole)) return false;
  if (frac == 0U) return true;
  const uint32_t hi = frac / 100U;
  const uint32_t lo = frac - hi * 100U;
  const char* pair = kDigits200 + lo * 2U;
  const size_t width = pair[1] != '0' ? 4 : lo ? 3 : 2;
  if (len >= cap || width >= cap - len) return false;
  dst[len++] = '.';
  dst[len++] = static_cast<char>('0' + hi);
  if (width >= 3) dst[len++] = pair[0];
  if (width == 4) dst[len++] = pair[1];
  return true;
}

inline bool appendDecimalParts(char* dst, size_t cap, size_t& len,
                               uint32_t whole, uint32_t frac, uint8_t d) {
  if (!appendU32(dst, cap, len, whole)) return false;
  if (d == 0 || frac == 0) return true;
  if (!appendRawChar(dst, cap, len, '.')) return false;
  char fracBuf[6];
  // Fill pairs from right to left, then the leading odd digit if present.
  unsigned pos = d;
  while (pos >= 2) {
    const uint32_t q = frac / 100U;
    const uint32_t pair = (frac - q * 100U) * 2U;
    fracBuf[--pos] = kDigits200[pair + 1];
    fracBuf[--pos] = kDigits200[pair];
    frac = q;
  }
  if (pos) fracBuf[0] = static_cast<char>('0' + frac);
  size_t fracLen = d;
  while (fracLen > 0 && fracBuf[fracLen - 1] == '0') --fracLen;
  return appendRawBytes(dst, cap, len, fracBuf, fracLen);
}

// Legacy samples already store fixed-point integers. Keep their precision
// without converting through float, double and printf for every field.
namespace detail {
inline bool appendLegacyNumberBytes(char* dst, size_t cap, size_t& len,
                                    const char* key, size_t keyLen, uint32_t value) {
  return appendRawBytes(dst, cap, len, key, keyLen) && appendU32(dst, cap, len, value);
}
inline bool appendLegacyScaledBytes(char* dst, size_t cap, size_t& len,
                                    const char* key, size_t keyLen, int32_t value, uint8_t digits) {
  if (!appendRawBytes(dst, cap, len, key, keyLen)) return false;
  if (value < 0 && !appendRawChar(dst, cap, len, '-')) return false;
  const uint32_t magnitude = value < 0 ? 0U - uint32_t(value) : uint32_t(value);
  if (digits == 3) return appendMilliU32(dst, cap, len, magnitude);
  if (digits == 2) {
    const uint32_t q = magnitude / 100U;
    return appendDecimalParts(dst, cap, len, q, magnitude - q * 100U, 2);
  }
  const uint32_t q = magnitude / 10U;
  return appendDecimalParts(dst, cap, len, q, magnitude - q * 10U, 1);
}
template <size_t N>
inline bool appendLegacyNumber(char* dst, size_t cap, size_t& len,
                               const char (&key)[N], uint32_t value) {
  return appendLegacyNumberBytes(dst, cap, len, key, N - 1, value);
}
template <size_t N>
inline bool appendLegacyScaled(char* dst, size_t cap, size_t& len,
                               const char (&key)[N], int32_t value, uint8_t digits) {
  return appendLegacyScaledBytes(dst, cap, len, key, N - 1, value, digits);
}
}  // namespace detail

inline bool appendLegacyPoint(char* dst, size_t cap, size_t& len, const HistorySample& s) {
  using namespace lil::protocol;
  if (!detail::appendLegacyNumber(dst, cap, len, "{\"t\":", s.timestamp) ||
      (s.timestamp && !appendLit(dst, cap, len, "000")) ||
      !detail::appendLegacyNumber(dst, cap, len, ",\"sensorType\":", s.sensorType) ||
      !detail::appendLegacyNumber(dst, cap, len, ",\"pcbVersion\":", s.pcbVersion) ||
      !detail::appendLegacyNumber(dst, cap, len, ",\"iaqAccuracy\":", s.iaqAccuracy)) return false;
  const uint16_t flags = s.capabilities;
  if (flags & kMotion) {
    if (!detail::appendLegacyScaled(dst, cap, len, ",\"ax\":", s.accelerationMilliG[0], 3) ||
        !detail::appendLegacyScaled(dst, cap, len, ",\"ay\":", s.accelerationMilliG[1], 3) ||
        !detail::appendLegacyScaled(dst, cap, len, ",\"az\":", s.accelerationMilliG[2], 3) ||
        !detail::appendLegacyScaled(dst, cap, len, ",\"gx\":", s.angularRateDeciDps[0], 1) ||
        !detail::appendLegacyScaled(dst, cap, len, ",\"gy\":", s.angularRateDeciDps[1], 1) ||
        !detail::appendLegacyScaled(dst, cap, len, ",\"gz\":", s.angularRateDeciDps[2], 1) ||
        !detail::appendLegacyScaled(dst, cap, len, ",\"peakAcceleration\":", s.peakAccelerationMilliG, 3) ||
        !detail::appendLegacyScaled(dst, cap, len, ",\"peakAngularRate\":", s.peakAngularRateDeciDps, 1) ||
        !(s.motionOverrun ? appendLit(dst, cap, len, ",\"motionOverrun\":true")
                          : appendLit(dst, cap, len, ",\"motionOverrun\":false")))
      return false;
  }
  return (!(flags & kTemperature) || detail::appendLegacyScaled(dst, cap, len, ",\"temperature\":", s.temperatureCentiC, 2)) &&
         (!(flags & kHumidity) || detail::appendLegacyScaled(dst, cap, len, ",\"humidity\":", s.humidityCentiPercent, 2)) &&
         (!(flags & kPressure) || detail::appendLegacyScaled(dst, cap, len, ",\"pressure\":", s.pressureDeciHpa, 1)) &&
         (!(flags & kIaq) || !s.iaqAccuracy || detail::appendLegacyScaled(dst, cap, len, ",\"iaq\":", s.iaqDeci, 1)) &&
         (!(flags & kGasResistance) || (appendLit(dst, cap, len, ",\"gas\":") &&
             appendMilliU32(dst, cap, len, s.gasResistanceOhms))) &&
         (!(flags & kBattery) || detail::appendLegacyScaled(dst, cap, len, ",\"battery\":", s.batteryMillivolts, 3)) &&
         appendRawChar(dst, cap, len, '}');
}

// Called for finite magnitudes above 2000, with at most six decimals.
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
inline bool appendScaledFloatLarge(char* dst, size_t cap, size_t& len,
                                   float v, uint8_t d) {
  if (v < 0 && !appendRawChar(dst, cap, len, '-')) return false;
  const float magnitude = fabsf(v);
  if (magnitude > 4294967040.0F) return appendU32(dst, cap, len, 4294967000U);
  uint32_t whole = static_cast<uint32_t>(magnitude);
  // A binary32 above 1024 has at most 13 fractional bits. Multiply by
  // 5^d and shift by 13-d to round exactly without a 64-bit division.
  static constexpr uint16_t powersOfFive[] = {1, 5, 25, 125, 625, 3125, 15625};
  const uint32_t fraction = static_cast<uint32_t>((magnitude - static_cast<float>(whole)) * 8192.0F);
  if (!fraction) return appendU32(dst, cap, len, whole);
  const uint32_t power = powersOfFive[d];
  uint32_t frac = (fraction * power + (1U << (12 - d))) >> (13 - d);
  if (frac == (power << d)) {
    ++whole;
    frac = 0;
  }
  return appendDecimalParts(dst, cap, len, whole, frac, d);
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2"), gnu::noinline]]
#endif
inline bool appendScaledFloat(char* dst, size_t cap, size_t& len,
                              float v, uint8_t maxDecimals = 4) {
  if (!isfinite(v)) return appendLit(dst, cap, len, "null");
  const uint8_t d = maxDecimals > 6 ? 6 : maxDecimals;
  // Pure single-precision FPU + 32-bit constant-divisor fast path covers all
  // normal sensor measurements (TMP117 <= 2000 C, LSM6DSOX <= 32 g at d=6,
  // and all environmental/gyro values <= 200000 at d<=4) with zero double
  // soft-float or 64-bit __udivdi3 calls on Xtensa LX7.
  const float fastLimit = d == 6 ? 2000.0F : (d == 5 ? 20000.0F : 200000.0F);
  if (fabsf(v) > fastLimit) {
    return appendScaledFloatLarge(dst, cap, len, v, d);
  }
  static constexpr float kPow10F[] = {1.0F, 10.0F, 100.0F, 1000.0F, 10000.0F, 100000.0F, 1000000.0F};
  const float x = v * kPow10F[d];
  // Adding 0.5 directly can change an already integral odd float at 2^23.
  // Round the fractional part only, with half steps away from zero.
  int32_t scaled = static_cast<int32_t>(x);
  const float fraction = x - static_cast<float>(scaled);
  if (fraction >= 0.5F) ++scaled;
  else if (fraction <= -0.5F) --scaled;
  if (scaled < 0 && !appendRawChar(dst, cap, len, '-')) return false;
  const uint32_t mag = static_cast<uint32_t>(scaled < 0 ? -scaled : scaled);
  uint32_t whole = mag;
  uint32_t frac = 0;
  // Compile-time constant divisors emit Xtensa muluh + shift instead of quou.
  if (d == 6) {
    whole = mag / 1000000U;
    frac = mag - whole * 1000000U;
  } else if (d == 5) {
    whole = mag / 100000U;
    frac = mag - whole * 100000U;
  } else if (d == 4) {
    whole = mag / 10000U;
    frac = mag - whole * 10000U;
  } else if (d == 3) {
    whole = mag / 1000U;
    frac = mag - whole * 1000U;
  } else if (d == 2) {
    whole = mag / 100U;
    frac = mag - whole * 100U;
  } else if (d == 1) {
    whole = mag / 10U;
    frac = mag - whole * 10U;
  }
  return appendDecimalParts(dst, cap, len, whole, frac, d);
}

// Stable, versioned column names. Null in an array means that the legacy
// object omitted that field; zero and false remain real measurements.
inline constexpr const char* kHistoryColumns[] = {
  "t", "sensorType", "pcbVersion", "iaqAccuracy", "gap", "temperature",
  "humidity", "pressure", "iaq", "gas", "battery", "ax", "ay", "az",
  "gx", "gy", "gz", "peakAcceleration", "peakAngularRate",
  "eco2", "tvoc", "distanceMm", "signalRate", "ambientRate", "rangeStatus",
  "spectral", "spectralGain", "spectralIntMs"
};
inline constexpr size_t kHistoryColumnCount = sizeof(kHistoryColumns) / sizeof(kHistoryColumns[0]);

inline uint32_t historyColumnMask(const NormalHistoryPoint* points, size_t count) {
  uint32_t mask = (1U << 0) | (1U << 1) | (1U << 3) | (1U << 4);
  uint16_t capabilities = 0;
  for (size_t i = 0; i < count; ++i) {
    const auto& t = points[i].telemetry;
    if (t.pcbVersion) mask |= 1U << 2;
    // Accuracy must belong to the same point as the IAQ capability.
    capabilities |= t.iaqAccuracy ? t.capabilities : (t.capabilities & ~lil::protocol::kIaq);
  }
  if (capabilities & lil::protocol::kTemperature) mask |= 1U << 5;
  if (capabilities & lil::protocol::kHumidity) mask |= 1U << 6;
  if (capabilities & lil::protocol::kPressure) mask |= 1U << 7;
  if (capabilities & lil::protocol::kIaq) mask |= 1U << 8;
  if (capabilities & lil::protocol::kGasResistance) mask |= 1U << 9;
  if (capabilities & lil::protocol::kBattery) mask |= 1U << 10;
  if (capabilities & lil::protocol::kMotion) mask |= 0xffU << 11;
  if (capabilities & lil::protocol::kAirQualityGas) mask |= 3U << 19;
  if (capabilities & lil::protocol::kDistance) mask |= 15U << 21;
  if (capabilities & lil::protocol::kSpectral) mask |= 7U << 25;
  return mask;
}

inline void historyPointJson(JsonDocument& row, const NormalHistoryPoint& point) {
  const auto& t = point.telemetry;
  const uint16_t caps = t.capabilities;
  row["t"] = uint64_t(point.timestamp) * 1000;
  row["sensorType"] = static_cast<uint8_t>(t.sensorType);
  if (t.pcbVersion) row["pcbVersion"] = t.pcbVersion;
  row["iaqAccuracy"] = t.iaqAccuracy;
  row["gap"] = bool(t.live.flags & lil::protocol::kLiveGap) || t.motion.fifoOverrun;
  if (caps & lil::protocol::kTemperature) row["temperature"] = float(t.temperatureC);
  if (caps & lil::protocol::kHumidity) row["humidity"] = float(t.humidityPercent);
  if (caps & lil::protocol::kPressure) row["pressure"] = float(t.pressureHpa);
  if ((caps & lil::protocol::kIaq) && t.iaqAccuracy) row["iaq"] = float(t.iaq);
  if (caps & lil::protocol::kGasResistance) row["gas"] = t.gasResistanceOhms / 1000.0F;
  if (caps & lil::protocol::kBattery) row["battery"] = t.batteryMillivolts / 1000.0F;
  if (caps & lil::protocol::kMotion) {
    static constexpr char keys[][3] = {"ax", "ay", "az", "gx", "gy", "gz"};
    for (size_t axis = 0; axis < 6; ++axis)
      row[keys[axis]] = float(axis < 3 ? t.motion.accelerationG[axis] : t.motion.angularRateDps[axis - 3]);
    row["peakAcceleration"] = float(t.motion.peakAccelerationG);
    row["peakAngularRate"] = float(t.motion.peakAngularRateDps);
  }
  if (caps & lil::protocol::kAirQualityGas) {
    row["eco2"] = uint16_t(t.extended.airQuality.eco2Ppm);
    row["tvoc"] = uint16_t(t.extended.airQuality.tvocPpb);
  }
  if (caps & lil::protocol::kDistance) {
    row["distanceMm"] = uint16_t(t.extended.distance.distanceMm);
    row["signalRate"] = uint16_t(t.extended.distance.signalRateKcps);
    row["ambientRate"] = uint16_t(t.extended.distance.ambientRateKcps);
    row["rangeStatus"] = uint8_t(t.extended.distance.rangeStatus);
  }
  if (caps & lil::protocol::kSpectral) {
    JsonArray sp = row["spectral"].to<JsonArray>();
    for (size_t ch = 0; ch < 10; ++ch) sp.add(uint16_t(t.extended.spectral.channels[ch]));
    row["spectralGain"] = uint8_t(t.extended.spectral.gainCode);
    row["spectralIntMs"] = uint16_t(t.extended.spectral.integrationMs);
  }
}

inline void compactHistoryPointJson(JsonDocument& result, const JsonDocument& row, uint32_t mask) {
  JsonArray values = result.to<JsonArray>();
  for (size_t i = 0; i < kHistoryColumnCount; ++i)
    if (mask & (1UL << i)) values.add(row[kHistoryColumns[i]]);
}

// Direct zero-DOM compact array-v1 serializer (avoids building two
// ArduinoJson documents per history row on ESP32-S3).
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2")]]
#endif
inline bool appendCompactHistoryPoint(char* dst, size_t cap, size_t& len,
                                      const NormalHistoryPoint& point,
                                      uint32_t mask) {
  const auto& t = point.telemetry;
  const uint16_t capabilities = t.capabilities;
  if (!appendRawChar(dst, cap, len, '[')) return false;
  bool first = true;
  uint32_t rem = mask & ((1UL << kHistoryColumnCount) - 1UL);
  while (rem != 0U) {
    const uint32_t col = static_cast<uint32_t>(__builtin_ctz(rem));
    rem &= rem - 1U;
    if (!first) {
      if (!appendRawChar(dst, cap, len, ',')) return false;
    } else {
      first = false;
    }
    bool ok = true;
    switch (col) {
      case 0:
        ok = point.timestamp == 0
                 ? appendRawChar(dst, cap, len, '0')
                 : (appendU32(dst, cap, len, point.timestamp) &&
                    appendLit(dst, cap, len, "000"));
        break;
      case 1: ok = appendU32(dst, cap, len, static_cast<uint8_t>(t.sensorType)); break;
      case 2: ok = t.pcbVersion ? appendU32(dst, cap, len, t.pcbVersion) : appendLit(dst, cap, len, "null"); break;
      case 3: ok = appendU32(dst, cap, len, t.iaqAccuracy); break;
      case 4: ok = (bool(t.live.flags & lil::protocol::kLiveGap) || t.motion.fifoOverrun) ? appendLit(dst, cap, len, "true") : appendLit(dst, cap, len, "false"); break;
      case 5: {
        const uint8_t tempDecimals =
            t.sensorType == lil::protocol::EnvironmentalSensorType::kTmp117 ? 6 : 4;
        ok = (capabilities & lil::protocol::kTemperature)
                 ? appendScaledFloat(dst, cap, len, float(t.temperatureC), tempDecimals)
                 : appendLit(dst, cap, len, "null");
        break;
      }
      case 6: ok = (capabilities & lil::protocol::kHumidity) ? appendScaledFloat(dst, cap, len, float(t.humidityPercent), 3) : appendLit(dst, cap, len, "null"); break;
      case 7: ok = (capabilities & lil::protocol::kPressure) ? appendScaledFloat(dst, cap, len, float(t.pressureHpa), 3) : appendLit(dst, cap, len, "null"); break;
      case 8: ok = ((capabilities & lil::protocol::kIaq) && t.iaqAccuracy) ? appendScaledFloat(dst, cap, len, float(t.iaq), 2) : appendLit(dst, cap, len, "null"); break;
      case 9: ok = (capabilities & lil::protocol::kGasResistance) ? appendScaledFloat(dst, cap, len, t.gasResistanceOhms * 0.001F, 3) : appendLit(dst, cap, len, "null"); break;
      case 10: ok = (capabilities & lil::protocol::kBattery) ? appendMilliU32(dst, cap, len, uint32_t(t.batteryMillivolts)) : appendLit(dst, cap, len, "null"); break;
      case 11: case 12: case 13:
        ok = (capabilities & lil::protocol::kMotion) ? appendScaledFloat(dst, cap, len, float(t.motion.accelerationG[col - 11]), 6) : appendLit(dst, cap, len, "null"); break;
      case 14: case 15: case 16:
        ok = (capabilities & lil::protocol::kMotion) ? appendScaledFloat(dst, cap, len, float(t.motion.angularRateDps[col - 14]), 4) : appendLit(dst, cap, len, "null"); break;
      case 17:
        ok = (capabilities & lil::protocol::kMotion) ? appendScaledFloat(dst, cap, len, float(t.motion.peakAccelerationG), 6) : appendLit(dst, cap, len, "null"); break;
      case 18:
        ok = (capabilities & lil::protocol::kMotion) ? appendScaledFloat(dst, cap, len, float(t.motion.peakAngularRateDps), 4) : appendLit(dst, cap, len, "null"); break;
      case 19:
        ok = (capabilities & lil::protocol::kAirQualityGas) ? appendU32(dst, cap, len, uint16_t(t.extended.airQuality.eco2Ppm)) : appendLit(dst, cap, len, "null"); break;
      case 20:
        ok = (capabilities & lil::protocol::kAirQualityGas) ? appendU32(dst, cap, len, uint16_t(t.extended.airQuality.tvocPpb)) : appendLit(dst, cap, len, "null"); break;
      case 21:
        ok = (capabilities & lil::protocol::kDistance) ? appendU32(dst, cap, len, uint16_t(t.extended.distance.distanceMm)) : appendLit(dst, cap, len, "null"); break;
      case 22:
        ok = (capabilities & lil::protocol::kDistance) ? appendU32(dst, cap, len, uint16_t(t.extended.distance.signalRateKcps)) : appendLit(dst, cap, len, "null"); break;
      case 23:
        ok = (capabilities & lil::protocol::kDistance) ? appendU32(dst, cap, len, uint16_t(t.extended.distance.ambientRateKcps)) : appendLit(dst, cap, len, "null"); break;
      case 24:
        ok = (capabilities & lil::protocol::kDistance) ? appendU32(dst, cap, len, uint8_t(t.extended.distance.rangeStatus)) : appendLit(dst, cap, len, "null"); break;
      case 25:
        if (capabilities & lil::protocol::kSpectral) {
          ok = appendRawChar(dst, cap, len, '[');
          for (size_t ch = 0; ok && ch < 10; ++ch) {
            if (ch > 0) ok = appendRawChar(dst, cap, len, ',');
            if (ok) ok = appendU32(dst, cap, len, uint16_t(t.extended.spectral.channels[ch]));
          }
          if (ok) ok = appendRawChar(dst, cap, len, ']');
        } else {
          ok = appendLit(dst, cap, len, "null");
        }
        break;
      case 26:
        ok = (capabilities & lil::protocol::kSpectral) ? appendU32(dst, cap, len, uint8_t(t.extended.spectral.gainCode)) : appendLit(dst, cap, len, "null"); break;
      case 27:
        ok = (capabilities & lil::protocol::kSpectral) ? appendU32(dst, cap, len, uint16_t(t.extended.spectral.integrationMs)) : appendLit(dst, cap, len, "null"); break;
      default: break;
    }
    if (!ok) return false;
  }
  return appendRawChar(dst, cap, len, ']');
}

// Compact 4-byte-aligned binary wire format (format=bin-v1) for high-speed
// zero-JSON live streaming from ESP32-S3 directly to browser DataView/TypedArray.
struct BinaryLiveHeader {
  uint32_t magic;          // 0x31424357 ("WCB1")
  uint16_t version;        // 1
  uint16_t recordSize;     // sizeof(BinaryLiveRecord) == 68
  uint32_t count;
  uint32_t bucketMs;
};
struct BinaryLiveRecord {
  uint32_t id;
  uint32_t ageMs;
  uint32_t measurementAgeMs;
  uint32_t estimateAgeMs;
  uint16_t windowMs;
  uint16_t capabilities;
  uint16_t flags;
  uint8_t sensorType;
  uint8_t pulseStatus;
  uint8_t quality;
  uint8_t motionOverrun;
  uint16_t batteryMv;
  float temperatureC;
  float ax;
  float ay;
  float az;
  float gx;
  float gy;
  float gz;
  float peakAccel;
  float peakGyro;
  float heartRate;
};
static_assert(sizeof(BinaryLiveHeader) == 16);
static_assert(sizeof(BinaryLiveRecord) == 68);

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2")]]
#endif
inline void packBinaryLiveRecord(BinaryLiveRecord& out,
                                 const lil::protocol::TelemetryPayload& t,
                                 uint32_t receivedMs, uint32_t nowMs) {
  const uint32_t ageMs = static_cast<uint32_t>(nowMs - receivedMs);
  const bool timed = (t.live.flags & lil::protocol::kLiveTimingKnown) != 0;
  out.id = receivedMs;
  out.ageMs = ageMs;
  out.measurementAgeMs = ageMs + (timed && t.live.acquisitionAgeMs != UINT16_MAX ? t.live.acquisitionAgeMs : 0U);
  out.estimateAgeMs = ageMs + (timed && t.live.estimateAgeMs != UINT16_MAX ? t.live.estimateAgeMs : 0U);
  out.windowMs = t.live.windowMs;
  out.capabilities = t.capabilities;
  out.flags = t.flags;
  out.sensorType = static_cast<uint8_t>(t.sensorType);
  out.pulseStatus = t.pulse.status;
  out.quality = t.pulse.quality;
  out.motionOverrun = t.motion.fifoOverrun;
  out.batteryMv = t.batteryMillivolts;
  out.temperatureC = t.temperatureC;
  // The packed telemetry source may be unaligned. Copy all eight floats together.
  using Motion = lil::protocol::MotionReading;
  constexpr size_t offset = offsetof(BinaryLiveRecord, ax);
  constexpr size_t bytes = offsetof(Motion, sampleCount);
  static_assert(offsetof(BinaryLiveRecord, gx) == offset + offsetof(Motion, angularRateDps) &&
                offsetof(BinaryLiveRecord, peakAccel) == offset + offsetof(Motion, peakAccelerationG) &&
                offsetof(BinaryLiveRecord, peakGyro) == offset + offsetof(Motion, peakAngularRateDps) &&
                offsetof(BinaryLiveRecord, heartRate) == offset + bytes);
  memcpy(reinterpret_cast<uint8_t*>(&out) + offset, &t.motion, bytes);
  out.heartRate = t.pulse.beatsPerMinute;
}

// Consume a private live snapshot in place. Each output row ends before
// the next input row, and the temporary protects the overlapping first row.
template <class Sample>
inline void packLiveBatch(Sample* samples, size_t count, uint32_t nowMs) {
  static_assert(sizeof(Sample) >= sizeof(BinaryLiveRecord));
  auto* bytes = reinterpret_cast<uint8_t*>(samples);
  BinaryLiveRecord row;
  for (size_t i = 0; i < count; ++i) {
    packBinaryLiveRecord(row, samples[i].telemetry, samples[i].receivedMs, nowMs);
    memcpy(bytes + i * sizeof(row), &row, sizeof(row));
  }
}

inline bool appendLivePointJson(char* cb, size_t capacity, size_t& clen,
                                const lil::protocol::TelemetryPayload& t,
                                uint32_t receivedMs, uint32_t now) {
  const auto capabilities = t.capabilities;
  const uint32_t ageMs = static_cast<uint32_t>(now - receivedMs);
  const bool timed = (t.live.flags & lil::protocol::kLiveTimingKnown) != 0;
  const uint32_t measAge = ageMs + (timed && t.live.acquisitionAgeMs != UINT16_MAX ? t.live.acquisitionAgeMs : 0U);
  const uint32_t estAge = ageMs + (timed && t.live.estimateAgeMs != UINT16_MAX ? t.live.estimateAgeMs : 0U);
  const bool gap = t.motion.fifoOverrun || (t.live.flags & lil::protocol::kLiveGap);
  bool ok = appendLit(cb, capacity, clen, "{\"id\":") &&
            appendU32(cb, capacity, clen, receivedMs) &&
            appendLit(cb, capacity, clen, ",\"sensorType\":") &&
            appendU32(cb, capacity, clen, static_cast<uint8_t>(t.sensorType)) &&
            appendLit(cb, capacity, clen, ",\"ageMs\":") &&
            appendU32(cb, capacity, clen, ageMs) &&
            appendLit(cb, capacity, clen, ",\"measurementAgeMs\":") &&
            appendU32(cb, capacity, clen, measAge) &&
            appendLit(cb, capacity, clen, ",\"windowMs\":") &&
            appendU32(cb, capacity, clen, uint16_t(t.live.windowMs)) &&
            appendLit(cb, capacity, clen, ",\"estimateAgeMs\":") &&
            appendU32(cb, capacity, clen, estAge) &&
            appendRawStr(cb, capacity, clen, gap ? ",\"gap\":true" : ",\"gap\":false");
  if (ok && timed && t.live.count <= lil::protocol::kOpticalBatchSize) {
    ok = appendLit(cb, capacity, clen, ",\"wave\":[");
    for (uint8_t j = 0; ok && j < t.live.count; ++j) {
      ok = (!j || appendRawChar(cb, capacity, clen, ',')) &&
           appendLit(cb, capacity, clen, "{\"ageMs\":") &&
           appendU32(cb, capacity, clen, ageMs + t.live.optical[j].ageMs) &&
           appendLit(cb, capacity, clen, ",\"red\":") &&
           appendU32(cb, capacity, clen, uint32_t(t.live.optical[j].red)) &&
           appendLit(cb, capacity, clen, ",\"infrared\":") &&
           appendU32(cb, capacity, clen, uint32_t(t.live.optical[j].infrared)) &&
           appendRawChar(cb, capacity, clen, '}');
    }
    ok = ok && appendRawChar(cb, capacity, clen, ']');
  }
  if (ok && !(t.flags & lil::protocol::kSensorReadFailed)) {
    if ((capabilities & lil::protocol::kTemperature) && (!timed || (t.live.flags & lil::protocol::kLiveSampleFresh))) {
      ok = appendLit(cb, capacity, clen, ",\"temperature\":") &&
           appendScaledFloat(cb, capacity, clen, float(t.temperatureC), 4);
    }
    if (ok && (capabilities & lil::protocol::kMotion) && !t.motion.fifoOverrun) {
      static constexpr char kAxisKeys[][7] = {
          ",\"ax\":", ",\"ay\":", ",\"az\":", ",\"gx\":", ",\"gy\":", ",\"gz\":"};
      for (int axis = 0; ok && axis < 6; ++axis) {
        ok = appendLit(cb, capacity, clen, kAxisKeys[axis]) &&
             appendScaledFloat(cb, capacity, clen,
                               float(axis < 3 ? t.motion.accelerationG[axis] : t.motion.angularRateDps[axis - 3]),
                               axis < 3 ? 4 : 3);
      }
      ok = ok && appendLit(cb, capacity, clen, ",\"peakAcceleration\":") &&
           appendScaledFloat(cb, capacity, clen, float(t.motion.peakAccelerationG), 4) &&
           appendLit(cb, capacity, clen, ",\"peakAngularRate\":") &&
           appendScaledFloat(cb, capacity, clen, float(t.motion.peakAngularRateDps), 3);
    }
    if (ok && (capabilities & lil::protocol::kOptical)) {
      ok = appendLit(cb, capacity, clen, ",\"red\":") &&
           appendU32(cb, capacity, clen, uint32_t(t.pulse.red)) &&
           appendLit(cb, capacity, clen, ",\"infrared\":") &&
           appendU32(cb, capacity, clen, uint32_t(t.pulse.infrared));
    }
    if (ok && (capabilities & lil::protocol::kHeartRate) && (!timed || (t.live.flags & lil::protocol::kLiveEstimateFresh))) {
      ok = appendLit(cb, capacity, clen, ",\"heartRate\":") &&
           appendScaledFloat(cb, capacity, clen, float(t.pulse.beatsPerMinute), 2);
    }
  }
  ok = ok && appendRawStr(cb, capacity, clen, t.motion.fifoOverrun ? ",\"motionOverrun\":true" : ",\"motionOverrun\":false") &&
       appendLit(cb, capacity, clen, ",\"pulseStatus\":") &&
       appendU32(cb, capacity, clen, t.pulse.status) &&
       appendLit(cb, capacity, clen, ",\"quality\":") &&
       appendU32(cb, capacity, clen, t.pulse.quality);
  if (ok && (t.live.flags & lil::protocol::kMotionFeedbackPresent)) {
    ok = appendLit(cb, capacity, clen, ",\"steps\":") &&
         appendU32(cb, capacity, clen, uint16_t(t.motionFeedback.steps)) &&
         appendLit(cb, capacity, clen, ",\"activeSeconds\":") &&
         appendU32(cb, capacity, clen, uint16_t(t.motionFeedback.activeSeconds));
  }
  if (ok && (capabilities & lil::protocol::kBattery)) {
    ok = appendLit(cb, capacity, clen, ",\"battery\":") &&
         appendMilliU32(cb, capacity, clen, t.batteryMillivolts);
  }
  return ok && appendRawChar(cb, capacity, clen, '}');
}

}  // namespace station
