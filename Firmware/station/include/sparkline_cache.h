#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "app_config.h"
#include "lil_protocol.h"

namespace station {

// Compact binary wire format for dashboard tile background sparklines ("WCS1").
constexpr uint32_t kSparklineMagic = 0x31534357UL;  // "WCS1"
constexpr uint16_t kSparklineVersion = 1U;

enum class SparkMetric : uint8_t {
  kNone = 0,
  kTemperature = 1,
  kHumidity = 2,
  kPressure = 3,
  kIaq = 4,
  kGas = 5,
  kBattery = 6,
  kEco2 = 7,
  kTvoc = 8,
  kDistanceMm = 9,
  kSignalRate = 10,
  kSpectralClear = 11,
  kSpectralNir = 12,
  kAmbientRate = 13,
};

struct SparklineWireHeader {
  uint32_t magic;
  uint16_t version;
  uint16_t sensorCount;
};
static_assert(sizeof(SparklineWireHeader) == 8);

struct SparklineWireSensor {
  uint8_t mac[6];
  uint8_t seriesCount;
  uint8_t reserved;
  uint32_t revision;
};
static_assert(sizeof(SparklineWireSensor) == 12);

struct SparklineWireSeriesHeader {
  uint8_t metricId;
  uint8_t count;
};
static_assert(sizeof(SparklineWireSeriesHeader) == 2);

namespace spark_hw {

// Xtensa LX7 (ESP32-S3) single-cycle branchless integer min/max instructions.
// Host builds use bit-identical C++ equivalents for deterministic testing.
#if defined(__XTENSA__)
__attribute__((always_inline)) inline int32_t minI32(int32_t a, int32_t b) {
  int32_t result;
  asm("min %0, %1, %2" : "=r"(result) : "r"(a), "r"(b));
  return result;
}

__attribute__((always_inline)) inline int32_t maxI32(int32_t a, int32_t b) {
  int32_t result;
  asm("max %0, %1, %2" : "=r"(result) : "r"(a), "r"(b));
  return result;
}
#else
inline int32_t minI32(int32_t a, int32_t b) { return a < b ? a : b; }
inline int32_t maxI32(int32_t a, int32_t b) { return a > b ? a : b; }
#endif

// Minimum Y-span in fixed-point raw units per metric so minor sensor noise does
// not exaggerate nearly flat curves.
inline constexpr int32_t minSpanForMetric(SparkMetric metric) {
  switch (metric) {
    case SparkMetric::kTemperature: return 100;   // 1.00 C
    case SparkMetric::kHumidity: return 400;      // 4.00 %
    case SparkMetric::kPressure: return 30;       // 3.0 hPa
    case SparkMetric::kIaq: return 300;           // 30.0 IAQ
    case SparkMetric::kGas: return 400;           // 40.0 kOhm (deci-kOhm)
    case SparkMetric::kBattery: return 80;        // 80 mV
    case SparkMetric::kEco2: return 120;          // 120 ppm
    case SparkMetric::kTvoc: return 40;           // 40 ppb
    case SparkMetric::kDistanceMm: return 40;     // 40 mm
    case SparkMetric::kSignalRate: return 100;    // 100 kcps
    case SparkMetric::kSpectralClear: return 100; // 100 counts
    case SparkMetric::kSpectralNir: return 50;    // 50 counts
    case SparkMetric::kAmbientRate: return 100;   // 100 kcps
    default: return 1;
  }
}

// Quantizes a circular int16_t ring buffer [head, count] into chronological
// uint8_t [0..255] values using zero floating-point math, branchless Xtensa
// min/max instructions, and a single Q16 reciprocal multiply instead of
// per-element division.
template <size_t kCapacity>
inline void quantizeRing(const int16_t* __restrict raw, uint8_t head,
                         uint8_t count, int32_t minSpan,
                         uint8_t* __restrict out) {
  if (count == 0) return;
  const size_t n = count > kCapacity ? kCapacity : count;
  const size_t start = (n == kCapacity) ? head : 0U;

  // Pass 1: find [minVal, maxVal] using hardware min/max instructions.
  int32_t minVal = raw[start];
  int32_t maxVal = minVal;
  size_t idx = start;
  for (size_t i = 1; i < n; ++i) {
    if (++idx == kCapacity) idx = 0;
    const int32_t v = raw[idx];
    minVal = minI32(minVal, v);
    maxVal = maxI32(maxVal, v);
  }

  // Enforce minimum span symmetrically around the midpoint.
  int32_t span = maxVal - minVal;
  if (span < minSpan) {
    const int32_t pad = (minSpan - span) >> 1;
    minVal -= pad;
    span = minSpan;
  }

  // Single division outside the loop: Q16 fixed-point reciprocal for 0..255.
  // Adding (span >> 1) gives nearest-integer rounding on the multiply-shift.
  const uint32_t uSpan = static_cast<uint32_t>(span);
  const uint32_t invQ16 = ((255UL << 16) + (uSpan >> 1)) / uSpan;

  // Pass 2: linearize ring and scale with 2-cycle multiply + shift + min clamp.
  idx = start;
  for (size_t i = 0; i < n; ++i) {
    const int32_t diff = maxI32(0, static_cast<int32_t>(raw[idx]) - minVal);
    const uint32_t scaled = (static_cast<uint32_t>(diff) * invQ16 + 0x8000UL) >> 16;
    out[i] = static_cast<uint8_t>(minI32(static_cast<int32_t>(scaled), 255));
    if (++idx == kCapacity) idx = 0;
  }
}

inline int16_t clampI16(int32_t value) {
  return static_cast<int16_t>(minI32(maxI32(value, -32768), 32767));
}

inline int16_t clampU16ToI16(uint32_t value) {
  return static_cast<int16_t>(value > 32767U ? 32767U : value);
}

}  // namespace spark_hw

// Cache-line aligned, zero-allocation per-sensor sparkline ring cache.
// Total footprint for 19 sensors x 6 channels x 24 points is ~8.7 KB.
class SparklineCache {
 public:
  static constexpr size_t kPoints = 24;
  static constexpr size_t kChannels = 6;
  static constexpr size_t kMaxWireBytes =
      sizeof(SparklineWireHeader) +
      kMaxSensors * (sizeof(SparklineWireSensor) +
                     kChannels * (sizeof(SparklineWireSeriesHeader) + kPoints));

  struct alignas(4) Channel {
    int16_t raw[kPoints]{};
    uint8_t quantized[kPoints]{};
    SparkMetric metric = SparkMetric::kNone;
    uint8_t head = 0;
    uint8_t count = 0;
    uint8_t dirty = 0;
  };

  struct alignas(4) Node {
    uint8_t mac[6]{};
    uint8_t occupied = 0;
    uint8_t hydrated = 0;
    uint8_t sensorType = 0;
    uint8_t reserved[3]{};
    uint32_t revision = 0;
    uint32_t lastTimestamp = 0;
    Channel channels[kChannels]{};
  };

  void resetAll() {
    memset(nodes_, 0, sizeof(nodes_));
  }

  void clear(const uint8_t mac[6]) {
    const int idx = findIndex(mac);
    if (idx < 0) return;
    memset(&nodes_[idx], 0, sizeof(Node));
  }

  bool isHydrated(const uint8_t mac[6]) const {
    const int idx = findIndex(mac);
    return idx >= 0 && nodes_[idx].hydrated != 0;
  }

  void markHydrated(const uint8_t mac[6], uint32_t revision) {
    const int idx = findOrAllocate(mac);
    if (idx < 0) return;
    nodes_[idx].hydrated = 1;
    if (revision) nodes_[idx].revision = revision;
  }

  void pushSample(const uint8_t mac[6], uint32_t timestamp, uint32_t revision,
                  const lil::protocol::TelemetryPayload& telemetry) {
    const int idx = findOrAllocate(mac);
    if (idx < 0) return;
    Node& node = nodes_[idx];
    const uint8_t type = static_cast<uint8_t>(telemetry.sensorType);
    if (node.sensorType && type && node.sensorType != type) {
      memset(node.channels, 0, sizeof(node.channels));
    }
    if (type) node.sensorType = type;
    if (timestamp && timestamp <= node.lastTimestamp) return;
    node.lastTimestamp = timestamp;
    node.revision = revision;

    const uint16_t caps = telemetry.capabilities;
    const uint16_t flags = telemetry.flags;
    const bool readingFailed = (flags & lil::protocol::kSensorReadFailed) != 0;
    const bool batteryProtection = (flags & lil::protocol::kBatteryProtectionActive) != 0;
    const bool batteryFailed = (flags & lil::protocol::kBatteryReadFailed) != 0;

    if (!batteryProtection && !readingFailed) {
      if (caps & lil::protocol::kTemperature) {
        const int32_t centiC = static_cast<int32_t>(
            telemetry.temperatureC >= 0.0F ? telemetry.temperatureC * 100.0F + 0.5F
                                           : telemetry.temperatureC * 100.0F - 0.5F);
        pushChannel(node, SparkMetric::kTemperature, spark_hw::clampI16(centiC));
      }
      if (caps & lil::protocol::kHumidity) {
        const int32_t centiPct = static_cast<int32_t>(telemetry.humidityPercent * 100.0F + 0.5F);
        pushChannel(node, SparkMetric::kHumidity, spark_hw::clampI16(centiPct));
      }
      if (caps & lil::protocol::kPressure) {
        const int32_t deciHpa = static_cast<int32_t>(telemetry.pressureHpa * 10.0F + 0.5F);
        pushChannel(node, SparkMetric::kPressure, spark_hw::clampI16(deciHpa));
      }
      if ((caps & lil::protocol::kIaq) && telemetry.iaqAccuracy > 0) {
        const int32_t deciIaq = static_cast<int32_t>(telemetry.iaq * 10.0F + 0.5F);
        pushChannel(node, SparkMetric::kIaq, spark_hw::clampI16(deciIaq));
      }
      if ((caps & lil::protocol::kGasResistance) && telemetry.gasResistanceOhms > 0) {
        // Store deci-kOhm (ohms / 100) so up to 3.27 MOhm fits cleanly in int16_t.
        pushChannel(node, SparkMetric::kGas,
                    spark_hw::clampU16ToI16(telemetry.gasResistanceOhms / 100U));
      }
      if (caps & lil::protocol::kAirQualityGas) {
        pushChannel(node, SparkMetric::kEco2,
                    spark_hw::clampU16ToI16(telemetry.extended.airQuality.eco2Ppm));
        pushChannel(node, SparkMetric::kTvoc,
                    spark_hw::clampU16ToI16(telemetry.extended.airQuality.tvocPpb));
      }
      if (caps & lil::protocol::kDistance) {
        pushChannel(node, SparkMetric::kDistanceMm,
                    spark_hw::clampU16ToI16(telemetry.extended.distance.distanceMm));
        pushChannel(node, SparkMetric::kSignalRate,
                    spark_hw::clampU16ToI16(telemetry.extended.distance.signalRateKcps));
        pushChannel(node, SparkMetric::kAmbientRate,
                    spark_hw::clampU16ToI16(telemetry.extended.distance.ambientRateKcps));
      }
      if (caps & lil::protocol::kSpectral) {
        pushChannel(node, SparkMetric::kSpectralClear,
                    spark_hw::clampU16ToI16(telemetry.extended.spectral.channels[8]));
        pushChannel(node, SparkMetric::kSpectralNir,
                    spark_hw::clampU16ToI16(telemetry.extended.spectral.channels[9]));
      }
    }

    if ((caps & lil::protocol::kBattery) && !batteryFailed &&
        telemetry.batteryMillivolts >= 2000U && telemetry.batteryMillivolts <= 5000U) {
      pushChannel(node, SparkMetric::kBattery,
                  static_cast<int16_t>(telemetry.batteryMillivolts));
    }
  }

  // Serializes all matching nodes (or all occupied nodes when filterCount == 0)
  // into the compact WCS1 binary wire format. Lazily quantizes only dirty channels.
  size_t encodeBinary(uint8_t* out, size_t capacity,
                      const uint8_t (*filterMacs)[6] = nullptr,
                      size_t filterCount = 0) {
    if (!out || capacity < sizeof(SparklineWireHeader)) return 0;
    size_t offset = sizeof(SparklineWireHeader);
    uint16_t sensorCount = 0;

    for (size_t i = 0; i < kMaxSensors; ++i) {
      Node& node = nodes_[i];
      if (!node.occupied) continue;
      if (filterMacs && filterCount > 0 && !matchesFilter(node.mac, filterMacs, filterCount)) {
        continue;
      }

      uint8_t validSeries = 0;
      size_t needed = sizeof(SparklineWireSensor);
      for (size_t c = 0; c < kChannels; ++c) {
        Channel& ch = node.channels[c];
        if (ch.metric != SparkMetric::kNone && ch.count >= 2) {
          ++validSeries;
          needed += sizeof(SparklineWireSeriesHeader) + ch.count;
        }
      }
      if (!validSeries) continue;
      if (offset + needed > capacity) break;

      SparklineWireSensor hdr{};
      memcpy(hdr.mac, node.mac, 6);
      hdr.seriesCount = validSeries;
      hdr.reserved = 0;
      hdr.revision = node.revision;
      memcpy(out + offset, &hdr, sizeof(hdr));
      offset += sizeof(hdr);

      for (size_t c = 0; c < kChannels; ++c) {
        Channel& ch = node.channels[c];
        if (ch.metric == SparkMetric::kNone || ch.count < 2) continue;
        if (ch.dirty) {
          spark_hw::quantizeRing<kPoints>(
              ch.raw, ch.head, ch.count, spark_hw::minSpanForMetric(ch.metric),
              ch.quantized);
          ch.dirty = 0;
        }
        SparklineWireSeriesHeader sh{static_cast<uint8_t>(ch.metric), ch.count};
        memcpy(out + offset, &sh, sizeof(sh));
        offset += sizeof(sh);
        memcpy(out + offset, ch.quantized, ch.count);
        offset += ch.count;
      }
      ++sensorCount;
    }

    SparklineWireHeader top{kSparklineMagic, kSparklineVersion, sensorCount};
    memcpy(out, &top, sizeof(top));
    return offset;
  }

 private:
  int findIndex(const uint8_t mac[6]) const {
    for (size_t i = 0; i < kMaxSensors; ++i) {
      if (nodes_[i].occupied && memcmp(nodes_[i].mac, mac, 6) == 0) {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  int findOrAllocate(const uint8_t mac[6]) {
    int freeSlot = -1;
    for (size_t i = 0; i < kMaxSensors; ++i) {
      if (nodes_[i].occupied) {
        if (memcmp(nodes_[i].mac, mac, 6) == 0) return static_cast<int>(i);
      } else if (freeSlot < 0) {
        freeSlot = static_cast<int>(i);
      }
    }
    if (freeSlot >= 0) {
      memset(&nodes_[freeSlot], 0, sizeof(Node));
      memcpy(nodes_[freeSlot].mac, mac, 6);
      nodes_[freeSlot].occupied = 1;
    }
    return freeSlot;
  }

  static void pushChannel(Node& node, SparkMetric metric, int16_t value) {
    int slot = -1;
    int freeSlot = -1;
    for (size_t c = 0; c < kChannels; ++c) {
      if (node.channels[c].metric == metric) {
        slot = static_cast<int>(c);
        break;
      }
      if (node.channels[c].metric == SparkMetric::kNone && freeSlot < 0) {
        freeSlot = static_cast<int>(c);
      }
    }
    if (slot < 0) slot = freeSlot;
    if (slot < 0) return;
    Channel& ch = node.channels[slot];
    ch.metric = metric;
    ch.raw[ch.head] = value;
    ch.head = static_cast<uint8_t>((ch.head + 1U) % kPoints);
    if (ch.count < kPoints) ++ch.count;
    ch.dirty = 1;
  }

  static bool matchesFilter(const uint8_t mac[6],
                            const uint8_t (*filterMacs)[6], size_t count) {
    for (size_t i = 0; i < count; ++i) {
      if (memcmp(mac, filterMacs[i], 6) == 0) return true;
    }
    return false;
  }

  Node nodes_[kMaxSensors]{};
};

}  // namespace station
