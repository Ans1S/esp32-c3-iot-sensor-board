#pragma once

#include <stddef.h>
#include <stdint.h>
#include "lil_protocol.h"

namespace station {

// Compact 4-byte-aligned binary normal-history wire format (format=bin-v2, "WCH2").
// Streams directly from PagedHistory's PSRAM page cache with zero intermediate
// 232-byte TelemetryPayload construction and zero float-to-ASCII conversion.
constexpr uint32_t kBinaryHistoryMagic = 0x32484357UL;  // "WCH2"
constexpr uint16_t kBinaryHistoryVersion = 2U;

struct BinaryHistoryHeader {
  uint32_t magic;
  uint16_t version;
  uint16_t headerBytes;
  uint32_t bucketSeconds;
  uint32_t capacityPoints;
  uint32_t pointsTotal;
  uint32_t durablePoints;
  uint32_t pendingPoints;
  uint32_t oldest;
  uint32_t newest;
  uint32_t until;
  uint32_t nextAfter;
  uint32_t flags;
};
static_assert(sizeof(BinaryHistoryHeader) == 48);

struct BinaryHistoryChunkHeader {
  uint8_t kind;      // 1=Env, 2=Temp, 3=Motion, 4=Extended, 0=EOF trailer
  uint8_t reserved;  // 0
  uint16_t count;    // rows following this header
};
static_assert(sizeof(BinaryHistoryChunkHeader) == 4);

struct BinaryHistoryTrailer {
  uint8_t kind;        // 0 (EOF)
  uint8_t status;      // 0=OK, 1=Stale, 2=ReadError
  uint16_t count;      // 0
  uint32_t nextAfter;  // 0 when complete
};
static_assert(sizeof(BinaryHistoryTrailer) == 8);

struct WireHistoryEnvRow {
  uint32_t timestamp;
  uint16_t capabilities;
  int16_t temperatureCentiC;
  uint16_t humidityCentiPct;
  uint16_t pressureDeciHpa;
  uint16_t iaqDeci;
  uint16_t batteryMv;
  uint32_t gasResistanceOhms;
  uint8_t iaqAccuracy;
  uint8_t sensorType;
  uint8_t pcbVersion;
  uint8_t flags;
};
static_assert(sizeof(WireHistoryEnvRow) == 24);

struct WireHistoryTempRow {
  uint32_t timestamp;
  float temperatureC;
  uint16_t capabilities;
  uint16_t batteryMv;
  uint8_t sensorType;
  uint8_t pcbVersion;
  uint8_t flags;
  uint8_t reserved;
};
static_assert(sizeof(WireHistoryTempRow) == 16);

struct WireHistoryMotionRow {
  uint32_t timestamp;
  uint16_t capabilities;
  uint16_t batteryMv;
  uint8_t sensorType;
  uint8_t pcbVersion;
  uint8_t flags;
  uint8_t reserved;
  float ax, ay, az;
  float gx, gy, gz;
  float peakAccel;
  float peakGyro;
};
static_assert(sizeof(WireHistoryMotionRow) == 44);

struct WireHistoryExtendedRow {
  uint32_t timestamp;
  uint16_t capabilities;
  uint16_t batteryMv;
  uint8_t sensorType;
  uint8_t pcbVersion;
  uint8_t flags;
  uint8_t reserved;
  uint8_t extended[24];
};
static_assert(sizeof(WireHistoryExtendedRow) == 36);
static_assert(sizeof(lil::protocol::ExtendedReading) == 24);

inline constexpr size_t wireHistoryRowSize(uint8_t kind) {
  return kind == 1 ? sizeof(WireHistoryEnvRow) :
         kind == 2 ? sizeof(WireHistoryTempRow) :
         kind == 3 ? sizeof(WireHistoryMotionRow) :
         kind == 4 ? sizeof(WireHistoryExtendedRow) : 0;
}

}  // namespace station
