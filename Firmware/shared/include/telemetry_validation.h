#pragma once

#include <limits>
#include "lil_protocol.h"

namespace lil::protocol {
// Packed V5 fields may be unaligned. Only the two upper bytes of a
// little-endian binary32 are needed to reject the all-ones exponent.
inline bool finiteWireFloat(const void* field) {
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
  static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__);
  const auto* bytes = static_cast<const unsigned char*>(field);
  return (bytes[3] & 0x7f) != 0x7f || !(bytes[2] & 0x80);
}

inline bool validTelemetryValues(const TelemetryPayload& telemetry) {
  const auto type = telemetry.sensorType;
  if (!isValidSensorType(type))
    return false;
  if (static_cast<uint8_t>(telemetry.operatingMode) >
          static_cast<uint8_t>(SensorOperatingMode::kBatteryProtection) ||
      telemetry.live.count > kOpticalBatchSize) return false;
  // Failed sensors may legitimately carry unavailable float placeholders.
  // Consumers honor their failure flags instead of treating them as readings.
  if (telemetry.flags & kSensorReadFailed) return true;
  const uint16_t capabilities = telemetry.capabilities;
  if ((capabilities & kTemperature) && !finiteWireFloat(&telemetry.temperatureC)) return false;
  if ((capabilities & kHumidity) && !finiteWireFloat(&telemetry.humidityPercent)) return false;
  if ((capabilities & kPressure) && !finiteWireFloat(&telemetry.pressureHpa)) return false;
  if ((capabilities & kIaq) && (!(telemetry.flags & kBme680RawFallback)) &&
      (!finiteWireFloat(&telemetry.iaq) || telemetry.iaqAccuracy > 3)) return false;
  if ((capabilities & kGasResistance) && !finiteWireFloat(&telemetry.gasResistanceOhms)) return false;
  if (capabilities & kMotion) {
    for (size_t i = 0; i < 3; ++i)
      if (!finiteWireFloat(&telemetry.motion.accelerationG[i]) ||
          !finiteWireFloat(&telemetry.motion.angularRateDps[i])) return false;
    if (!finiteWireFloat(&telemetry.motion.peakAccelerationG) ||
        !finiteWireFloat(&telemetry.motion.peakAngularRateDps)) return false;
  }
  if ((capabilities & kHeartRate) && !finiteWireFloat(&telemetry.pulse.beatsPerMinute)) return false;
  return true;
}
}  // namespace lil::protocol
