#pragma once

#include <limits>
#include <stdint.h>
#include <string.h>

namespace lil::protocol {

inline uint32_t floatBits(float value) {
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
  uint32_t bits = 0;
  memcpy(&bits, &value, sizeof(bits));
  return bits;
}

inline bool finiteFloat(float value) {
  return (floatBits(value) & 0x7F800000U) != 0x7F800000U;
}

// Order-preserving signed key for all non-NaN IEEE-754 binary32 values
// (including +/-Inf), with -0.0F normalized to +0.0F.
inline int32_t floatOrderKey(float value) {
  const uint32_t bits = floatBits(value);
  if (bits == 0x80000000U) return 0;
  const uint32_t mask = (bits & 0x80000000U) ? 0x7FFFFFFFU : 0U;
  return static_cast<int32_t>(bits ^ mask);
}

// Inclusive range check [lo, hi] for finite bounds; rejects NaN and infinities.
inline bool floatInRange(float value, float lo, float hi) {
  if (!finiteFloat(value)) return false;
  const int32_t key = floatOrderKey(value);
  return key >= floatOrderKey(lo) && key <= floatOrderKey(hi);
}

// Exact IEEE-754 equality (a == b) without soft-FP library calls.
inline bool floatEqual(float a, float b) {
  const uint32_t ba = floatBits(a);
  const uint32_t bb = floatBits(b);
  if ((ba & 0x7FFFFFFFU) > 0x7F800000U || (bb & 0x7FFFFFFFU) > 0x7F800000U) {
    return false;
  }
  if (((ba | bb) & 0x7FFFFFFFU) == 0U) return true;
  return ba == bb;
}

// Exact IEEE-754 ordered comparisons against a finite threshold.
inline bool floatGreater(float value, float threshold) {
  if ((floatBits(value) & 0x7FFFFFFFU) > 0x7F800000U) return false;
  return floatOrderKey(value) > floatOrderKey(threshold);
}

inline bool floatGreaterOrEqual(float value, float threshold) {
  if ((floatBits(value) & 0x7FFFFFFFU) > 0x7F800000U) return false;
  return floatOrderKey(value) >= floatOrderKey(threshold);
}

// Clamps a finite value to finite bounds [lo, hi].
inline float floatClamp(float value, float lo, float hi) {
  const int32_t key = floatOrderKey(value);
  if (key < floatOrderKey(lo)) return lo;
  if (key > floatOrderKey(hi)) return hi;
  return value;
}

}  // namespace lil::protocol
