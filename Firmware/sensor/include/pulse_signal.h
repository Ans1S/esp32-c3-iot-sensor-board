#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include "sensor_timing.h"

namespace sensor::pulse {
constexpr size_t kMeanRadius = 12;
constexpr size_t kMeanSamples = 2 * kMeanRadius + 1;
constexpr size_t kAnalyzedSamples = lil::timing::kPulseSamples - 2 * kMeanRadius;
constexpr int kMinimumLag = 6, kMaximumLag = 51;
static_assert(kAnalyzedSamples > kMaximumLag);
static_assert(kMeanSamples * uint64_t(0x3FFFF) <= UINT32_MAX);

// Exact scaled-integer detrending and autocorrelation for FPU-less RV32IMC.
// ac25[i] = 25 * samples[center] - sum(25 samples) is exact in int32_t
// (|ac25| <= 25 * 262143 < 6.6e6), and every sum of up to 176 squared/cross
// products (<= 7.6e15) is exact in int64_t using hardware RV32IM mul/mulh.
template <typename Samples>
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2")]]
#endif
int64_t detrendInt25Energy(const Samples& samples, size_t head, int32_t* ac25) {
  constexpr size_t count = lil::timing::kPulseSamples;
  size_t first = head;
  size_t next = head;
  uint32_t sum = 0;
  for (size_t i = 0; i < kMeanSamples; ++i) {
    sum += samples[next];
    if (++next == count) next = 0;
  }
  size_t center = head + kMeanRadius;
  if (center >= count) center -= count;
  int64_t energy625 = 0;
  for (size_t i = 0; i < kAnalyzedSamples; ++i) {
    const int32_t residual =
        static_cast<int32_t>(samples[center] * kMeanSamples) -
        static_cast<int32_t>(sum);
    ac25[i] = residual;
    energy625 += static_cast<int64_t>(residual) * residual;
    if (i + 1 < kAnalyzedSamples) {
      sum -= samples[first];
      sum += samples[next];
      if (++first == count) first = 0;
      if (++next == count) next = 0;
      if (++center == count) center = 0;
    }
  }
  return energy625;
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::optimize("O2")]]
#endif
inline void correlateInt25(const int32_t* ac25, int64_t energy625, float* correlations) {
  constexpr int count = kAnalyzedSamples;
  // Detrending already summed all squares. For lag L, remove the last L
  // samples from xx and the first L from yy. Integer subtraction is exact.
  int64_t xx = energy625, yy = energy625;
  for (int lag = 1; lag <= kMaximumLag; ++lag) {
    const int32_t a = ac25[count - lag];
    const int32_t b = ac25[lag - 1];
    xx -= static_cast<int64_t>(a) * a;
    yy -= static_cast<int64_t>(b) * b;
    if (lag < kMinimumLag) continue;
    if (xx <= 0 || yy <= 0) {
      // Removing more squares cannot restore signal energy.
      for (; lag <= kMaximumLag; ++lag) correlations[lag] = 0.0F;
      return;
    }
    int64_t xy = 0;
    const int32_t* p = ac25;
    const int32_t* q = ac25 + lag;
    const int32_t* end = ac25 + (count - lag);
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 2
#endif
    while (p < end) {
      xy += static_cast<int64_t>(*p++) * (*q++);
    }
    if (xy != 0) {
      correlations[lag] = static_cast<float>(
          static_cast<double>(xy) /
          sqrt(static_cast<double>(xx) * static_cast<double>(yy)));
    } else {
      correlations[lag] = 0.0F;
    }
  }
}
}  // namespace sensor::pulse
