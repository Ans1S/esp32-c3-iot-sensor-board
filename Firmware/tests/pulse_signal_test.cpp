#ifdef NDEBUG
#error "Regression assertions must be enabled"
#endif
#include "pulse_signal.h"
#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

// Retain the intermediate floating-point algorithms only for comparisons.
namespace sensor::pulse {
// Samples are the MAX30102's unsigned 18-bit FIFO values. Every 25-value sum
// is exact in uint32_t and double, so sliding the sum preserves the original
// centered mean, float residuals and energy accumulation order bit for bit.
// The sample accessor also permits read counting in the host regression.
template <typename Samples>
double detrend(const Samples& samples, size_t head, float* ac) {
  constexpr size_t count = lil::timing::kPulseSamples;
  size_t first = head;
  size_t next = head;
  uint32_t sum = 0;
  for (size_t i = 0; i < kMeanSamples; ++i) {
    sum += samples[next];
    if (++next == count) next = 0;
  }
  size_t center = (head + kMeanRadius) % count;
  double energy = 0;
  for (size_t i = 0; i < kAnalyzedSamples; ++i) {
    ac[i] = samples[center] - static_cast<double>(sum) / kMeanSamples;
    energy += ac[i] * ac[i];
    if (i + 1 < kAnalyzedSamples) {
      sum -= samples[first];
      sum += samples[next];
      if (++first == count) first = 0;
      if (++next == count) next = 0;
      if (++center == count) center = 0;
    }
  }
  return energy;
}

inline void correlate(const float* ac, float* correlations) {
  constexpr int count = kAnalyzedSamples;
  double xx = 0, yy = 0;
  for (int i = 0; i < count - kMaximumLag; ++i) {
    xx += ac[i] * ac[i];
    yy += ac[i + kMaximumLag] * ac[i + kMaximumLag];
  }
  // A shorter lag adds one square to the end of the first range and one
  // to the beginning of the second. All additions are nonnegative, avoiding
  // cancellation on low-energy windows. The cross-product order is unchanged.
  for (int lag = kMaximumLag; lag >= kMinimumLag; --lag) {
    double xy = 0;
    for (int i = 0; i < count - lag; ++i) xy += ac[i] * ac[i + lag];
    correlations[lag] = xx > 0 && yy > 0 ? xy / sqrt(xx * yy) : 0;
    if (lag != kMinimumLag) {
      xx += ac[count - lag] * ac[count - lag];
      yy += ac[lag - 1] * ac[lag - 1];
    }
  }
}

}  // namespace sensor::pulse

namespace {
constexpr size_t samples = lil::timing::kPulseSamples;
constexpr size_t analyzed = sensor::pulse::kAnalyzedSamples;
struct CountedSamples {
  uint32_t values[samples]{};
  mutable size_t reads = 0;
  uint32_t operator[](size_t index) const { ++reads; return values[index]; }
};

// Numerical reference: the production centered-mean loop at ff7afa3.
template <typename Input>
double reference(const Input& signal, size_t head, float* ac) {
  double energy = 0;
  for (int i = 12; i < 188; ++i) {
    double mean = 0;
    for (int j = -12; j <= 12; ++j) mean += signal[(head + i + j) % 200];
    ac[i - 12] = signal[(head + i) % 200] - mean / 25;
    energy += ac[i - 12] * ac[i - 12];
  }
  return energy;
}
[[gnu::noinline]] double original(const uint32_t* signal, size_t head, float* ac) {
  return reference(signal, head, ac);
}
[[gnu::noinline]] double optimized(const uint32_t* signal, size_t head, float* ac) {
  return sensor::pulse::detrend(signal, head, ac);
}
void referenceCorrelation(const float* ac, float* result) {
  for (int lag = 6; lag <= 51; ++lag) {
    double xy = 0, xx = 0, yy = 0;
    for (size_t i = 0; i < analyzed - lag; ++i) {
      xy += ac[i] * ac[i + lag];
      xx += ac[i] * ac[i];
      yy += ac[i + lag] * ac[i + lag];
    }
    result[lag] = xx > 0 && yy > 0 ? xy / sqrt(xx * yy) : 0;
  }
}
void verify() {
  CountedSamples input;
  uint32_t random = 0x743921;
  size_t cases = 0, beforeReads = 0, afterReads = 0;
  size_t equalCorrelations = 0, correlations = 0;
  for (size_t pattern = 0; pattern < 96; ++pattern) {
    for (size_t i = 0; i < samples; ++i) {
      random = random * 1664525U + 1013904223U;
      input.values[i] = pattern == 0 ? 0 : pattern == 1 ? 0x3FFFF :
          pattern == 2 ? (i & 1 ? 0x3FFFF : 0) :
          pattern == 3 ? i * 1000 : pattern == 4 ? (i == 199 ? 0x3FFFF : 0) :
          pattern < 14 ? static_cast<uint32_t>(100000 + 4000 *
              sin(i * 2 * 3.141592653589793 * (35 + (pattern - 5) * 20) / 1500)) :
          random & 0x3FFFF;
    }
    for (size_t head = 0; head < samples; ++head) {
      float expected[analyzed], actual[analyzed];
      input.reads = 0;
      const double before = reference(input, head, expected);
      beforeReads = input.reads;
      input.reads = 0;
      const double after = sensor::pulse::detrend(input, head, actual);
      afterReads = input.reads;
      assert(!memcmp(expected, actual, sizeof(actual)));
      assert(!memcmp(&before, &after, sizeof(before)));
      assert(beforeReads == 4576 && afterReads == 551);
      float expectedLags[52], actualLags[52];
      referenceCorrelation(expected, expectedLags);
      sensor::pulse::correlate(actual, actualLags);
      int32_t acInt25[analyzed]{};
      float intLags[52];
      for (float& lag : intLags) lag = 2.0F;  // Also verify explicit zero output.
      input.reads = 0;
      const int64_t energyInt25 = sensor::pulse::detrendInt25Energy(input, head, acInt25);
      assert(input.reads == 551);
      sensor::pulse::correlateInt25(acInt25, energyInt25, intLags);
      assert((before == 0.0) == (energyInt25 == 0ULL));
      for (int lag = 6; lag <= 51; ++lag) {
        assert(fabs(actualLags[lag] - expectedLags[lag]) <= 0.00000012F);
        int64_t xx = 0, yy = 0, xy = 0;
        for (size_t i = 0; i < analyzed - lag; ++i) {
          const int64_t a = acInt25[i], b = acInt25[i + lag];
          xx += a * a;
          yy += b * b;
          xy += a * b;
        }
        const float exact = xx && yy ? double(xy) / sqrt(double(xx) * double(yy)) : 0;
        assert(intLags[lag] == exact);
        assert(fabs(intLags[lag] - expectedLags[lag]) <= 0.00000012F);
        equalCorrelations += !memcmp(&actualLags[lag], &expectedLags[lag], sizeof(float));
        ++correlations;
      }
      ++cases;
    }
  }
  printf("Pulse detrending: %zu bit-identical windows, %zu -> %zu sample reads per window\n",
         cases, beforeReads, afterReads);
  printf("Pulse autocorrelation: %zu/%zu bit-identical lags against 4.4.4\n",
         equalCorrelations, correlations);
}
void benchmark() {
  constexpr size_t runs = 9, iterations = 20000;
  double timings[2][runs]{}, sums[2][runs]{};
  for (size_t run = 0; run < runs; ++run) {
    for (size_t order = 0; order < 2; ++order) {
      const size_t version = (run + order) % 2;
      uint32_t signal[samples];
      for (size_t i = 0; i < samples; ++i) signal[i] = 100000 + i * 101;
      float ac[analyzed];
      double checksum = 0;
      const auto start = std::chrono::steady_clock::now();
      for (size_t i = 0; i < iterations; ++i) {
        signal[i % samples] ^= 1U;
        checksum += version ? optimized(signal, i % samples, ac) : original(signal, i % samples, ac);
      }
      timings[version][run] = std::chrono::duration<double, std::micro>(
          std::chrono::steady_clock::now() - start).count() / iterations;
      sums[version][run] = checksum;
    }
    assert(sums[0][run] == sums[1][run]);
  }
  for (size_t version = 0; version < 2; ++version) {
    std::sort(timings[version], timings[version] + runs);
    printf("%s host detrending: runs=%zu iterations=%zu median=%.6f us/window range=%.6f..%.6f us/window checksum=%.17g\n",
           version ? "After" : "Before", runs, iterations, timings[version][runs / 2],
           timings[version][0], timings[version][runs - 1], sums[version][0]);
  }

  constexpr size_t correlationIterations = 1000;
  const auto correlationFunctions = std::array{referenceCorrelation, sensor::pulse::correlate};
  for (size_t run = 0; run < runs; ++run) {
    for (size_t order = 0; order < correlationFunctions.size(); ++order) {
      const size_t version = (run + order) % correlationFunctions.size();
      float ac[analyzed], correlations[52];
      for (size_t i = 0; i < analyzed; ++i) ac[i] = 1000 * sin(i * 0.42);
      double checksum = 0;
      const auto start = std::chrono::steady_clock::now();
      for (size_t i = 0; i < correlationIterations; ++i) {
        ac[i % analyzed] += 1;
        correlationFunctions[version](ac, correlations);
        checksum += correlations[6 + i % 46];
      }
      timings[version][run] = std::chrono::duration<double, std::micro>(
          std::chrono::steady_clock::now() - start).count() / correlationIterations;
      sums[version][run] = checksum;
    }
    assert(fabs(sums[0][run] - sums[1][run]) < 0.00001);
  }
  for (size_t version = 0; version < 2; ++version) {
    std::sort(timings[version], timings[version] + runs);
    printf("%s host autocorrelation: runs=%zu iterations=%zu median=%.6f us/window range=%.6f..%.6f\n",
           version ? "After" : "Before", runs, correlationIterations,
           timings[version][runs / 2], timings[version][0], timings[version][runs - 1]);
  }
}
}  // namespace
int main(int argc, char** argv) {
  verify();
  if (argc == 2 && !strcmp(argv[1], "--benchmark")) benchmark();
}
