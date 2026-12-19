#pragma once
#include <atomic>
#include <cstdint>
inline std::atomic<int64_t> testTimeUs{1000000};
inline int64_t esp_timer_get_time() { return testTimeUs.load(std::memory_order_relaxed); }
