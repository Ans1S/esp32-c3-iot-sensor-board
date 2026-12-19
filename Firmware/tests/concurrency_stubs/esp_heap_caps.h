#pragma once
#include <atomic>
#include <cstdlib>
constexpr int MALLOC_CAP_SPIRAM = 1;
constexpr int MALLOC_CAP_8BIT = 2;
constexpr int MALLOC_CAP_INTERNAL = 4;
inline std::atomic<size_t> testAllocations{0};
inline std::atomic<size_t> testSpiramFreeBytes{4 * 1024 * 1024};
inline std::atomic<size_t> testInternalFreeBytes{1024 * 1024};
inline void* heap_caps_malloc(size_t size, int) {
  testAllocations.fetch_add(1, std::memory_order_relaxed);
  return std::malloc(size);
}
inline void* heap_caps_calloc(size_t count, size_t size, int) {
  testAllocations.fetch_add(1, std::memory_order_relaxed);
  return std::calloc(count, size);
}
inline void heap_caps_free(void* pointer) { std::free(pointer); }
inline size_t heap_caps_get_free_size(int capabilities) {
  return (capabilities & MALLOC_CAP_SPIRAM)
             ? testSpiramFreeBytes.load(std::memory_order_relaxed)
             : testInternalFreeBytes.load(std::memory_order_relaxed);
}
