#pragma once
#include <cassert>
#include <chrono>
#include <mutex>
#include <freertos/FreeRTOS.h>

struct RealFreeRtosMutex {
  std::timed_mutex mtx;
};
using SemaphoreHandle_t = RealFreeRtosMutex*;

inline SemaphoreHandle_t xSemaphoreCreateMutex() { return new RealFreeRtosMutex; }

inline bool xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t wait) {
  if (!mutex) return false;
  if (wait == portMAX_DELAY) {
    mutex->mtx.lock();
    return true;
  }
  if (wait == 0) {
    return mutex->mtx.try_lock();
  }
  return mutex->mtx.try_lock_for(std::chrono::milliseconds(wait));
}

inline bool xSemaphoreGive(SemaphoreHandle_t mutex) {
  assert(mutex != nullptr);
  mutex->mtx.unlock();
  return true;
}
