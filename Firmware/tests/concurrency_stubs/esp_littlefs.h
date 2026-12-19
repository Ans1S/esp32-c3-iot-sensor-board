#pragma once
#include <LittleFS.h>
#include <esp_err.h>

inline int esp_littlefs_info(const char*, size_t* total, size_t* used) {
  *total = LittleFS.totalBytes();
  *used = LittleFS.usedBytes();
  return ESP_OK;
}
