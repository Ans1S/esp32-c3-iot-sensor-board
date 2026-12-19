#pragma once
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include "filesystem_guard.h"

struct ConcurrentFileSystem {
  mutable std::mutex mtx;
  size_t totalBytes() const { return 0x400000; }
  size_t usedBytes() const {
    std::lock_guard<std::mutex> lock(mtx);
    size_t bytes = 0;
    std::error_code ec;
    for (const char* root : {NORMAL_HISTORY_MOUNT_PATH, RECORDING_MOUNT_PATH}) {
      for (const auto& entry : std::filesystem::directory_iterator(root, ec)) {
        if (ec) break;
        std::error_code fec;
        if (entry.is_regular_file(fec) && !fec) {
          const auto sz = entry.file_size(fec);
          if (!fec) bytes += ((sz + 4095) / 4096) * 4096;
        }
      }
    }
    return bytes;
  }
};
inline ConcurrentFileSystem LittleFS;
