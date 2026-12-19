#pragma once
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <vector>

inline std::mutex testPreferencesMutex;
inline std::map<std::string, std::vector<uint8_t>> testPreferencesMap;

class Preferences {
 public:
  bool begin(const char*, bool) { return true; }
  size_t getBytesLength(const char* key) {
    std::lock_guard<std::mutex> lock(testPreferencesMutex);
    auto it = testPreferencesMap.find(key);
    return it == testPreferencesMap.end() ? 0 : it->second.size();
  }
  size_t getBytes(const char* key, void* output, size_t size) {
    std::lock_guard<std::mutex> lock(testPreferencesMutex);
    auto it = testPreferencesMap.find(key);
    if (it == testPreferencesMap.end() || it->second.size() != size) return 0;
    std::memcpy(output, it->second.data(), size);
    return size;
  }
  size_t putBytes(const char* key, const void* bytes, size_t size) {
    std::lock_guard<std::mutex> lock(testPreferencesMutex);
    const auto* data = static_cast<const uint8_t*>(bytes);
    testPreferencesMap[key].assign(data, data + size);
    return size;
  }
};
