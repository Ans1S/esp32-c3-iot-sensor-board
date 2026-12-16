#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <atomic>
#include <esp_partition.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <memory>
#include "ota_protocol.h"

namespace station {
class OtaService {
 public:
  bool begin();
  bool startUpload(const uint8_t mac[6], String& error);
  bool upload(const uint8_t* bytes, size_t size);
  bool finishUpload(String& error);
  void abortUpload();
  bool cancel();
  bool forget(const uint8_t* mac = nullptr);
  bool respond(const uint8_t mac[6], const lil::ota::Packet& request,
               lil::ota::Packet& response);
  size_t respondWire(const uint8_t mac[6], const lil::ota::Packet& request,
                     uint8_t* wireOut, size_t wireCap);
  // Non-blocking hint for telemetry replies: returns true when an active OTA
  // job targets this node or the station has not yet recorded its firmware ID.
  bool needsHello(const uint8_t mac[6]) const;
  void json(JsonObject output);
 private:
  struct Job {
    uint32_t magic = 0;
    uint8_t mac[6]{};
    lil::ota::Manifest manifest{};
    lil::ota::State state = lil::ota::State::Waiting;
    lil::ota::Failure failure = lil::ota::Failure::None;
    uint32_t confirmed = 0;
  } job_;
  struct Node { uint8_t mac[6]{}; lil::ota::Identity identity{}; } nodes_[19]{};
  const Node* findReportedNode(const uint8_t mac[6]) const;
  bool save(const Job& job);
  bool saveProgress(lil::ota::State state, lil::ota::Failure failure, uint32_t confirmed);
  bool save() { return save(job_); }
  bool readImage(uint32_t offset, uint8_t* output, size_t size);
  void resetTransfer();
  void clearReadCache();
  static constexpr size_t kReadCacheSize = 8 * lil::ota::kBlockSize;
#ifdef ESP_PLATFORM
  static constexpr size_t kPsramReadCacheSize = 32768;
  uint8_t* readCache_ = nullptr;
  size_t readCacheCapacity_ = 0;
  bool readCachePsram_ = false;
#else
  std::unique_ptr<uint8_t[]> readCache_;
#endif
  uint32_t readCacheOffset_ = 0;
  size_t readCacheBytes_ = 0;
  SemaphoreHandle_t mutex_ = nullptr;
  Preferences preferences_;
  const esp_partition_t* partition_ = nullptr;
  std::atomic<bool> uploading_{false};
  bool uploadFailed_ = false;
  uint32_t written_ = 0;
  uint32_t erased_ = 0;
  uint64_t lastRequestMs_ = 0;
  uint32_t activeNonce_ = 0;
  bool hasActiveNonce_ = false;
};
extern OtaService otaService;
}
