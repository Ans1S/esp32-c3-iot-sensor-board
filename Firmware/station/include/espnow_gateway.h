#pragma once

#include <Arduino.h>
#include <atomic>
#include <esp_now.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <memory>

#include "lil_protocol.h"
#include "ota_protocol.h"
#include "radio_send_guard.h"
#include "recording_protocol.h"
#include "sensor_registry.h"
#include "thingspeak_service.h"
#include "wifi_service.h"

namespace station {

constexpr size_t kStationReceiveCapacity =
    sizeof(lil::protocol::TelemetryPacket) > sizeof(lil::ota::Packet)
        ? sizeof(lil::protocol::TelemetryPacket)
        : sizeof(lil::ota::Packet);
static_assert(sizeof(lil::protocol::TelemetryPacket) <= kStationReceiveCapacity &&
              sizeof(lil::recording::StatusPacket) <= kStationReceiveCapacity &&
              sizeof(lil::recording::UploadPacket) <= kStationReceiveCapacity &&
              sizeof(lil::recording::AckPacket) <= kStationReceiveCapacity);

struct EspNowRxEvent {
  bool archiveReply = false;
  bool batchRx = false;
  uint8_t batchSlot = 0;
  uint32_t generation = 0;
  uint32_t receivedAt = 0;
  uint8_t sourceMac[6]{};
  int8_t rssi = 0;
  uint16_t length = 0;
  uint8_t data[kStationReceiveCapacity];  // Only the first length bytes belong to the frame.
};

struct EspNowPersistenceEvent {
  uint32_t receivedAt = 0;
  uint32_t generation = 0;
  uint32_t sequence = 0;
  uint8_t sourceMac[6]{};
  int8_t rssi = 0;
  bool queueCloudUpload = false;
  SensorConfig responseConfig{};
  lil::protocol::TelemetryPayload telemetry{};
};
struct EspNowArchiveEvent {
  uint8_t sourceMac[6]{};
  uint32_t generation = 0;
  uint32_t sequence = 0;
  bool isBatch = false;
  uint8_t batchSlot = 0;
  lil::recording::Upload recording{};
  lil::recording::BatchUploadHeader batchHeader{};
  uint16_t batchBytes = 0;
};

class EspNowGateway {
 public:
  static constexpr size_t kBatchWireCapacity =
      sizeof(lil::protocol::PacketHeader) +
      sizeof(lil::recording::BatchUploadHeader) +
      lil::recording::kMaxBatchPayloadBytes;
  bool begin(SensorRegistry& registry, ThingSpeakService& thingSpeak,
             WifiService& wifi);
  void pauseForReset();
  uint32_t receivedPackets() const;
  uint32_t invalidPackets() const;
  uint32_t droppedPackets() const;
  uint32_t persistenceDrops() const { return persistenceDrops_.load(); }
  uint32_t peerFailures() const { return peerFailures_.load(); }
  uint32_t replyBusyDrops() const { return replyBusyDrops_.load(std::memory_order_relaxed); }
  uint32_t replyMacFailures() const { return replyMacFailures_.load(std::memory_order_relaxed); }

 private:
  static void receiveCallback(const esp_now_recv_info_t* info,
                              const uint8_t* data, int length);
  static void sendCallback(const wifi_tx_info_t* info,
                           esp_now_send_status_t status);
  static void taskEntry(void* context);
  static void persistenceTaskEntry(void* context);
  static void archiveTaskEntry(void* context);
  void taskLoop();
  void persistenceTaskLoop();
  void handle(const EspNowRxEvent& event);
  [[gnu::noinline]] void handleRecording(const EspNowRxEvent& event,
                                         lil::protocol::MessageType type);
  [[gnu::noinline]] void handleOta(const EspNowRxEvent& event);
  [[gnu::noinline]] void handleTelemetry(const EspNowRxEvent& event);
  void persist(const EspNowPersistenceEvent& event);
  void persistArchive(const EspNowArchiveEvent& event);
  void sendResponse(const uint8_t mac[6], const void* packet, size_t size,
                    int8_t rssi = 0, bool forceLowRate = false);
  bool pruneObsoletePeers();
  bool ensurePeer(const uint8_t mac[6], int8_t rssi = 0, bool forceLowRate = false);

  static std::atomic<EspNowGateway*> instance_;
  SensorRegistry* registry_ = nullptr;
  ThingSpeakService* thingSpeak_ = nullptr;
  WifiService* wifi_ = nullptr;
  QueueHandle_t receiveQueue_ = nullptr;
  QueueHandle_t persistenceQueue_ = nullptr;
  QueueHandle_t archiveQueue_ = nullptr;
  TaskHandle_t archiveTask_ = nullptr;
  TaskHandle_t task_ = nullptr;
  TaskHandle_t persistenceTask_ = nullptr;
  RadioSendGuard sendGuard_{};
  std::atomic<uint32_t> persistenceDrops_{0};
  std::atomic<uint32_t> peerFailures_{0};
  std::atomic<uint32_t> replyBusyDrops_{0};
  std::atomic<uint32_t> replyMacFailures_{0};
  std::atomic<uint32_t> receivedPackets_{0};
  std::atomic<uint32_t> invalidPackets_{0};
  std::atomic<uint32_t> droppedPackets_{0};
  std::atomic<bool> pausedForReset_{false};
  struct PeerEntry {
    uint64_t macKey = 0;
    uint8_t rateTier = 0xFF;  // 0: 1M_L, 1: 6M, 2: 12M, 3: 24M, 0xFF: unset
    uint8_t successStreak = 0;
    uint8_t lowRateCooldown = 0;
  };
  PeerEntry peerCache_[ESP_NOW_MAX_TOTAL_PEER_NUM]{};
  size_t peerCacheCount_ = 0;
  uint64_t lastSendMacKey_ = 0;
  std::atomic<bool> lastSendFailed_{false};
  static constexpr size_t kBatchPoolSlots = 4;
  std::unique_ptr<uint8_t[]> otaWireBuffer_;
  uint8_t* batchRxPool_ = nullptr;
  std::atomic<bool> batchRxBusy_[kBatchPoolSlots]{};
  uint8_t* batchPersistPool_ = nullptr;
  std::atomic<bool> batchPersistBusy_[kBatchPoolSlots]{};
};

}  // namespace station
