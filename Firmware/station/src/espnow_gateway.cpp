#include "espnow_gateway.h"
#include "filesystem_guard.h"
#include "ota_service.h"
#include "recording_archive.h"
#include "telemetry_validation.h"
#include "normal_history_policy.h"
#include <sys/time.h>
#include <utility>

#include <esp_wifi.h>
#ifdef ESP_PLATFORM
#include <esp_task_wdt.h>
#include <esp_timer.h>
#endif
#include "sensor_timing.h"
#include <time.h>

namespace station {

std::atomic<EspNowGateway*> EspNowGateway::instance_{nullptr};

namespace {
inline uint32_t gatewayNowMs() {
#ifdef ESP_PLATFORM
  return static_cast<uint32_t>(lil::timing::signedUsToMs(esp_timer_get_time()));
#else
  return millis();
#endif
}
// Keep enough headroom while HTTPS or the web UI is busy. The receive callback
// stays non-blocking, so Wi-Fi/ESP-NOW system work is never held up by storage.
constexpr size_t kReceiveQueueSize = 64;
constexpr size_t kPersistenceQueueSize = 64;
constexpr TickType_t kResponseCompletionWait = pdMS_TO_TICKS(80);
// Adaptive per-peer station TX rates: strong indoor links use 6/12/24 Mbps OFDM
// (cutting C3 RX time and OTA downlink airtime 5-12x) with immediate 1 Mbps
// fallback on weak RSSI, retries, or MAC failures.
constexpr TickType_t kLargeResponseCompletionWait = pdMS_TO_TICKS(180);
constexpr int8_t kStationWeakRssiDbm = -80;
constexpr int8_t kStationMediumRssiDbm = -70;
constexpr int8_t kStationStrongRssiDbm = -62;

inline void bumpSingleWriterCounter(std::atomic<uint32_t>& counter) {
  counter.store(counter.load(std::memory_order_relaxed) + 1U, std::memory_order_relaxed);
}
#ifdef ESP_PLATFORM
constexpr TickType_t kOtaBusyWait = pdMS_TO_TICKS(25);
#endif
// A permanently missing driver callback otherwise blocks every later reply.
// Allow substantial flash/Wi-Fi latency before recovering the whole radio.
constexpr uint32_t kSendStallRestartMs = 10000;

bool supportedRequest(const uint8_t* data, size_t length) {
  using namespace lil::protocol;
  MessageType type;
  if (!readPacketType(data, length, type)) return false;
  if (type == lil::recording::kRecordBatchMessage) {
    constexpr size_t kMinBatch =
        sizeof(PacketHeader) + sizeof(lil::recording::BatchUploadHeader) + 32;
    return length >= kMinBatch && length <= EspNowGateway::kBatchWireCapacity;
  }
  if (length > kStationReceiveCapacity) return false;
  if (type == MessageType::kTelemetry) {
    const size_t payloadSize = length - sizeof(PacketHeader);
    return payloadSize == sizeof(TelemetryPayload) || payloadSize == kLegacyTelemetryPayloadSize ||
        payloadSize == kMotionTelemetryPayloadSize || payloadSize == kPrecisionTelemetryPayloadSize ||
        payloadSize == kTimedTelemetryPayloadSize ||
        payloadSize == kMotionFeedbackTelemetryPayloadSize;
  }
  return (type == lil::recording::kStatusMessage && length == sizeof(lil::recording::StatusPacket)) ||
      (type == lil::recording::kRecordMessage && length == sizeof(lil::recording::UploadPacket)) ||
      (type == lil::ota::kMessageType && lil::ota::requestSizeSupported(length));
}
}

bool EspNowGateway::begin(SensorRegistry& registry,
                          ThingSpeakService& thingSpeak, WifiService& wifi) {
  registry_ = &registry;
  thingSpeak_ = &thingSpeak;
  wifi_ = &wifi;
  if (!recordingArchive.begin()) return false;
  receiveQueue_ = xQueueCreate(kReceiveQueueSize, sizeof(EspNowRxEvent));
#ifdef ESP_PLATFORM
  // Offload task-to-task persistence/archive queues (~23.3 KiB) to PSRAM to
  // preserve internal SRAM for Wi-Fi, lwIP and mbedTLS, with internal fallback.
  persistenceQueue_ = xQueueCreateWithCaps(
      kPersistenceQueueSize, sizeof(EspNowPersistenceEvent),
      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!persistenceQueue_) {
    persistenceQueue_ =
        xQueueCreate(kPersistenceQueueSize, sizeof(EspNowPersistenceEvent));
  }
  archiveQueue_ = xQueueCreateWithCaps(
      8, sizeof(EspNowArchiveEvent), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!archiveQueue_) {
    archiveQueue_ = xQueueCreate(8, sizeof(EspNowArchiveEvent));
  }
#else
  persistenceQueue_ =
      xQueueCreate(kPersistenceQueueSize, sizeof(EspNowPersistenceEvent));
  archiveQueue_ = xQueueCreate(8, sizeof(EspNowArchiveEvent));
#endif
  if (receiveQueue_ == nullptr || persistenceQueue_ == nullptr || archiveQueue_ == nullptr) {
    return false;
  }
  const size_t rxPoolBytes = kBatchPoolSlots * kBatchWireCapacity;
  const size_t persistPoolBytes = kBatchPoolSlots * lil::recording::kMaxBatchPayloadBytes;
#ifdef ESP_PLATFORM
  batchRxPool_ = static_cast<uint8_t*>(
      heap_caps_malloc(rxPoolBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!batchRxPool_) {
    batchRxPool_ = static_cast<uint8_t*>(
        heap_caps_malloc(rxPoolBytes, MALLOC_CAP_8BIT));
  }
  batchPersistPool_ = static_cast<uint8_t*>(
      heap_caps_malloc(persistPoolBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!batchPersistPool_) {
    batchPersistPool_ = static_cast<uint8_t*>(
        heap_caps_malloc(persistPoolBytes, MALLOC_CAP_8BIT));
  }
#else
  batchRxPool_ = new (std::nothrow) uint8_t[rxPoolBytes];
  batchPersistPool_ = new (std::nothrow) uint8_t[persistPoolBytes];
#endif

  pausedForReset_.store(true, std::memory_order_release);
  if (esp_now_init() != ESP_OK ||
      esp_now_register_recv_cb(receiveCallback) != ESP_OK ||
      esp_now_register_send_cb(sendCallback) != ESP_OK) {
    return false;
  }
#ifdef ESP_PLATFORM
  // Pin flash persistence and archive workers to Core 1 at priority 3 so
  // bursty telemetry/archive commits preempt loopTask HTTP (prio 2) and
  // background ThingSpeak TLS (prio 1), while keeping the latency-sensitive
  // ESP-NOW gateway on Core 0 alongside the Wi-Fi driver.
  if (xTaskCreatePinnedToCore(persistenceTaskEntry, "telemetry-store", 6144, this, 3,
                              &persistenceTask_, 1) != pdPASS) {
    return false;
  }
  if (xTaskCreatePinnedToCore(archiveTaskEntry, "recording-store", 6144, this, 3,
                              &archiveTask_, 1) != pdPASS) {
    return false;
  }
  // Keep espnow-gateway above lwIP tiT (18) and below sys_evt (20)/wifi (23)
  // so browser HTTP/TLS traffic never delays battery-sensor replies.
  if (xTaskCreatePinnedToCore(taskEntry, "espnow-gateway", 6144, this, 19,
                              &task_, 0) != pdPASS) return false;
#else
  if (xTaskCreate(persistenceTaskEntry, "telemetry-store", 6144, this, 1,
                  &persistenceTask_) != pdPASS) {
    return false;
  }
  if (xTaskCreate(archiveTaskEntry, "recording-store", 6144, this, 1, &archiveTask_) != pdPASS) return false;
  if (xTaskCreate(taskEntry, "espnow-gateway", 6144, this, 3, &task_) != pdPASS) return false;
#endif
  // Publish callbacks only after all queues and task handles are ready.
  pausedForReset_.store(false, std::memory_order_release);
  instance_.store(this, std::memory_order_release);
  return true;
}

void EspNowGateway::pauseForReset() {
  pausedForReset_.store(true, std::memory_order_release);
  instance_.store(nullptr, std::memory_order_release);
  esp_now_unregister_recv_cb();
  esp_now_unregister_send_cb();
}

void EspNowGateway::receiveCallback(const esp_now_recv_info_t* info,
                                    const uint8_t* data, int length) {
  auto* const self = instance_.load(std::memory_order_acquire);
  if (!self || self->pausedForReset_.load(std::memory_order_acquire)) return;
  if (!info || !info->src_addr || !data || length <= 0 ||
      !supportedRequest(data, static_cast<size_t>(length))) {
    self->invalidPackets_.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  EspNowRxEvent event;
  event.receivedAt = 0;
  memcpy(event.sourceMac, info->src_addr, sizeof(event.sourceMac));
  event.rssi = info->rx_ctrl != nullptr ? info->rx_ctrl->rssi : 0;
  event.length = static_cast<uint16_t>(length);
  const auto msgType = static_cast<lil::protocol::MessageType>(
      data[offsetof(lil::protocol::PacketHeader, type)]);
  if (msgType == lil::recording::kRecordBatchMessage) {
    if (!self->batchRxPool_) {
      self->droppedPackets_.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    size_t slot = kBatchPoolSlots;
    for (size_t i = 0; i < kBatchPoolSlots; ++i) {
      if (!self->batchRxBusy_[i].exchange(true, std::memory_order_acq_rel)) {
        slot = i;
        break;
      }
    }
    if (slot == kBatchPoolSlots) {
      self->droppedPackets_.fetch_add(1, std::memory_order_relaxed);
      return;
    }
    memcpy(self->batchRxPool_ + slot * kBatchWireCapacity, data, event.length);
    event.batchRx = true;
    event.batchSlot = static_cast<uint8_t>(slot);
    if (xQueueSend(self->receiveQueue_, &event, 0) != pdTRUE) {
      self->batchRxBusy_[slot].store(false, std::memory_order_release);
      self->droppedPackets_.fetch_add(1, std::memory_order_relaxed);
    }
    return;
  }
  memcpy(event.data, data, event.length);
  if (xQueueSend(self->receiveQueue_, &event, 0) != pdTRUE) {
    self->droppedPackets_.fetch_add(1, std::memory_order_relaxed);
  }
}

void EspNowGateway::sendCallback(const wifi_tx_info_t* info,
                                 esp_now_send_status_t status) {
  (void)info;
  auto* const self = instance_.load(std::memory_order_acquire);
  if (self) {
    if (status != ESP_NOW_SEND_SUCCESS) {
      self->replyMacFailures_.fetch_add(1, std::memory_order_relaxed);
      self->lastSendFailed_.store(true, std::memory_order_release);
    }
    self->sendGuard_.complete();
    xTaskNotifyGive(self->task_);
  }
}

void EspNowGateway::taskEntry(void* context) {
  static_cast<EspNowGateway*>(context)->taskLoop();
}

void EspNowGateway::persistenceTaskEntry(void* context) {
  static_cast<EspNowGateway*>(context)->persistenceTaskLoop();
}
void EspNowGateway::archiveTaskEntry(void* context) {
  auto* gateway = static_cast<EspNowGateway*>(context);
#ifdef ESP_PLATFORM
  (void)esp_task_wdt_add(nullptr);
#endif
  EspNowArchiveEvent event{};
  uint8_t burstCount = 0;
  for (;;) {
#ifdef ESP_PLATFORM
    (void)esp_task_wdt_reset();
    const TickType_t wait = pdMS_TO_TICKS(5000);
#else
    const TickType_t wait = portMAX_DELAY;
#endif
    if (xQueueReceive(gateway->archiveQueue_, &event, wait) == pdTRUE) {
      if (!gateway->pausedForReset_.load(std::memory_order_acquire)) {
        gateway->persistArchive(event);
      } else if (event.isBatch && event.batchSlot < kBatchPoolSlots) {
        gateway->batchPersistBusy_[event.batchSlot].store(false, std::memory_order_release);
      }
      // Yield cooperatively every 8 records instead of sleeping 1 ms per row.
      if ((++burstCount & 7U) == 0U) {
        vTaskDelay(pdMS_TO_TICKS(1));
      } else {
#ifdef ESP_PLATFORM
        taskYIELD();
#endif
      }
    }
  }
}

void EspNowGateway::taskLoop() {
#ifdef ESP_PLATFORM
  (void)esp_task_wdt_add(nullptr);
#endif
  EspNowRxEvent event{};
  for (;;) {
#ifdef ESP_PLATFORM
    (void)esp_task_wdt_reset();
    const TickType_t idleWait = pdMS_TO_TICKS(5000);
#else
    const TickType_t idleWait = portMAX_DELAY;
#endif
    const TickType_t wait =
        sendGuard_.pending() ? pdMS_TO_TICKS(250) : idleWait;
    if (xQueueReceive(receiveQueue_, &event, wait) == pdTRUE) {
      if (!pausedForReset_.load(std::memory_order_acquire)) {
        handle(event);
      } else if (event.batchRx && event.batchSlot < kBatchPoolSlots) {
        batchRxBusy_[event.batchSlot].store(false, std::memory_order_release);
      }
    }
    // There is no safe way to correlate a late callback with a newer frame.
    // Flush buffered history and serialize against flash writes before restart.
    if (sendGuard_.pending() && sendGuard_.stalled(gatewayNowMs(), kSendStallRestartMs)) {
      Serial.println("[ESP-NOW] Send callback stalled; restarting station");
      registry_->flushAllHistory();
      FilesystemGuard fsGuard;
      ESP.restart();
    }
  }
}

void EspNowGateway::persistenceTaskLoop() {
#ifdef ESP_PLATFORM
  (void)esp_task_wdt_add(nullptr);
#endif
  EspNowPersistenceEvent event{};
  for (;;) {
#ifdef ESP_PLATFORM
    (void)esp_task_wdt_reset();
#endif
    if (xQueueReceive(persistenceQueue_, &event, pdMS_TO_TICKS(250)) == pdTRUE) {
      if (!pausedForReset_.load(std::memory_order_acquire)) {
        persist(event);
      }
    }
    if (!pausedForReset_.load(std::memory_order_acquire)) {
      registry_->flushHistory();
    }
  }
}

void EspNowGateway::persistArchive(const EspNowArchiveEvent& event) {
    auto releaseBatch = [&]() {
      if (event.isBatch && event.batchSlot < kBatchPoolSlots) {
        batchPersistBusy_[event.batchSlot].store(false, std::memory_order_release);
      }
    };
    if (pausedForReset_.load(std::memory_order_acquire)) { releaseBatch(); return; }
    uint32_t generation;
    if (!registry_->provisioned(event.sourceMac, &generation) || generation != event.generation) {
      releaseBatch();
      return;
    }
    if (pausedForReset_.load(std::memory_order_acquire)) { releaseBatch(); return; }
    lil::recording::AckPacket ack{};
    if (event.isBatch) {
      const size_t width = event.batchHeader.recordWidth;
      const size_t count = event.batchHeader.recordCount;
      const uint8_t* persistBuf =
          (batchPersistPool_ && event.batchSlot < kBatchPoolSlots)
              ? (batchPersistPool_ + size_t(event.batchSlot) * lil::recording::kMaxBatchPayloadBytes)
              : nullptr;
      const uint8_t* lastRow =
          (persistBuf && count > 0 && size_t(event.batchBytes) == count * width)
              ? (persistBuf + (count - 1) * width)
              : nullptr;
      bool stored = false;
      if (lastRow) {
        constexpr size_t identityBytes = offsetof(lil::recording::Ack, recordCrc);
        memcpy(static_cast<void*>(&ack.payload), lastRow, identityBytes);
        memcpy(&ack.payload.recordCrc, lastRow + width - sizeof(uint32_t), sizeof(uint32_t));
        stored = recordingArchive.appendBatch(
            event.sourceMac, event.batchHeader, persistBuf, event.batchBytes);
      }
      releaseBatch();
      ack.payload.stored = stored ? 1U : 0U;
    } else {
      const auto& record = event.recording.record;
      constexpr size_t identityBytes = offsetof(lil::recording::Ack, recordCrc);
      static_assert(identityBytes == offsetof(lil::recording::Record, type) &&
                    offsetof(lil::recording::Ack, sampleMs) == offsetof(lil::recording::Record, sampleMs));
      memcpy(static_cast<void*>(&ack.payload), &record, identityBytes);
      ack.payload.recordCrc = lil::recording::checksum(record);
      ack.payload.stored = recordingArchive.append(event.sourceMac, event.recording);
    }
    if (pausedForReset_.load(std::memory_order_acquire)) return;
    lil::protocol::finalize(ack, lil::recording::kAckMessage, event.sequence);
    EspNowRxEvent reply;
    reply.archiveReply = true;
    reply.generation = event.generation;
    memcpy(reply.sourceMac, event.sourceMac, 6); memcpy(reply.data, &ack, sizeof(ack));
    reply.length = sizeof(ack);
    // Prioritize archive ACKs ahead of queued telemetry so the sensor does not
    // time out and replay an already-durable flash record.
#ifdef ESP_PLATFORM
    if (xQueueSendToFront(receiveQueue_, &reply, pdMS_TO_TICKS(5)) != pdTRUE) {
      droppedPackets_.fetch_add(1, std::memory_order_relaxed);
    }
#else
    if (xQueueSend(receiveQueue_, &reply, 0) != pdTRUE) {
      droppedPackets_.fetch_add(1, std::memory_order_relaxed);
    }
#endif
}

void EspNowGateway::persist(const EspNowPersistenceEvent& event) {
  if (!registry_->persistTelemetry(event.sourceMac, event.sequence,
                                   event.telemetry, event.rssi, event.generation,
                                   event.receivedAt)) {
    droppedPackets_.fetch_add(1, std::memory_order_relaxed);
  }
  if (event.queueCloudUpload &&
      registry_->generationMatches(event.sourceMac, event.generation)) {
    thingSpeak_->queue(event.responseConfig, event.telemetry,
                       event.sequence, event.receivedAt,
                       registry_->channelShared(event.responseConfig.thingSpeakChannelId),
                       event.generation);
  }
}

void EspNowGateway::handle(const EspNowRxEvent& event) {
  // The callback has checked the header shape and exact size for this type.
  // Dispatch into out-of-line helpers so mutually exclusive packet buffers do
  // not stack-accumulate on the latency-sensitive gateway task.
  if (event.batchRx) {
    handleRecording(event, lil::recording::kRecordBatchMessage);
    return;
  }
  const auto type = static_cast<lil::protocol::MessageType>(
      event.data[offsetof(lil::protocol::PacketHeader, type)]);
  if (event.archiveReply || type == lil::recording::kStatusMessage ||
      type == lil::recording::kRecordMessage) {
    handleRecording(event, type);
    return;
  }
  if (type == lil::ota::kMessageType) {
    handleOta(event);
    return;
  }
  handleTelemetry(event);
}

void EspNowGateway::handleRecording(const EspNowRxEvent& event,
                                    lil::protocol::MessageType type) {
  using namespace lil::recording;
  uint32_t generation;
  if (!registry_->provisioned(event.sourceMac, &generation)) {
    if (event.batchRx && event.batchSlot < kBatchPoolSlots) {
      batchRxBusy_[event.batchSlot].store(false, std::memory_order_release);
    }
    return;
  }
  if (event.batchRx) {
    const uint8_t rxSlot = event.batchSlot;
    auto releaseRx = [&]() {
      if (rxSlot < kBatchPoolSlots) {
        batchRxBusy_[rxSlot].store(false, std::memory_order_release);
      }
    };
    const uint8_t* raw =
        (batchRxPool_ && rxSlot < kBatchPoolSlots)
            ? (batchRxPool_ + size_t(rxSlot) * kBatchWireCapacity)
            : nullptr;
    const size_t len = event.length;
    constexpr size_t headerBytes = sizeof(lil::protocol::PacketHeader);
    constexpr size_t batchHdrBytes = sizeof(BatchUploadHeader);
    bool enqueued = false;
    if (raw && len >= headerBytes + batchHdrBytes + 32 &&
        lil::protocol::validatePacket(raw, len, kRecordBatchMessage, len - headerBytes)) {
      BatchUploadHeader bh{};
      memcpy(&bh, raw + headerBytes, batchHdrBytes);
      const size_t packedBytes = len - headerBytes - batchHdrBytes;
      if (bh.recordCount > 0 && bh.recordCount <= kMaxBatchRecords &&
          bh.recordWidth == size(bh.type) && bh.recordWidth > 0 &&
          packedBytes == size_t(bh.recordCount) * bh.recordWidth &&
          packedBytes <= kMaxBatchPayloadBytes && batchPersistPool_) {
        size_t persistSlot = kBatchPoolSlots;
        for (size_t i = 0; i < kBatchPoolSlots; ++i) {
          if (!batchPersistBusy_[i].exchange(true, std::memory_order_acq_rel)) {
            persistSlot = i;
            break;
          }
        }
        if (persistSlot < kBatchPoolSlots) {
          uint8_t* dst = batchPersistPool_ + persistSlot * kMaxBatchPayloadBytes;
          memcpy(dst, raw + headerBytes + batchHdrBytes, packedBytes);
          EspNowArchiveEvent persistence{};
          persistence.isBatch = true;
          persistence.batchSlot = static_cast<uint8_t>(persistSlot);
          persistence.generation = generation;
          memcpy(&persistence.sequence, raw + offsetof(lil::protocol::PacketHeader, sequence),
                 sizeof(persistence.sequence));
          memcpy(persistence.sourceMac, event.sourceMac, 6);
          persistence.batchHeader = bh;
          persistence.batchBytes = static_cast<uint16_t>(packedBytes);
          if (xQueueSend(archiveQueue_, &persistence, 0) == pdTRUE) {
            enqueued = true;
          } else {
            batchPersistBusy_[persistSlot].store(false, std::memory_order_release);
            bumpSingleWriterCounter(persistenceDrops_);
          }
        } else {
          bumpSingleWriterCounter(persistenceDrops_);
        }
      }
    }
    releaseRx();
    (void)enqueued;
    return;
  }
  if (event.archiveReply) {
    if (event.generation == generation && event.length == sizeof(AckPacket)) {
      sendResponse(event.sourceMac, event.data, event.length, event.rssi, false);
    }
    return;
  }

  constexpr size_t headerBytes = sizeof(lil::protocol::PacketHeader);
  const bool upload = type == kRecordMessage;
  if (!upload && type != kStatusMessage) return;
  if (!lil::protocol::validatePacket(event.data, event.length, type,
                                     upload ? sizeof(Upload) : sizeof(Status))) return;
  uint32_t sequence;
  memcpy(&sequence, event.data + offsetof(lil::protocol::PacketHeader, sequence), sizeof(sequence));
  if (upload) {
    EspNowArchiveEvent persistence{};
    memcpy(&persistence.recording, event.data + headerBytes, sizeof(Upload));
    if (!valid(persistence.recording.record)) return;
    persistence.generation = generation;
    persistence.sequence = sequence;
    memcpy(persistence.sourceMac, event.sourceMac, 6);
    // Do not evict environmental telemetry or another archive entry.
    if (xQueueSend(archiveQueue_, &persistence, 0) != pdTRUE) {
      persistenceDrops_.fetch_add(1, std::memory_order_relaxed);
    }
    return;
  }

  alignas(4) Status status;
  memcpy(&status, event.data + headerBytes, sizeof(status));
  if (!lil::protocol::isLiveSensor(status.type) || static_cast<uint8_t>(status.state) > 7) return;
  registry_->updateRecording(event.sourceMac, status);
  alignas(4) AckPacket ack{};
  ack.payload.session = status.session;
  ack.payload.sampleMs = status.elapsedMs;
  timeval now;
  if (gettimeofday(&now, nullptr) == 0 && now.tv_sec >= 1577836800 &&
      static_cast<uint32_t>(now.tv_usec) < 1000000U) {
    ack.payload.stationEpochMs = uint64_t(now.tv_sec) * 1000ULL +
        static_cast<uint32_t>(now.tv_usec) / 1000U;
  }
  lil::protocol::finalize(ack, kAckMessage, sequence);
  sendResponse(event.sourceMac, &ack, sizeof(ack), event.rssi, false);
}

void EspNowGateway::handleOta(const EspNowRxEvent& event) {
    lil::ota::Packet request;  // decodeRequest initializes the entire packet on success.
    if (!lil::ota::decodeRequest(event.data, event.length, request) ||
        !registry_->provisioned(event.sourceMac)) return;
    if (sendGuard_.pending()) {
#ifdef ESP_PLATFORM
      const TickType_t waitStarted = xTaskGetTickCount();
      do {
        const TickType_t elapsed = xTaskGetTickCount() - waitStarted;
        if (elapsed >= kOtaBusyWait) break;
        ulTaskNotifyTake(pdTRUE, kOtaBusyWait - elapsed);
      } while (sendGuard_.pending());
#endif
      if (sendGuard_.pending()) {
        replyBusyDrops_.fetch_add(1, std::memory_order_relaxed);
        return;
      }
    }
    if (request.payload.op == lil::ota::Op::Read &&
        request.payload.size == lil::ota::kLargeBlockSize) {
      if (!otaWireBuffer_) {
        otaWireBuffer_.reset(new (std::nothrow) uint8_t[sizeof(lil::ota::LargePacket)]);
      }
      if (!otaWireBuffer_) return;
      const size_t wireLen = otaService.respondWire(
          event.sourceMac, request, otaWireBuffer_.get(), sizeof(lil::ota::LargePacket));
      if (wireLen > 0) {
        sendResponse(event.sourceMac, otaWireBuffer_.get(), wireLen, event.rssi, false);
      }
      return;
    }
    lil::ota::Packet response{};
    if (otaService.respond(event.sourceMac, request, response)) {
      sendResponse(event.sourceMac, &response, sizeof(response), event.rssi, false);
    }
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
static void enqueuePersistenceWithEviction(QueueHandle_t queue,
                                           const EspNowPersistenceEvent& item,
                                           std::atomic<uint32_t>& drops) {
  // Keep the 360-byte eviction scratch buffer off handleTelemetry()'s normal stack.
  alignas(EspNowPersistenceEvent) uint8_t discarded[sizeof(EspNowPersistenceEvent)];
  if (xQueueReceive(queue, discarded, 0) == pdTRUE) {
    drops.fetch_add(1, std::memory_order_relaxed);
  }
  if (xQueueSend(queue, &item, 0) != pdTRUE) {
    drops.fetch_add(1, std::memory_order_relaxed);
  }
}

void EspNowGateway::handleTelemetry(const EspNowRxEvent& event) {
  constexpr size_t headerSize = sizeof(lil::protocol::PacketHeader);
  const size_t payloadSize = event.length - headerSize;
  if (payloadSize > sizeof(lil::protocol::TelemetryPayload) ||
      !lil::protocol::validatePacket(event.data, event.length,
                                     lil::protocol::MessageType::kTelemetry, payloadSize)) {
    invalidPackets_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  // Decode directly into the queue item. Legacy prefixes keep the V5 tail defaults.
  EspNowPersistenceEvent persistence{};
  auto& telemetry = persistence.telemetry;
  auto& responseConfig = persistence.responseConfig;
  memcpy(&telemetry, event.data + headerSize, payloadSize);
  memcpy(&persistence.sequence, event.data + offsetof(lil::protocol::PacketHeader, sequence),
         sizeof(persistence.sequence));
  const uint32_t sequence = persistence.sequence;
  if (!lil::protocol::validTelemetryValues(telemetry)) {
    invalidPackets_.fetch_add(1, std::memory_order_relaxed);
    return;
  }

  int8_t txPowerQuarterDbm = 52;
  bool duplicate = false;
  if (!registry_->registerTelemetry(event.sourceMac, sequence,
                                    telemetry, event.rssi, responseConfig,
                                    txPowerQuarterDbm, duplicate, persistence.generation)) {
    droppedPackets_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  bumpSingleWriterCounter(receivedPackets_);

  lil::protocol::ConfigResponsePacket response{};
  response.payload.revision = responseConfig.revision;
  response.payload.sleepIntervalSeconds = responseConfig.sleepSeconds;
  response.payload.requestSequence = sequence;
  // pendingFlags also contains station-internal handshake state. Only actual
  // protocol commands may cross the radio boundary.
  response.payload.flags = (responseConfig.pendingFlags & (kSensorCommandFlags | lil::protocol::kEnrollmentActive)) |
                           lil::protocol::kStationOtaHintSupported;
#ifdef ESP_PLATFORM
  if (batchRxPool_ && batchPersistPool_) {
    response.payload.flags |= lil::protocol::kStationRecordBatchSupported;
  }
#endif
  if (responseConfig.provisioned && otaService.needsHello(event.sourceMac)) {
    response.payload.flags |= lil::protocol::kOtaCheckRequested;
  }
  if (wifi_->stationConnected() && !wifi_->networkScanInProgress()) {
    response.payload.flags |= lil::protocol::kStationChannelStable;
  }
  response.payload.wifiChannel = wifi_->channel();
  response.payload.txPowerQuarterDbm = txPowerQuarterDbm;
  response.payload.sensorType = responseConfig.environmentalSensorType;
  response.payload.temperatureOffsetC = responseConfig.temperatureOffsetC;
  response.payload.batteryCalibrationFactor =
      responseConfig.batteryCalibrationFactor;
  response.payload.provisioned = responseConfig.provisioned ? 1U : 0U;
  memcpy(response.payload.stationMac, wifi_->stationMac(),
         sizeof(response.payload.stationMac));
  lil::protocol::finalize(response,
                          lil::protocol::MessageType::kConfigResponse,
                          sequence);

  sendResponse(event.sourceMac, &response, sizeof(response), event.rssi, duplicate);

  if (duplicate) return;
  const bool liveSensor = lil::protocol::isLiveSensor(telemetry.sensorType);
  const bool liveTelemetry = liveSensor &&
      !(telemetry.flags & lil::protocol::kBatteryProtectionActive) &&
      !(registry_->normalHistory() && usesNormalHistory(telemetry));
  if (!liveTelemetry || registry_->needsPersistence(event.sourceMac)) {
    const time_t now = time(nullptr);
    persistence.receivedAt = now >= 1577836800 ? static_cast<uint32_t>(now) : 0;
    memcpy(persistence.sourceMac, event.sourceMac,
           sizeof(persistence.sourceMac));
    persistence.rssi = event.rssi;
    persistence.queueCloudUpload = !liveSensor &&
        (telemetry.flags &
         (lil::protocol::kDiscoveryBeacon |
          lil::protocol::kBme680Commissioning)) == 0;
    if (xQueueSend(persistenceQueue_, &persistence, 0) != pdTRUE) {
      // Explicit bounded overload policy: retain recent data without blocking
      // the next sensor response on flash I/O. Expose any loss to diagnostics.
      enqueuePersistenceWithEviction(persistenceQueue_, persistence, persistenceDrops_);
    }
  }
}

void EspNowGateway::sendResponse(const uint8_t mac[6], const void* packet,
                                 size_t size, int8_t rssi, bool forceLowRate) {
  // If the preceding send outlived its wait, keep receiving and persisting
  // data. Sensors can retry a missing application ACK with the same sequence.
  if (sendGuard_.pending()) {
    bumpSingleWriterCounter(replyBusyDrops_);
    return;
  }
  if (lastSendFailed_.exchange(false, std::memory_order_acq_rel) && lastSendMacKey_ != 0) {
    for (size_t i = 0; i < peerCacheCount_; ++i) {
      if (peerCache_[i].macKey == lastSendMacKey_) {
        peerCache_[i].successStreak = 0;
        peerCache_[i].lowRateCooldown = 4;
        break;
      }
    }
  }
  if (!ensurePeer(mac, rssi, forceLowRate)) return;
  uint64_t macKey = 0;
  memcpy(&macKey, mac, 6);
  lastSendMacKey_ = macKey;
  lastSendFailed_.store(false, std::memory_order_release);
  ulTaskNotifyTake(pdTRUE, 0);
  sendGuard_.start(gatewayNowMs());
  esp_err_t sendErr = esp_now_send(mac, static_cast<const uint8_t*>(packet), size);
  if (sendErr == ESP_ERR_ESPNOW_NOT_FOUND) {
    // Peer cache became stale; refresh the ESP-NOW peer entry and retry once.
    peerCacheCount_ = 0;
    if (ensurePeer(mac, rssi, forceLowRate)) {
      sendErr = esp_now_send(mac, static_cast<const uint8_t*>(packet), size);
    }
  }
#ifdef ESP_PLATFORM
  if (sendErr == ESP_ERR_ESPNOW_NO_MEM) {
    vTaskDelay(pdMS_TO_TICKS(5));
    sendErr = esp_now_send(mac, static_cast<const uint8_t*>(packet), size);
  }
#endif
  if (sendErr != ESP_OK) {
    sendGuard_.complete();
    peerCacheCount_ = 0;
    bumpSingleWriterCounter(peerFailures_);
    return;
  }
  // Normally finish the reply before enqueueing flash work. A stale task
  // notification can wake this wait, so completion is always checked itself.
  const TickType_t completionWait = size > lil::protocol::kMaxPacketSize
                                        ? kLargeResponseCompletionWait
                                        : kResponseCompletionWait;
  const TickType_t started = xTaskGetTickCount();
  while (sendGuard_.pending()) {
    const TickType_t elapsed = xTaskGetTickCount() - started;
    if (elapsed >= completionWait) break;
    ulTaskNotifyTake(pdTRUE, completionWait - elapsed);
  }
  if (!sendGuard_.pending()) {
    const bool failed = lastSendFailed_.exchange(false, std::memory_order_acq_rel);
    for (size_t i = 0; i < peerCacheCount_; ++i) {
      if (peerCache_[i].macKey == macKey) {
        if (failed) {
          peerCache_[i].successStreak = 0;
          peerCache_[i].lowRateCooldown = 4;
        } else {
          if (peerCache_[i].lowRateCooldown > 0) --peerCache_[i].lowRateCooldown;
          else if (peerCache_[i].successStreak < 8) ++peerCache_[i].successStreak;
        }
        break;
      }
    }
  }
}

// Keep the registry snapshot and peer list off the normal ACK stack.
[[gnu::noinline]] bool EspNowGateway::pruneObsoletePeers() {
  uint8_t obsolete[ESP_NOW_MAX_TOTAL_PEER_NUM][6];
  size_t count = 0;
  esp_now_peer_info_t existing{};
  bool first = true;
  while (count < ESP_NOW_MAX_TOTAL_PEER_NUM && esp_now_fetch_peer(first, &existing) == ESP_OK) {
    first = false;
    if (!registry_->contains(existing.peer_addr)) {
      memcpy(obsolete[count++], existing.peer_addr, 6);
    }
  }
  if (!count) return false;
  for (size_t i = 0; i < count; ++i) esp_now_del_peer(obsolete[i]);
  peerCacheCount_ = 0;
  return true;
}

bool EspNowGateway::ensurePeer(const uint8_t mac[6], int8_t rssi,
                               bool forceLowRate) {
  uint64_t macKey = 0;
  memcpy(&macKey, mac, 6);
  PeerEntry* entry = nullptr;
  for (size_t i = 0; i < peerCacheCount_; ++i) {
    if (peerCache_[i].macKey == macKey) {
      // OTA and recording bursts usually address the same peer repeatedly.
      if (i) std::swap(peerCache_[0], peerCache_[i]);
      entry = &peerCache_[0];
      break;
    }
  }
  if (!entry) {
    if (!esp_now_is_peer_exist(mac)) {
      esp_now_peer_info_t peer{};
      memcpy(peer.peer_addr, mac, 6);
      peer.channel = 0;  // Follow the current channel.
      peer.ifidx = WIFI_IF_STA;
      esp_err_t result = esp_now_add_peer(&peer);
      if (result == ESP_ERR_ESPNOW_FULL && pruneObsoletePeers()) {
        result = esp_now_add_peer(&peer);
      }
      if (result != ESP_OK && result != ESP_ERR_ESPNOW_EXIST) {
        bumpSingleWriterCounter(peerFailures_);
        return false;
      }
    }
    if (peerCacheCount_ < ESP_NOW_MAX_TOTAL_PEER_NUM) {
      peerCache_[peerCacheCount_] = PeerEntry{macKey, 0xFF, 0, 0};
      entry = &peerCache_[peerCacheCount_++];
    }
  }
#ifdef ESP_PLATFORM
  if (entry) {
    uint8_t desiredTier = 0;
    if (!forceLowRate && entry->lowRateCooldown == 0 && rssi != 0) {
      if (rssi > kStationStrongRssiDbm && entry->successStreak >= 4) {
        desiredTier = 3;  // 24 Mbps OFDM
      } else if (rssi > kStationMediumRssiDbm) {
        desiredTier = 2;  // 12 Mbps OFDM
      } else if (rssi > kStationWeakRssiDbm) {
        desiredTier = 1;  // 6 Mbps OFDM
      }
    } else if (!forceLowRate && entry->lowRateCooldown == 0 && rssi == 0 &&
               entry->rateTier != 0xFF) {
      // Keep the current rate when an internal archive ACK carries no RSSI.
      desiredTier = entry->rateTier;
    }
    if (entry->rateTier != desiredTier) {
      esp_now_rate_config_t cfg{};
      cfg.phymode = desiredTier == 0 ? WIFI_PHY_MODE_11B : WIFI_PHY_MODE_11G;
      cfg.rate = desiredTier == 3 ? WIFI_PHY_RATE_24M :
                 desiredTier == 2 ? WIFI_PHY_RATE_12M :
                 desiredTier == 1 ? WIFI_PHY_RATE_6M : WIFI_PHY_RATE_1M_L;
      cfg.ersu = false;
      cfg.dcm = false;
      if (esp_now_set_peer_rate_config(mac, &cfg) == ESP_OK) {
        entry->rateTier = desiredTier;
      }
    }
  }
#else
  (void)rssi;
  (void)forceLowRate;
#endif
  return true;
}

uint32_t EspNowGateway::receivedPackets() const {
  return receivedPackets_.load(std::memory_order_relaxed);
}

uint32_t EspNowGateway::invalidPackets() const {
  return invalidPackets_.load(std::memory_order_relaxed);
}

uint32_t EspNowGateway::droppedPackets() const {
  return droppedPackets_.load(std::memory_order_relaxed);
}

}  // namespace station
