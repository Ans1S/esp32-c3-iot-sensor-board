#include "thingspeak_service.h"
#include "history_json.h"
#include "http_response_body.h"
#include "web_input.h"
#include "sensor_registry.h"

#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <cmath>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <new>
#include <time.h>

#include "sensor_timing.h"

namespace station {

namespace {
constexpr uint32_t kHttpTimeoutMs = 7000;
constexpr uint32_t kTlsHandshakeTimeoutSeconds = kHttpTimeoutMs / 1000U;
constexpr size_t kAccountResponseBytes = 64 * 1024;
constexpr size_t kUploadResponseBytes = 1024;
const char* kBodyHeaders[] = {"Transfer-Encoding"};

uint64_t monotonicMs() {
  return lil::timing::signedUsToMs(esp_timer_get_time());
}

HttpBodyStatus readThingSpeakResponse(HTTPClient& https, WiFiClientSecure& client,
                                     String& output, size_t limit) {
  const bool chunked = https.header(kBodyHeaders[0]).equalsIgnoreCase("chunked");
  return HttpResponseBody(client, output, limit, kHttpTimeoutMs).read(https.getSize(), chunked);
}

// Pure 32-bit FPU + LUT formatter avoids __udivdi3/__umoddi3/snprintf per field.
#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
void appendFieldScaled(char* body, size_t cap, size_t& bodyLen,
                       uint8_t field, float value, uint8_t decimals) {
  if (field == 0 || field > 8 || !std::isfinite(value)) return;
  const uint8_t d = decimals > 3 ? 3 : decimals;
  const float limit = d == 0 ? 1e8F : 2e5F;
  const float clamped = value < -limit ? -limit : (value > limit ? limit : value);
  size_t pos = bodyLen;
  const size_t prefixSize = pos ? 8 : 7;  // Optional '&' followed by 'fieldN='.
  if (cap - pos <= prefixSize) return;
  if (pos) body[pos++] = '&';
  memcpy(body + pos, "field", 5);
  pos += 5;
  body[pos++] = static_cast<char>('0' + field);
  body[pos++] = '=';
  if (appendScaledFloat(body, cap, pos, clamped, d)) {
    bodyLen = pos;
    body[bodyLen] = '\0';
  }
}

// DigiCert Global Root G2, valid until 2038-01-15.
constexpr char kThingSpeakRootCa[] PROGMEM = R"CERT(
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBhMQswCQYDVQQG
EwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3d3cuZGlnaWNlcnQuY29tMSAw
HgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBHMjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUx
MjAwMDBaMGExCzAJBgNVBAYTAlVTMRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3
dy5kaWdpY2VydC5jb20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkq
hkiG9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI2/Ou8jqJ
kTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx1x7e/dfgy5SDN67sH0NO
3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQq2EGnI/yuum06ZIya7XzV+hdG82MHauV
BJVJ8zUtluNJbd134/tJS7SsVQepj5WztCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyM
UNGPHgm+F6HmIcr9g+UQvIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQAB
o0IwQDAPBgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV5uNu
5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY1Yl9PMWLSn/pvtsr
F9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4NeF22d+mQrvHRAiGfzZ0JFrabA0U
WTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NGFdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBH
QRFXGU7Aj64GxJUTFy8bJZ918rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/
iyK5S9kJRaTepLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
)CERT";
}  // namespace

bool ThingSpeakService::begin(SensorRegistry& registry) {
  registry_ = &registry;
  queueMutex_ = xSemaphoreCreateMutex();
  tlsMutex_ = xSemaphoreCreateMutex();
  if (queueMutex_ == nullptr || tlsMutex_ == nullptr) {
    return false;
  }
  // Start the shared worker only when an upload or account job needs it.
  return true;
}

bool ThingSpeakService::queue(
    const SensorConfig& config,
    const lil::protocol::TelemetryPayload& telemetry,
    uint32_t sequence, uint32_t receivedAt, bool sharedChannel,
    uint32_t generation) {
  if (!queueMutex_ || !config.provisioned || !config.cloudUploadEnabled ||
      config.thingSpeakChannelId == 0 ||
      config.thingSpeakWriteKey[0] == '\0') {
    return false;
  }

  CloudUploadJob job{};
  job.receivedAt = receivedAt;
  job.generation = generation;
  job.sharedChannel = sharedChannel;
  memcpy(job.mac, config.mac, sizeof(job.mac));
  job.channelId = config.thingSpeakChannelId;
  static_assert(sizeof(job.writeKey) == sizeof(config.thingSpeakWriteKey));
  memcpy(job.writeKey, config.thingSpeakWriteKey, sizeof(job.writeKey) - 1);
  job.writeKey[sizeof(job.writeKey) - 1] = '\0';
  job.sequence = sequence;
  job.fields = config.thingSpeakFields;
  job.telemetry = telemetry;

  xSemaphoreTake(queueMutex_, portMAX_DELAY);
  if (!ensureScheduler() || !ensureTask()) {
    xSemaphoreGive(queueMutex_);
    return false;
  }
  scheduler_->push(job, millis());
  droppedJobs_.store(scheduler_->dropped(), std::memory_order_relaxed);
  // Notifications are retained if the worker has not entered its wait yet.
  xTaskNotifyGive(task_);
  xSemaphoreGive(queueMutex_);
  return true;
}

void ThingSpeakService::taskEntry(void* context) {
  static_cast<ThingSpeakService*>(context)->taskLoop();
}

bool ThingSpeakService::ensureScheduler() {
  if (scheduler_ != nullptr) return true;
  void* storage =
      heap_caps_malloc(sizeof(Scheduler), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!storage) {
    storage = heap_caps_malloc(sizeof(Scheduler), MALLOC_CAP_8BIT);
  }
  if (!storage) return false;
  scheduler_ = new (storage) Scheduler;
  return true;
}

bool ThingSpeakService::ensureTask() {
  return task_ ||
         xTaskCreatePinnedToCore(taskEntry, "thingspeak", 10240, this, 1,
                                 &task_, 1) == pdPASS;
}

uint32_t ThingSpeakService::startAccountJob(ThingSpeakAccountJob::Request&& request, const char* owner) {
  if (!queueMutex_ || request.account[0] == '\0') return 0;
  xSemaphoreTake(queueMutex_, portMAX_DELAY);
  const uint32_t ticket = ensureTask() ? accountJob_.start(std::move(request), owner, millis()) : 0;
  if (ticket) xTaskNotifyGive(task_);
  xSemaphoreGive(queueMutex_);
  return ticket;
}

bool ThingSpeakService::takeMutation(ThingSpeakAccountJob::Request& request, ThingSpeakApiResult& result) {
  if (!mutationReady_.load(std::memory_order_acquire)) return false;
  xSemaphoreTake(queueMutex_, portMAX_DELAY);
  const bool taken = accountJob_.takeForApply(request, result);
  mutationReady_.store(false, std::memory_order_relaxed);
  xSemaphoreGive(queueMutex_);
  return taken;
}

void ThingSpeakService::finishMutation(ThingSpeakMutationResult&& result) {
  xSemaphoreTake(queueMutex_, portMAX_DELAY);
  accountJob_.finish(std::move(result), millis());
  xTaskNotifyGive(task_);  // Schedule reclamation even when uploads are idle.
  xSemaphoreGive(queueMutex_);
}

bool ThingSpeakService::mutationPending() {
  xSemaphoreTake(queueMutex_, portMAX_DELAY);
  const bool pending = accountJob_.mutationPending();
  xSemaphoreGive(queueMutex_);
  return pending;
}

void ThingSpeakService::taskLoop() {
  lil::UploadScheduler<CloudUploadJob, 64>::Entry entry{};
  for (;;) {
    const bool connected = WiFi.status() == WL_CONNECTED;
    xSemaphoreTake(queueMutex_, portMAX_DELAY);
    const uint32_t now = millis();
    const uint32_t resultExpiryMs = accountJob_.expireAndWait(now);
    ThingSpeakAccountJob::Request request;
    if (accountJob_.take(request)) {
      xSemaphoreGive(queueMutex_);
      auto result = executeAccount(request);
      xSemaphoreTake(queueMutex_, portMAX_DELAY);
      accountJob_.complete(std::move(result), millis());
      if (request.operation != ThingSpeakAccountJob::Operation::List)
        mutationReady_.store(true, std::memory_order_release);
      xSemaphoreGive(queueMutex_);
      continue;
    }
    uint32_t nextWaitMs = connected ? 250 : 2000;
    const bool ready =
        connected && scheduler_ != nullptr && scheduler_->take(now, entry, &nextWaitMs);
    if (!connected && scheduler_ != nullptr) scheduler_->expire(now);
    const bool pending = scheduler_ != nullptr && scheduler_->size() != 0;
    if (scheduler_ != nullptr) {
      droppedJobs_.store(scheduler_->dropped(), std::memory_order_relaxed);
    }
    xSemaphoreGive(queueMutex_);
    if (!ready) {
      // A connected worker can wait for eligibility or expiry. While offline
      // keep checking for reconnects. queue() wakes either wait for a new job.
      const uint32_t waitMs = std::min(pending ? nextWaitMs : UINT32_MAX, resultExpiryMs);
      const TickType_t wait = waitMs == UINT32_MAX ? portMAX_DELAY :
          std::max(TickType_t{1}, pdMS_TO_TICKS(waitMs));
      ulTaskNotifyTake(pdTRUE, wait);
      continue;
    }
    const bool success = upload(entry.job);
    const int status = lastHttpStatus_.load(std::memory_order_relaxed);
    // Retry transient network/server/rate-limit failures; reject permanent
    // credential/field errors. Retain the original acquisition timestamp.
    const bool retryable = (status < 0 && status != -2 && status != -3) || status == 429 ||
                           status >= 500 || status == HTTP_CODE_OK;
    const bool recordChannelRate = status != -2 && status != -3;
    xSemaphoreTake(queueMutex_, portMAX_DELAY);
    if (scheduler_ != nullptr) {
      scheduler_->complete(entry, millis(), success, retryable, recordChannelRate);
      droppedJobs_.store(scheduler_->dropped(), std::memory_order_relaxed);
    }
    xSemaphoreGive(queueMutex_);
  }
}

bool ThingSpeakService::upload(const CloudUploadJob& job) {
  xSemaphoreTake(tlsMutex_, portMAX_DELAY);
  // An outage can retain jobs long after a sensor was deleted or its cloud
  // settings changed. Check again after waiting for account-management TLS.
  if (!registry_ || !registry_->cloudUploadMatches(job.mac, job.generation,
          job.channelId, job.writeKey, job.fields)) {
    lastHttpStatus_.store(-3, std::memory_order_relaxed);
    xSemaphoreGive(tlsMutex_);
    return false;
  }
  const uint64_t attemptMs = monotonicMs();
  portENTER_CRITICAL(&statsMux_);
  lastAttemptMs_ = attemptMs;
  portEXIT_CRITICAL(&statsMux_);
  WiFiClientSecure client;
  client.setCACert(kThingSpeakRootCa);
  client.setHandshakeTimeout(kTlsHandshakeTimeoutSeconds);
  HTTPClient https;
  https.setConnectTimeout(kHttpTimeoutMs);
  https.setTimeout(kHttpTimeoutMs);

  bool success = false;
  if (https.begin(client, "https://api.thingspeak.com/update.json")) {
    https.setReuse(false);
    https.collectHeaders(kBodyHeaders, 1);
    https.addHeader("Content-Type", "application/x-www-form-urlencoded");
    https.addHeader("THINGSPEAKAPIKEY", job.writeKey);

    // Six fields at up to 19 bytes each, plus encoded UTC metadata (<= 116 bytes).
    char body[240];
    size_t bodyLen = 0;
    body[0] = '\0';
    const auto capabilities = job.telemetry.capabilities;
    const bool environmentValid =
        (job.telemetry.flags & lil::protocol::kSensorReadFailed) == 0;
    const bool batteryValid =
        (job.telemetry.flags & lil::protocol::kBatteryReadFailed) == 0;
    const bool freshBsecIaq =
        (job.telemetry.flags & lil::protocol::kBme680RawFallback) == 0;
    if (environmentValid &&
        (capabilities & lil::protocol::kTemperature) != 0) {
      appendFieldScaled(body, sizeof(body), bodyLen, job.fields.temperature, job.telemetry.temperatureC, 2);
    }
    if (environmentValid &&
        (capabilities & lil::protocol::kHumidity) != 0) {
      appendFieldScaled(body, sizeof(body), bodyLen, job.fields.humidity, job.telemetry.humidityPercent, 2);
    }
    if (environmentValid &&
        (capabilities & lil::protocol::kPressure) != 0) {
      appendFieldScaled(body, sizeof(body), bodyLen, job.fields.pressure, job.telemetry.pressureHpa, 2);
    }
    if (environmentValid &&
        freshBsecIaq &&
        (capabilities & lil::protocol::kIaq) != 0 &&
        job.telemetry.iaqAccuracy > 0) {
      appendFieldScaled(body, sizeof(body), bodyLen, job.fields.iaq, job.telemetry.iaq, 2);
    }
    if (environmentValid &&
        (capabilities & lil::protocol::kGasResistance) != 0) {
      appendFieldScaled(body, sizeof(body), bodyLen, job.fields.gasResistance, job.telemetry.gasResistanceOhms, 0);
    }
    if (batteryValid &&
        (capabilities & lil::protocol::kBattery) != 0 &&
        job.fields.battery >= 1 && job.fields.battery <= 8) {
      size_t pos = bodyLen;
      const size_t prefixSize = pos ? 8 : 7;
      if (sizeof(body) - pos > prefixSize) {
        if (pos) body[pos++] = '&';
        memcpy(body + pos, "field", 5);
        pos += 5;
        body[pos++] = static_cast<char>('0' + job.fields.battery);
        body[pos++] = '=';
        if (appendMilliU32(body, sizeof(body), pos, job.telemetry.batteryMillivolts)) {
          bodyLen = pos;
          body[bodyLen] = '\0';
        }
      }
    }

    if (bodyLen == 0) {
      lastHttpStatus_.store(-2, std::memory_order_relaxed);
      lastEntryId_.store(0, std::memory_order_relaxed);
      lastUploadFailed_.store(true, std::memory_order_relaxed);
      failedUploads_.fetch_add(1, std::memory_order_relaxed);
      https.end();
      xSemaphoreGive(tlsMutex_);
      return false;
    }

    if (job.receivedAt >= 1577836800UL) {
      const time_t timestamp = job.receivedAt;
      struct tm utc;
      char formatted[25];
      if (gmtime_r(&timestamp, &utc) &&
          strftime(formatted, sizeof(formatted), "%Y-%m-%dT%H%%3A%M%%3A%SZ", &utc) == 24) {
        // Shared channels need distinct server timestamps for simultaneous samples.
        size_t pos = bodyLen;
        if ((job.sharedChannel ||
             (appendLit(body, sizeof(body), pos, "&created_at=") &&
              appendRawBytes(body, sizeof(body), pos, formatted, 24))) &&
            appendLit(body, sizeof(body), pos, "&status=received_at%3D") &&
            appendRawBytes(body, sizeof(body), pos, formatted, 24) &&
            appendLit(body, sizeof(body), pos, "%3Bsequence%3D") &&
            appendU32(body, sizeof(body), pos, job.sequence)) {
          bodyLen = pos;
        }
      }
    }
    const int status = https.POST(reinterpret_cast<uint8_t*>(body), bodyLen);
    lastHttpStatus_.store(status, std::memory_order_relaxed);
    int entryId = 0;
    if (status == HTTP_CODE_OK) {
      String response;
      if (readThingSpeakResponse(https, client, response, kUploadResponseBytes) == HttpBodyStatus::Ok) {
        JsonDocument responseDocument;
        if (!deserializeJson(responseDocument, response)) {
          entryId = responseDocument["entry_id"] | 0;
        }
        if (entryId == 0) entryId = response.toInt();
      }
    }
    lastEntryId_.store(entryId, std::memory_order_relaxed);
    success = status == HTTP_CODE_OK && entryId > 0;
    lastUploadFailed_.store(!success, std::memory_order_relaxed);
    if (success) {
      successfulUploads_.fetch_add(1, std::memory_order_relaxed);
      const uint64_t successMs = monotonicMs();
      portENTER_CRITICAL(&statsMux_);
      lastSuccessMs_ = successMs;
      portEXIT_CRITICAL(&statsMux_);
    } else {
      failedUploads_.fetch_add(1, std::memory_order_relaxed);
    }
    client.stop();
    https.end();
  } else {
    lastHttpStatus_.store(-1, std::memory_order_relaxed);
    lastEntryId_.store(0, std::memory_order_relaxed);
    lastUploadFailed_.store(true, std::memory_order_relaxed);
    failedUploads_.fetch_add(1, std::memory_order_relaxed);
  }
  xSemaphoreGive(tlsMutex_);
  return success;
}

ThingSpeakApiResult ThingSpeakService::executeAccount(const ThingSpeakAccountJob::Request& request) {
  using Operation = ThingSpeakAccountJob::Operation;
  if (WiFi.status() != WL_CONNECTED) return {false, 0, {}, "Wi-Fi is not connected"};
  if (!request.account[0]) return {false, 0, {}, "ThingSpeak User API Key is missing"};
  const auto op = request.operation;
  const char* method;
  switch (op) {
    case Operation::List: method = "GET"; break;
    case Operation::QuickCreate:
    case Operation::Create: method = "POST"; break;
    case Operation::Update: method = "PUT"; break;
    case Operation::Clear:
    case Operation::Delete: method = "DELETE"; break;
    default: return {};
  }

  // Build once before taking the TLS lock. Never send a truncated URL or form.
  const auto noMemory = []() -> ThingSpeakApiResult {
    return {false, 0, {}, "Not enough memory for the ThingSpeak request"};
  };
  String url, body;
  if (!url.concat("https://api.thingspeak.com/channels")) return noMemory();
  if (op == Operation::Update || op == Operation::Clear || op == Operation::Delete) {
    if (!url.concat('/') || !url.concat(request.channelId)) return noMemory();
  }
  if (!url.concat(op == Operation::Clear ? "/feeds.json" : ".json")) return noMemory();
  static constexpr char queryKey[] = "?api_key=";
  static constexpr char formKey[] = "api_key=";
  const bool list = op == Operation::List;
  String& keyTarget = list ? url : body;
  if (!keyTarget.concat(list ? queryKey : formKey) ||
      !webinput::appendUrlEncoded(keyTarget, request.account, strlen(request.account)))
    return noMemory();
  if (op == Operation::QuickCreate) {
    if (!body.concat("&name=W-Charger%20Sensor%20-%20") ||
        !webinput::appendUrlEncoded(body, request.name, strlen(request.name)) ||
        !body.concat("&description=Automatically%20created%20by%20the%20W-Charger%20Station"
                     "&field1=Temperature+C&field2=Humidity+Percent"
                     "&field3=Pressure+hPa&field4=Static+IAQ"
                     "&field5=Battery+Voltage+V&field6=Gas+Resistance+Ohm&public_flag=false"))
      return noMemory();
  } else if ((op == Operation::Create || op == Operation::Update) && !request.settings.isEmpty()) {
    if (!body.concat('&') || !body.concat(request.settings)) return noMemory();
  }
  return accountRequest(method, std::move(url), body);
}

ThingSpeakApiResult ThingSpeakService::accountRequest(
    const char* method, String&& url, String& body) {
  ThingSpeakApiResult result{};
  xSemaphoreTake(tlsMutex_, portMAX_DELAY);
  WiFiClientSecure client;
  client.setCACert(kThingSpeakRootCa);
  client.setHandshakeTimeout(kTlsHandshakeTimeoutSeconds);
  HTTPClient https;
  https.setConnectTimeout(kHttpTimeoutMs);
  https.setTimeout(kHttpTimeoutMs);
  if (!https.begin(client, std::move(url))) {
    result.error = "TLS connection could not be started";
    xSemaphoreGive(tlsMutex_);
    return result;
  }
  https.setReuse(false);
  https.collectHeaders(kBodyHeaders, 1);
  https.addHeader("Content-Type", "application/x-www-form-urlencoded");
  const bool get = strcmp(method, "GET") == 0;
  if (get) {
    result.httpStatus = https.GET();
  } else {
    result.httpStatus = https.sendRequest(method, reinterpret_cast<uint8_t*>(body.begin()), body.length());
  }
  result.success = result.httpStatus >= 200 && result.httpStatus < 300;
  HttpBodyStatus bodyStatus = HttpBodyStatus::Ok;
  // Delete/clear callers only use the HTTP status. Error bodies are likewise
  // unnecessary and may contain account data or large upstream error pages.
  if (result.success && strcmp(method, "DELETE") != 0 &&
      result.httpStatus != 204 && result.httpStatus != 205) {
    bodyStatus = readThingSpeakResponse(https, client, result.response, kAccountResponseBytes);
  }
  client.stop();
  https.end();
  xSemaphoreGive(tlsMutex_);

  if (!result.success) {
    result.error = "ThingSpeak HTTP ";
    result.error.concat(result.httpStatus);
  } else if (bodyStatus != HttpBodyStatus::Ok) {
    result.success = false;
    switch (bodyStatus) {
      case HttpBodyStatus::TooLarge: result.error = "ThingSpeak response exceeded the 64 KiB limit"; break;
      case HttpBodyStatus::Timeout: result.error = "ThingSpeak response timed out"; break;
      case HttpBodyStatus::NoMemory: result.error = "Not enough memory for the ThingSpeak response"; break;
      default: result.error = "ThingSpeak returned an incomplete or invalid response"; break;
    }
    if (!get) result.error += ". Reload account channels before retrying changes.";
  }
  return result;
}

int ThingSpeakService::lastHttpStatus() const {
  return lastHttpStatus_.load(std::memory_order_relaxed);
}

int ThingSpeakService::lastEntryId() const {
  return lastEntryId_.load(std::memory_order_relaxed);
}

bool ThingSpeakService::lastUploadFailed() const {
  return lastUploadFailed_.load(std::memory_order_relaxed);
}

uint32_t ThingSpeakService::successfulUploads() const {
  return successfulUploads_.load(std::memory_order_relaxed);
}

uint32_t ThingSpeakService::failedUploads() const {
  return failedUploads_.load(std::memory_order_relaxed);
}

uint64_t ThingSpeakService::lastAttemptMs() const {
  portENTER_CRITICAL(&statsMux_);
  const uint64_t value = lastAttemptMs_;
  portEXIT_CRITICAL(&statsMux_);
  return value;
}

uint64_t ThingSpeakService::lastSuccessMs() const {
  portENTER_CRITICAL(&statsMux_);
  const uint64_t value = lastSuccessMs_;
  portEXIT_CRITICAL(&statsMux_);
  return value;
}

uint64_t ThingSpeakService::lastAttemptAgeMs() const {
  const uint64_t attempt = lastAttemptMs();
  if (attempt == 0) return 0;
  const uint64_t now = monotonicMs();
  return now >= attempt ? now - attempt : 0;
}

uint64_t ThingSpeakService::lastSuccessAgeMs() const {
  const uint64_t success = lastSuccessMs();
  if (success == 0) return 0;
  const uint64_t now = monotonicMs();
  return now >= success ? now - success : 0;
}

uint32_t ThingSpeakService::droppedJobs() const {
  return droppedJobs_.load(std::memory_order_relaxed);
}

}  // namespace station
