#include "web_portal.h"
#include "filesystem_guard.h"
#include "recording_json.h"
#include "ota_service.h"
#include "recording_archive.h"
#include "sensor_timing.h"
#include <memory>
#include <new>
#include <optional>

#include <ArduinoJson.h>
#include <esp_heap_caps.h>
#include <esp_random.h>
#include <esp_timer.h>
#ifdef ESP_PLATFORM
#include <esp_task_wdt.h>
#endif
#include <mbedtls/sha256.h>

#include "web_pages.h"
#include "web_input.h"
#include "identity_text.h"
#include "history_json.h"
#include "accept_encoding.h"
#include "dashboard_gzip.h"
#include "setup_gzip.h"
#include "login_gzip.h"

namespace station {

namespace {
void expireSessionCookie(WebServer& server) {
  server.sendHeader("Set-Cookie", "wch_session=; Path=/; Max-Age=0; HttpOnly; SameSite=Strict");
}
constexpr char kPasswordHashDomain[] = "W-Charger website password v1";
constexpr uint64_t kSessionLifetimeMs = 30ULL * 60ULL * 1000ULL;
constexpr uint32_t kSessionLifetimeSeconds = kSessionLifetimeMs / 1000UL;

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
String webArg(WebServer& server, const char* name) {
  return server.arg(String(name));
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
bool webHasArg(WebServer& server, const char* name) {
  return server.hasArg(String(name));
}

#if defined(__GNUC__) && !defined(__clang__)
[[gnu::noinline]]
#endif
String webHeader(const WebServer& server, const char* name) {
  return server.header(String(name));
}

void* allocatePsramOrGuardedInternal(size_t bytes, size_t fallbackBytes = 0,
                                     bool* usedFallback = nullptr) {
  if (usedFallback) *usedFallback = false;
  void* ptr = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (ptr) return ptr;
  const size_t internalBytes = fallbackBytes ? fallbackBytes : bytes;
  if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) >
      internalBytes + 96U * 1024U) {
    ptr = heap_caps_malloc(internalBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (ptr && usedFallback) *usedFallback = true;
  }
  return ptr;
}

bool readUnsignedArgument(WebServer& server, const char* name,
                          uint32_t& value, uint32_t minimum = 0,
                          uint32_t maximum = UINT32_MAX,
                          bool optional = false) {
  const String key(name);
  const String argument = server.arg(key);
  if (argument.isEmpty()) return optional && !server.hasArg(key);
  return webinput::unsignedDecimal({argument.c_str(), argument.length()}, value, minimum, maximum);
}

bool readFieldArgument(WebServer& server, const char* name, uint8_t& field) {
  uint32_t value = 0;
  if (!readUnsignedArgument(server, name, value, 0, 8, true)) return false;
  field = static_cast<uint8_t>(value);
  return true;
}

struct PsramJsonAllocator : ArduinoJson::Allocator {
  void* allocate(size_t size) override {
    void* ptr = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return ptr ? ptr : malloc(size);
  }
  void deallocate(void* pointer) override { free(pointer); }
  void* reallocate(void* ptr, size_t newSize) override {
    void* resized =
        heap_caps_realloc(ptr, newSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return resized ? resized : realloc(ptr, newSize);
  }
};

PsramJsonAllocator* psramJsonAllocator() {
  static PsramJsonAllocator allocator;
  return &allocator;
}

// Stream an ArduinoJson document directly through WebServer::sendContent with
// exact Content-Length, zero large internal-DRAM String allocation, and
// Arduino-ESP32's built-in non-blocking lwIP retry loop (no premature socket
// drops on transient TCP send-window pressure).
class BufferedJsonClientWriter {
 public:
  explicit BufferedJsonClientWriter(WebServer& server, size_t expectedBytes = SIZE_MAX)
      : server_(server) {
    const size_t wanted = min(expectedBytes, kHeapBufBytes);
    if (wanted > sizeof(stackBuf_)) {
      heapBuf_ = static_cast<uint8_t*>(heap_caps_malloc(wanted, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    }
    buf_ = heapBuf_ ? heapBuf_ : stackBuf_;
    cap_ = heapBuf_ ? wanted : sizeof(stackBuf_);
  }
  ~BufferedJsonClientWriter() {
    if (heapBuf_) heap_caps_free(heapBuf_);
  }
  size_t write(uint8_t byte) {
    if (failed_) return 0;
    buf_[used_++] = byte;
    return used_ < cap_ || flush() ? 1 : 0;
  }
  size_t write(const uint8_t* bytes, size_t size) {
    size_t written = 0;
    while (!failed_ && written < size) {
      const size_t n = min(size - written, cap_ - used_);
      memcpy(buf_ + used_, bytes + written, n);
      used_ += n;
      written += n;
      if (used_ == cap_ && !flush()) break;
    }
    return written;
  }
  bool flush() {
    if (failed_ || used_ == 0) {
      used_ = 0;
      return !failed_;
    }
#ifdef ESP_PLATFORM
    (void)esp_task_wdt_reset();
#endif
    if (!server_.client().connected()) {
      failed_ = true;
      used_ = 0;
      return false;
    }
    server_.sendContent(reinterpret_cast<const char*>(buf_), used_);
    used_ = 0;
    if (!server_.client().connected()) {
      failed_ = true;
      return false;
    }
    return true;
  }

 private:
  static constexpr size_t kHeapBufBytes = 2920;  // 2 * 1460-byte TCP MSS.
  WebServer& server_;
  uint8_t* heapBuf_ = nullptr;
  uint8_t* buf_ = nullptr;
  size_t cap_ = 0;
  size_t used_ = 0;
  bool failed_ = false;
  uint8_t stackBuf_[256];
};

void sendStreamedJsonDocument(WebServer& server, const JsonDocument& document) {
  if (document.overflowed()) {
    server.send(503, "application/json", "{\"success\":false}");
    return;
  }
  const size_t length = measureJson(document);
  server.client().setNoDelay(true);
  server.setContentLength(length);
  server.send(200, "application/json", "");
  BufferedJsonClientWriter writer(server, length);
  serializeJson(document, writer);
  (void)writer.flush();
  server.setContentLength(CONTENT_LENGTH_NOT_SET);
}

int freeChannelSlot(const StationConfig& config) {
  for (size_t i = 0; i < kMaxThingSpeakChannels; ++i)
    if (!config.thingSpeakChannels[i].occupied) return static_cast<int>(i);
  return -1;
}

void syncDefaultChannel(StationConfig& config) {
  const auto& profile = config.thingSpeakChannels[0];
  config.thingSpeakDefaultChannelId = profile.channelId;
  memcpy(config.thingSpeakReadApiKey, profile.readApiKey, sizeof(profile.readApiKey));
  memcpy(config.thingSpeakWriteApiKey, profile.writeApiKey, sizeof(profile.writeApiKey));
}

void clearChannelProfile(StationConfig& config, size_t slot) {
  config.thingSpeakChannels[slot] = {};
  if (!slot) syncDefaultChannel(config);
}

// A single-slot edit also changes the legacy default fields for slot zero.
// Keep rollback storage off loopTask's stack during NVS writes.
struct ChannelBackup {
  ThingSpeakChannelProfile profile;
  uint32_t defaultId;
  char readKey[33], writeKey[33];

  ChannelBackup(const StationConfig& config, size_t slot) : profile(config.thingSpeakChannels[slot]) {
    if (slot) return;
    defaultId = config.thingSpeakDefaultChannelId;
    memcpy(readKey, config.thingSpeakReadApiKey, sizeof(readKey));
    memcpy(writeKey, config.thingSpeakWriteApiKey, sizeof(writeKey));
  }
  void restore(StationConfig& config, size_t slot) const {
    config.thingSpeakChannels[slot] = profile;
    if (slot) return;
    config.thingSpeakDefaultChannelId = defaultId;
    memcpy(config.thingSpeakReadApiKey, readKey, sizeof(readKey));
    memcpy(config.thingSpeakWriteApiKey, writeKey, sizeof(writeKey));
  }
};

std::unique_ptr<StationConfig> cloneStationConfig(const StationConfig& source) {
  std::unique_ptr<StationConfig> copy(new (std::nothrow) StationConfig(source));
  return copy;
}

bool hashAdminPassword(const String& password, char output[65]) {
  static constexpr char kHex[] = "0123456789abcdef";
  mbedtls_sha256_context ctx;
  mbedtls_sha256_init(&ctx);
  const uint64_t deviceId = ESP.getEfuseMac();
  uint8_t digest[32];
  const bool ok = mbedtls_sha256_starts(&ctx, 0) == 0 &&
      mbedtls_sha256_update(&ctx, reinterpret_cast<const uint8_t*>(kPasswordHashDomain),
                            strlen(kPasswordHashDomain)) == 0 &&
      mbedtls_sha256_update(&ctx, reinterpret_cast<const uint8_t*>(&deviceId), sizeof(deviceId)) == 0 &&
      mbedtls_sha256_update(&ctx, reinterpret_cast<const uint8_t*>(password.c_str()), password.length()) == 0 &&
      mbedtls_sha256_finish(&ctx, digest) == 0;
  mbedtls_sha256_free(&ctx);
  if (!ok) return false;
  for (size_t i = 0; i < sizeof(digest); ++i) {
    output[i * 2] = kHex[digest[i] >> 4U];
    output[i * 2 + 1] = kHex[digest[i] & 0x0FU];
  }
  output[64] = '\0';
  return true;
}

bool constantTimeEquals(const char* first, const char* second,
                        size_t length) {
  uint8_t difference = 0;
  for (size_t i = 0; i < length; ++i) {
    difference |= static_cast<uint8_t>(first[i] ^ second[i]);
  }
  return difference == 0;
}

void randomToken(char output[33]) {
  snprintf(output, 33, "%08lX%08lX%08lX%08lX",
           static_cast<unsigned long>(esp_random()),
           static_cast<unsigned long>(esp_random()),
           static_cast<unsigned long>(esp_random()),
           static_cast<unsigned long>(esp_random()));
}

bool appendFormValue(String& body, const char* name, const String& value) {
  return (body.isEmpty() || body.concat('&')) && body.concat(name) && body.concat('=') &&
         webinput::appendUrlEncoded(body, value.c_str(), value.length());
}

void extractApiKeys(JsonObjectConst channel, String& readKey,
                    String& writeKey) {
  for (JsonObjectConst key : channel["api_keys"].as<JsonArrayConst>()) {
    const bool write = key["write_flag"] | false;
    if (write || readKey.isEmpty()) {
      String& destination = write ? writeKey : readKey;
      destination = key["api_key"].as<String>();
    }
  }
}

String tagsAsText(JsonVariantConst value) {
  String output;
  for (JsonVariantConst tag : value.as<JsonArrayConst>()) {
    const String name = tag.is<JsonObjectConst>()
                            ? tag["name"].as<String>()
                            : tag.as<String>();
    if (name.isEmpty()) {
      continue;
    }
    if (!output.isEmpty()) {
      output += ", ";
    }
    output += name;
  }
  return output;
}

bool validOptionalDecimal(const String& text, double minimum,
                          double maximum) {
  if (text.isEmpty()) return true;
  const char* start = text.c_str();
  char* end = nullptr;
  const double value = strtod(start, &end);
  // Finite bounds reject NaN and infinities. Require the entire String, including embedded NULs.
  return end == start + text.length() && value >= minimum && value <= maximum;
}

enum class ChannelForm { Ready, Invalid, NoMemory };

ChannelForm managedChannelSettings(WebServer& server, const String& name, String& body) {
  if (name.isEmpty() || name.length() > 80) return ChannelForm::Invalid;
  body.reserve(900);
  if (!appendFormValue(body, "name", name)) return ChannelForm::NoMemory;
  struct TextField { const char* key; size_t limit; };
  static constexpr TextField text[] = {
      {"description", 255}, {"metadata", 512}, {"tags", 160}, {"url", 200}};
  for (const auto& field : text) {
    const String value = webArg(server, field.key);
    if (value.length() > field.limit) return ChannelForm::Invalid;
    if (!appendFormValue(body, field.key, value)) return ChannelForm::NoMemory;
  }
  struct Coordinate { const char* key; int minimum, maximum; };
  static constexpr Coordinate coordinates[] = {
      {"latitude", -90, 90}, {"longitude", -180, 180}, {"elevation", -10000, 100000}};
  for (const auto& field : coordinates) {
    const String value = webArg(server, field.key);
    if (!validOptionalDecimal(value, field.minimum, field.maximum)) return ChannelForm::Invalid;
    if (!appendFormValue(body, field.key, value)) return ChannelForm::NoMemory;
  }
  if (!body.concat(webHasArg(server, "publicFlag") ? "&public_flag=true" : "&public_flag=false"))
    return ChannelForm::NoMemory;
  char key[] = "field1";
  for (; key[5] <= '8'; ++key[5]) {
    const String value = webArg(server, key);
    if (value.length() > 80) return ChannelForm::Invalid;
    if (!appendFormValue(body, key, value)) return ChannelForm::NoMemory;
  }
  return ChannelForm::Ready;
}

bool validThingSpeakFields(const ThingSpeakFieldMapping& fields,
                           bool requireOne) {
  const uint8_t values[] = {fields.temperature, fields.humidity,
                            fields.pressure, fields.iaq, fields.battery,
                            fields.gasResistance};
  uint32_t used = 0;
  for (const uint8_t field : values) {
    if (!field) continue;
    if (field > 8 || (used & (1U << field))) return false;
    used |= 1U << field;
  }
  return used || !requireOne;
}

void sendSecurityHeaders(WebServer& server) {
  static constexpr struct { const char* name; const char* value; } headers[] = {
      {"X-Content-Type-Options", "nosniff"},
      {"X-Frame-Options", "DENY"},
      {"Referrer-Policy", "no-referrer"},
      {"Permissions-Policy",
       "camera=(), microphone=(), geolocation=()"},
      {"Cross-Origin-Resource-Policy", "same-origin"},
      {"Content-Security-Policy",
      "default-src 'self'; style-src 'self' 'unsafe-inline'; script-src "
      "'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'; "
      "object-src 'none'; frame-ancestors 'none'; base-uri 'none'; "
      "form-action 'self'"},
  };
  for (const auto& header : headers) server.sendHeader(header.name, header.value);
}

void sendNoCache(WebServer& server) {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  sendSecurityHeaders(server);
}

// Static HTML shells carry no user secrets or telemetry; allowing private
// conditional revalidation lets browsers send If-None-Match for 0-byte 304
// replies while still forcing server-side authentication on every navigation.
void sendPageHeaders(WebServer& server) {
  server.sendHeader("Cache-Control", "private, no-cache, must-revalidate");
  sendSecurityHeaders(server);
}

bool etagMatches(const String& header, const char* expected) {
  const char* h = header.c_str();
  const char* e = expected;
  if (h[0] == 'W' && h[1] == '/') h += 2;
  if (e[0] == 'W' && e[1] == '/') e += 2;
  return strcmp(h, e) == 0;
}

bool sendResultDocument(WebServer& server, const JsonDocument& document, int status) {
  sendNoCache(server);
  String output;
  const size_t length = document.overflowed() ? 0 : measureJson(document);
  if (!length || !output.reserve(length) || serializeJson(document, output) != length ||
      output.length() != length) {
    server.send(503, "application/json",
                "{\"success\":false,\"message\":\"Configuration memory temporarily unavailable\"}");
    return false;
  }
  server.send(status, "application/json", output);
  return true;
}

void sendPage(WebServer& server, const char* plain, size_t plainSize, const unsigned char* gzip, size_t length,
              const char* pageEtag) {
  sendPageHeaders(server);
  server.sendHeader("Vary", "Accept-Encoding");
  server.sendHeader("ETag", pageEtag);
  if (etagMatches(webHeader(server, "If-None-Match"), pageEtag)) {
    server.send(304, "text/plain", "");
    return;
  }
  if (acceptsDashboardGzip(webHeader(server, "Accept-Encoding").c_str())) {
    server.sendHeader("Content-Encoding", "gzip");
    server.send_P(200, "text/html; charset=utf-8",
                  reinterpret_cast<const char*>(gzip), length);
  } else {
    server.send_P(200, "text/html; charset=utf-8", plain, plainSize);
  }
}
}  // namespace

bool WebPortal::begin(StationConfig& config, ConfigStore& store,
                      WifiService& wifi, SensorRegistry& registry,
                      ThingSpeakService& thingSpeak, EspNowGateway& gateway) {
  config_ = &config;
  store_ = &store;
  wifi_ = &wifi;
  registry_ = &registry;
  thingSpeak_ = &thingSpeak;
  gateway_ = &gateway;
  refreshCsrfToken();
  clearAuthSessions();
  store_->loadDashboardLayout(dashboardLayout_);
  dashboardLayoutLoaded_ = true;
  const char* collectedHeaders[] = {"Cookie", "Origin", "Accept-Encoding", "If-None-Match"};
  server_.collectHeaders(collectedHeaders, 4);
  server_.enableDelay(false);

  server_.on("/", HTTP_GET, [this]() {
    if (config_->wifiSsid[0] != '\0' && !requireAuthentication(true)) {
      return;
    }
    if (config_->wifiSsid[0] == '\0') {
      sendPage(server_, kSetupWizardPage, kSetupWizardPlainSize, kSetupWizardGzip, sizeof(kSetupWizardGzip), kSetupWizardEtag);
    } else {
      sendPage(server_, kDashboardPage, kDashboardPlainSize, kDashboardGzip, sizeof(kDashboardGzip), kDashboardEtag);
    }
  });
  server_.on("/setup", HTTP_GET, [this]() {
    if (config_->wifiSsid[0] != '\0') {
      sendNoCache(server_);
      server_.sendHeader("Location", "/dashboard", true);
      server_.send(302, "text/plain", "");
      return;
    }
    sendPage(server_, kSetupWizardPage, kSetupWizardPlainSize, kSetupWizardGzip, sizeof(kSetupWizardGzip), kSetupWizardEtag);
  });
  server_.on("/dashboard", HTTP_GET, [this]() {
    if (!requireAuthentication(true)) {
      return;
    }
    sendPage(server_, kDashboardPage, kDashboardPlainSize, kDashboardGzip, sizeof(kDashboardGzip), kDashboardEtag);
  });
  server_.on("/login", HTTP_GET, [this]() { handleLogin(); });
  server_.on("/login", HTTP_POST, [this]() { handleLogin(); });
  server_.on("/api/status", HTTP_GET, [this]() {
    if (!requireAuthentication()) return;
    if (webHasArg(server_, "reconnect")) {
      JsonDocument doc;
      doc["wifi"]["connected"] = wifi_->stationConnected();
      sendNoCache(server_);
      sendStreamedJsonDocument(server_, doc);
    } else if (webHasArg(server_, "setupSensors")) sendDiscoveryStatus();
    else sendJsonStatus();
  });
  server_.on("/api/ota", HTTP_GET, [this]() {
    if (!requireAuthentication()) return;
    JsonDocument doc;
    otaService.json(doc.to<JsonObject>());
    sendNoCache(server_);
    sendStreamedJsonDocument(server_, doc);
  });
  server_.on("/updates", HTTP_GET, [this]() {
    if (!requireAuthentication(true)) return;
    sendPage(server_, kDashboardPage, kDashboardPlainSize, kDashboardGzip, sizeof(kDashboardGzip), kDashboardEtag);
  });
  server_.on("/api/ota/cancel", HTTP_POST, [this]() {
    if (!requireAuthentication() || !verifyCsrf()) return;
    uint32_t pcb = 0;
    if (!readUnsignedArgument(server_, "pcb", pcb, 0, 4, true) ||
        (pcb != 0 && pcb != 3 && pcb != 4)) {
      sendJsonResult(false, "Invalid PCB filter");
      return;
    }
    const bool cancelled = otaService.cancel(static_cast<uint8_t>(pcb));
    sendJsonResult(cancelled, cancelled
                       ? "Update cancellation saved; a reboot already initiated cannot be cancelled"
                       : "No staged firmware update could be cancelled");
  });
  server_.on("/api/ota/retry", HTTP_POST, [this]() {
    if (!requireAuthentication() || !verifyCsrf()) return;
    uint8_t mac[6];
    if (!SensorRegistry::parseMac(webArg(server_, "mac"), mac)) {
      sendJsonResult(false, "Invalid node address");
      return;
    }
    const bool queued = otaService.retryNode(mac);
    sendJsonResult(queued, queued
                       ? "Update retry queued for the next node contact"
                       : "No staged firmware package matches this node");
  });
  server_.on("/api/ota/upload", HTTP_POST, [this]() {
    const bool seen = otaUploadSeen_;
    const bool authorized = otaUploadAuthorized_;
    bool ok = otaUploadOk_;
    const bool ended = otaUploadEnded_;
    const bool fleetMode = otaUploadFleetMode_;
    String error = std::move(otaUploadError_);
    otaUploadSeen_ = false;
    otaUploadAuthorized_ = false;
    otaUploadOk_ = false;
    otaUploadEnded_ = false;
    otaUploadFleetMode_ = false;
    otaUploadError_ = "";
    if (!seen) {
      if (!requireAuthentication() || !verifyCsrf()) return;
      sendJsonResult(false, "No firmware file received");
      return;
    }
    if (!authorized) return;
    if (ok && ended) {
      ok = otaService.finishUpload(error);
    } else if (ok) {
      otaService.abortUpload();
      ok = false;
      error = "Upload incomplete";
    }
    sendJsonResult(ok, ok ? (fleetMode
                                 ? "Firmware staged; matching sensors update automatically at next contact"
                                 : "Update queued for the selected sensor's next contact")
                          : error.c_str());
  }, [this]() {
#ifdef ESP_PLATFORM
    (void)esp_task_wdt_reset();
#endif
    HTTPUpload& upload = server_.upload();
    if (upload.status == UPLOAD_FILE_START) {
      if (otaUploadSeen_) {
        if (otaUploadAuthorized_ && otaUploadOk_) otaService.abortUpload();
        otaUploadOk_ = false;
        otaUploadEnded_ = false;
        otaUploadError_ = "Only one firmware file may be uploaded per request";
        return;
      }
      otaUploadSeen_ = true;
      otaUploadEnded_ = false;
      otaUploadFleetMode_ = false;
      otaUploadAuthorized_ = requireAuthentication() && verifyCsrf();
      otaUploadOk_ = false; otaUploadError_ = "Upload failed";
      if (!otaUploadAuthorized_) return;
      const String macArg = webArg(server_, "mac");
      if (macArg.isEmpty() || macArg == "all" || macArg == "fleet") {
        otaUploadFleetMode_ = true;
        otaUploadOk_ = otaService.startUpload(nullptr, otaUploadError_);
        return;
      }
      uint8_t mac[6];
      if (!SensorRegistry::parseMac(macArg, mac)) {
        otaUploadError_ = "Invalid node address"; return;
      }
      SensorConfig node{};
      if (!registry_->findConfig(mac, node) || !node.provisioned) {
        otaUploadError_ = "Select a configured node"; return;
      }
      otaUploadOk_ = otaService.startUpload(mac, otaUploadError_);
    } else if (upload.status == UPLOAD_FILE_WRITE && otaUploadAuthorized_ && otaUploadOk_) {
      if (!otaService.upload(upload.buf, upload.currentSize)) {
        otaUploadOk_ = false;
        const String detail = otaService.uploadError();
        otaUploadError_ = detail.length()
                              ? detail
                              : String("Firmware exceeds capacity or flash write failed");
        otaService.abortUpload();
      }
    } else if (upload.status == UPLOAD_FILE_END && otaUploadAuthorized_ && otaUploadOk_) {
      otaUploadEnded_ = true;
    } else if (upload.status == UPLOAD_FILE_ABORTED) {
      if (otaUploadAuthorized_ && otaUploadOk_) otaService.abortUpload();
      otaUploadOk_ = false;
      otaUploadEnded_ = false;
      otaUploadFleetMode_ = false;
      otaUploadError_ = "Upload aborted";
    }
  });
  struct ApiRoute {
    const char* path;
    HTTPMethod method;
    void (WebPortal::*handler)();
  };
  static constexpr ApiRoute routes[] = {
      {"/logout", HTTP_POST, &WebPortal::handleLogout},
      {"/api/history", HTTP_GET, &WebPortal::sendJsonHistory},
      {"/api/sparklines", HTTP_GET, &WebPortal::sendSparklines},
      {"/api/recordings", HTTP_GET, &WebPortal::sendRecordings},
      {"/api/recording", HTTP_GET, &WebPortal::sendRecording},
      {"/api/motion-reference", HTTP_POST, &WebPortal::setMotionReference},
      {"/api/recording/delete", HTTP_POST, &WebPortal::deleteRecording},
      {"/api/config", HTTP_GET, &WebPortal::sendJsonConfig},
      {"/api/dashboard-layout", HTTP_POST, &WebPortal::saveDashboardLayout},
      {"/api/wifi-scan", HTTP_GET, &WebPortal::sendWifiScan},
      {"/api/setup", HTTP_POST, &WebPortal::saveSetup},
      {"/api/setup-sensor", HTTP_POST, &WebPortal::saveSetupSensor},
      {"/api/station", HTTP_POST, &WebPortal::saveStation},
      {"/api/sensor", HTTP_POST, &WebPortal::saveSensor},
      {"/api/channel-profile", HTTP_POST, &WebPortal::saveChannelProfile},
      {"/api/delete-channel-profile", HTTP_POST, &WebPortal::deleteChannelProfile},
      {"/api/create-channel", HTTP_POST, &WebPortal::createThingSpeakChannel},
      {"/api/thingspeak/channels", HTTP_GET, &WebPortal::listThingSpeakChannels},
      {"/api/thingspeak/channels", HTTP_POST, &WebPortal::startThingSpeakChannelList},
      {"/api/thingspeak/operation", HTTP_GET, &WebPortal::pollThingSpeakMutation},
      {"/api/thingspeak/channel-create", HTTP_POST, &WebPortal::createManagedThingSpeakChannel},
      {"/api/thingspeak/channel-update", HTTP_POST, &WebPortal::updateManagedThingSpeakChannel},
      {"/api/thingspeak/channel-clear", HTTP_POST, &WebPortal::clearManagedThingSpeakChannel},
      {"/api/thingspeak/channel-delete", HTTP_POST, &WebPortal::deleteManagedThingSpeakChannel},
      {"/api/reset-sensor", HTTP_POST, &WebPortal::resetSensor},
      {"/api/reset-sensor-iaq", HTTP_POST, &WebPortal::resetSensorIaqCalibration},
      {"/api/delete-sensor", HTTP_POST, &WebPortal::deleteSensor},
      {"/api/factory-reset", HTTP_POST, &WebPortal::factoryReset},
  };
  for (const auto& route : routes) {
    server_.on(route.path, route.method, [this, endpoint = &route]() {
      if (!requireAuthentication()) return;
      if (endpoint->method != HTTP_GET && !verifyCsrf()) return;
      (this->*endpoint->handler)();
    });
  }
  server_.on("/api/enrollment", HTTP_POST, [this]() {
    if (!requireAuthentication() || !verifyCsrf()) return;
    registry_->openEnrollmentWindow();
    sendJsonResult(true, "Listening for nearby sensors.");
  });
  server_.on("/favicon.ico", HTTP_GET, [this]() {
    sendNoCache(server_);
    server_.send(204, "text/plain", "");
  });

  server_.on("/.well-known/captive-portal", HTTP_GET, [this]() {
    sendNoCache(server_);
    if (wifi_->setupPortalActive()) {
      char apIp[16];
      wifi_->formatAccessPointIp(apIp);
      char body[96];
      snprintf(body, sizeof(body),
               "{\"captive\":true,\"user-portal-url\":\"http://%s/\"}",
               apIp[0] != '-' ? apIp : "192.168.4.1");
      server_.send(200, "application/captive+json", body);
    } else {
      server_.send(200, "application/captive+json", "{\"captive\":false}");
    }
  });
  const auto captiveRedirect = [this]() {
    sendNoCache(server_);
    server_.sendHeader("Connection", "close");
    if (wifi_->setupPortalActive()) {
      char apIp[16];
      wifi_->formatAccessPointIp(apIp);
      char location[32];
      snprintf(location, sizeof(location), "http://%s/",
               apIp[0] != '-' ? apIp : "192.168.4.1");
      server_.sendHeader("Location", location, true);
    } else {
      server_.sendHeader("Location", "/", true);
    }
    server_.send(302, "text/plain", "");
  };
  // HTTP probes only. HTTPS probes require the original host's certificate.
  static constexpr const char* probes[] = {
      "/generate_204", "/gen_204", "/hotspot-detect.html",
      "/library/test/success.html", "/fwlink", "/connecttest.txt",
      "/redirect", "/canonical.html", "/success.txt",
      "/ncsi.txt", "/connectivity-check.html", "/check_network_status.txt",
      "/portal.html", "/success.html", "/wifi/wifidog",
      "/kindle-wifi/wifistub.html",
  };
  for (const char* path : probes) server_.on(path, HTTP_ANY, captiveRedirect);
  server_.onNotFound([this, captiveRedirect]() {
    const bool apiPath = server_.uri().startsWith("/api/");
    if (apiPath ||
        (config_->wifiSsid[0] != '\0' && !wifi_->setupPortalActive())) {
      sendNoCache(server_);
      server_.send(404, apiPath ? "application/json" : "text/plain",
                   apiPath
                       ? "{\"success\":false,\"message\":\"Not found\"}"
                       : "Not found");
      return;
    }
    captiveRedirect();
  });
  server_.begin();
  return true;
}

bool WebPortal::authenticationEnabled() const {
  return config_ != nullptr && config_->adminPassword[0] != '\0';
}

int WebPortal::findActiveSessionIndex(bool pruneExpired) {
  const uint64_t now = lil::timing::signedUsToMs(esp_timer_get_time());
  if (pruneExpired) {
    for (AuthSession& session : authSessions_) {
      if (session.active && now - session.createdAtMs >= kSessionLifetimeMs) {
        session = AuthSession{};
      }
    }
  }
  const String cookies = webHeader(server_, "Cookie");
  std::string_view remaining(cookies.c_str(), cookies.length());
  while (!remaining.empty()) {
    const auto token = webinput::nextSessionToken(remaining);
    if (token.empty()) break;
    for (size_t i = 0; i < 4; ++i) {
      const auto& session = authSessions_[i];
      if (session.active && (pruneExpired || now - session.createdAtMs < kSessionLifetimeMs) &&
          constantTimeEquals(token.data(), session.token, 32)) return static_cast<int>(i);
    }
  }
  return -1;
}

bool WebPortal::isAuthenticated() {
  if (!authenticationEnabled()) {
    return true;
  }
  return findActiveSessionIndex(true) >= 0;
}

bool WebPortal::requireAuthentication(bool redirectToLogin) {
  if (isAuthenticated()) {
    return true;
  }
  sendNoCache(server_);
  if (redirectToLogin) {
    server_.sendHeader("Location", "/login", true);
    server_.send(302, "text/plain", "");
  } else {
    server_.send(401, "application/json",
                 R"({"success":false,"message":"Authentication required","authenticationRequired":true})");
  }
  return false;
}

bool WebPortal::verifyAdminPassword(const String& password) const {
  if (!authenticationEnabled() || password.length() > 64) {
    return false;
  }
  char candidate[65];
  return hashAdminPassword(password, candidate) &&
      constantTimeEquals(candidate, config_->adminPassword, 64);
}

bool WebPortal::setAdminPassword(const String& password) {
  if (!password.isEmpty()) return hashAdminPassword(password, config_->adminPassword);
  config_->adminPassword[0] = '\0';
  return true;
}

void WebPortal::refreshCsrfToken() { randomToken(csrfToken_); }

const char* WebPortal::createAuthSession() {
  const uint64_t now = lil::timing::signedUsToMs(esp_timer_get_time());
  AuthSession* available = nullptr;
  AuthSession* oldest = nullptr;
  uint64_t oldestAge = 0;
  for (auto& candidate : authSessions_) {
    const uint64_t age = now - candidate.createdAtMs;
    if (!candidate.active || age >= kSessionLifetimeMs) {
      if (!available) available = &candidate;
    } else if (!oldest || age > oldestAge) {
      oldest = &candidate;
      oldestAge = age;
    }
    if (available && oldest) break;
  }
  if (!oldest) refreshCsrfToken();
  AuthSession& session = available ? *available : *oldest;
  randomToken(session.token);
  session.createdAtMs = now;
  session.active = true;
  return session.token;
}

void WebPortal::clearAuthSessions() {
  for (AuthSession& session : authSessions_) {
    session = AuthSession{};
  }
}

void WebPortal::revokeCurrentSession() {
  const int index = findActiveSessionIndex(true);
  if (index >= 0) {
    authSessions_[index] = AuthSession{};
  }
}

bool WebPortal::loginBlocked(uint32_t& retryAfterSeconds) {
  return loginThrottle_.blocked(lil::timing::signedUsToMs(esp_timer_get_time()),
                                retryAfterSeconds);
}

bool WebPortal::recordFailedLogin(uint32_t& retryAfterSeconds) {
  return loginThrottle_.recordFailure(lil::timing::signedUsToMs(esp_timer_get_time()),
                                      retryAfterSeconds);
}

void WebPortal::clearLoginFailures() {
  loginThrottle_ = LoginThrottle{};
}

bool WebPortal::validRequestOrigin() const {
  String origin = webHeader(server_, "Origin");
  if (origin.isEmpty()) return true;
  String host = server_.hostHeader();
  if (host.isEmpty()) return false;
  origin.toLowerCase();
  host.toLowerCase();
  return webinput::matchesOrigin({origin.c_str(), origin.length()}, {host.c_str(), host.length()});
}

bool WebPortal::hasActiveSession() const {
  const uint64_t now = lil::timing::signedUsToMs(esp_timer_get_time());
  for (const AuthSession& session : authSessions_) {
    if (session.active && now - session.createdAtMs < kSessionLifetimeMs) return true;
  }
  return false;
}

void WebPortal::handleLogin() {
  const bool get = server_.method() == HTTP_GET;
  if (!authenticationEnabled() || (get && isAuthenticated())) {
    sendNoCache(server_);
    server_.sendHeader("Location", "/dashboard", true);
    server_.send(302, "text/plain", "");
    return;
  }
  if (get) {
    sendPage(server_, kLoginPage, kLoginPlainSize, kLoginGzip, sizeof(kLoginGzip), kLoginEtag);
    return;
  }
  sendNoCache(server_);

  if (!validRequestOrigin()) {
    server_.send(403, "application/json",
                 R"({"success":false,"message":"Request origin is not allowed"})");
    return;
  }

  uint32_t retryAfterSeconds = 0;
  if (loginBlocked(retryAfterSeconds)) {
    server_.sendHeader("Retry-After", String(retryAfterSeconds));
    server_.send(429, "application/json",
                 R"({"success":false,"message":"Too many attempts. Try again in a few seconds."})");
    return;
  }
  if (!verifyAdminPassword(webArg(server_, "password"))) {
    if (recordFailedLogin(retryAfterSeconds)) {
      server_.sendHeader("Retry-After", String(retryAfterSeconds));
      server_.send(429, "application/json",
                   R"({"success":false,"message":"Too many attempts. Try again in 30 seconds."})");
    } else {
      server_.send(401, "application/json", R"({"success":false,"message":"Incorrect password"})");
    }
    return;
  }

  clearLoginFailures();
  String cookie;
  // Reserve space before issuing a session, including all cookie attributes.
  static constexpr char path[] = "; Path=/; Max-Age=";
  static constexpr char attributes[] = "; HttpOnly; SameSite=Strict";
  if (!cookie.reserve(sizeof(webinput::kSessionCookiePrefix) + sizeof(AuthSession::token) +
                      sizeof(path) + 10 + sizeof(attributes))) {
    server_.send(503, "application/json", R"({"success":false,"message":"Session memory unavailable"})");
    return;
  }
  cookie += webinput::kSessionCookiePrefix;
  cookie += createAuthSession();
  cookie += path;
  cookie += kSessionLifetimeSeconds;
  cookie += attributes;
  server_.sendHeader("Set-Cookie", cookie);
  server_.send(200, "application/json", "{\"success\":true}");
}

void WebPortal::handleLogout() {
  sendNoCache(server_);
  revokeCurrentSession();
  if (!hasActiveSession()) {
    refreshCsrfToken();
  }
  expireSessionCookie(server_);
  server_.send(200, "application/json", "{\"success\":true}");
}

bool WebPortal::verifyCsrf() {
  if (!validRequestOrigin()) {
    sendNoCache(server_);
    server_.send(
        403, "application/json",
        "{\"success\":false,\"message\":\"Request origin is not allowed\"}");
    return false;
  }
  const String token = webArg(server_, "csrf");
  if (token.length() == 32 && constantTimeEquals(token.c_str(), csrfToken_, 32)) {
    return true;
  }
  sendNoCache(server_);
  server_.send(403, "application/json",
               "{\"success\":false,\"message\":\"Invalid CSRF token\"}");
  return false;
}

void WebPortal::loop() {
  finishThingSpeakMutation();
  server_.handleClient();
  if (otaUploadSeen_) {
    if (otaUploadAuthorized_ && otaUploadOk_) otaService.abortUpload();
    otaUploadSeen_ = false;
    otaUploadAuthorized_ = false;
    otaUploadOk_ = false;
    otaUploadEnded_ = false;
    otaUploadFleetMode_ = false;
    otaUploadError_ = "";
  }
  if (restartPending_ && restartDelay_.ready(millis())) {
    if (gateway_ != nullptr) {
      gateway_->pauseForReset();
    }
    if (registry_ != nullptr) {
      registry_->flushAllHistory();
    }
    FilesystemGuard fsGuard;
    ESP.restart();
  }
}

void WebPortal::sendDiscoveryStatus() {
  DiscoveryView rows[kMaxSensors];
  const size_t count = registry_->discoveryViews(rows, kMaxSensors);
  JsonDocument doc(psramJsonAllocator());
  doc["capacity"] = kMaxSensors;
  auto sensors = doc["sensors"].to<JsonArray>();
  for (size_t i = 0; i < count; ++i) {
    const auto& row = rows[i];
    auto item = sensors.add<JsonObject>();
    char macText[18];
    formatMacText(row.mac, macText);
    item["mac"] = macText;
    item["name"] = row.name;
    item["sensorType"] = row.sensorType;
    item["pcbVersion"] = row.pcbVersion;
    item["operatingMode"] = row.operatingMode;
    item["provisioned"] = row.provisioned;
    if (row.provisioned) {
      item["configuredSensorType"] = row.configuredType;
      item["sleepSeconds"] = row.sleepSeconds;
    }
    item["confirmed"] = row.confirmed;
    item["measured"] = row.measured;
    if (row.resetPending) item["resetPending"] = true;
  }
  sendNoCache(server_);
  if (doc.overflowed()) {
    server_.send(503, "application/json", "{\"success\":false}");
    return;
  }
  sendStreamedJsonDocument(server_, doc);
}

// Direct zero-DOM chunked JSON writer for /api/status using a 2*TCP-MSS buffer
// to avoid per-second PSRAM ArduinoJson DOM construction and double traversal.
// Frame HTTP/1.1 chunked transfer directly into a single contiguous write so
// TCP_NODELAY does not split each chunk into 3 separate Wi-Fi/TCP packets
// (header + body + CRLF) and avoids WebServer::sendContent()'s malloc(19).
inline bool writeFramedChunk(NetworkClient& client, char* rawBuf, size_t prefixCap,
                             size_t payloadLen) {
  static constexpr char kHex[] = "0123456789abcdef";
  char* p = rawBuf + prefixCap;
  *--p = '\n';
  *--p = '\r';
  size_t v = payloadLen;
  do {
    *--p = kHex[v & 0xFU];
    v >>= 4;
  } while (v != 0);
  char* end = rawBuf + prefixCap + payloadLen;
  end[0] = '\r';
  end[1] = '\n';
  const size_t total = static_cast<size_t>((end + 2) - p);
  return client.write(reinterpret_cast<const uint8_t*>(p), total) == total;
}

inline bool writeChunkedEnd(NetworkClient& client) {
  static constexpr uint8_t kEnd[5] = {'0', '\r', '\n', '\r', '\n'};
  return client.write(kEnd, sizeof(kEnd)) == sizeof(kEnd);
}

class StatusChunkWriter {
 public:
  static constexpr size_t kChunkPrefix = 12;
  static constexpr size_t kChunkSuffix = 2;
  static constexpr size_t kBufBytes = 2920;  // 2 * 1460-byte TCP MSS.
  static constexpr size_t kAllocBytes = kChunkPrefix + kBufBytes + kChunkSuffix;
  static constexpr size_t kFlushThreshold = 2400;

  StatusChunkWriter(WebServer& server, char* rawBuf, size_t payloadCap)
      : server_(server), rawBuf_(rawBuf), buf_(rawBuf + kChunkPrefix), cap_(payloadCap) {}

  bool failed() const { return failed_; }

  [[gnu::noinline]] bool flush() {
    if (failed_) return false;
    if (used_ == 0) return true;
#ifdef ESP_PLATFORM
    (void)esp_task_wdt_reset();
#endif
    auto client = server_.client();
    if (!client.connected()) {
      failed_ = true;
      used_ = 0;
      return false;
    }
    if (!started_) {
      client.setNoDelay(true);
      server_.setContentLength(CONTENT_LENGTH_UNKNOWN);
      server_.send(200, "application/json", "");
      started_ = true;
    }
    if (!writeFramedChunk(client, rawBuf_, kChunkPrefix, used_)) {
      failed_ = true;
    }
    used_ = 0;
    if (!client.connected()) {
      failed_ = true;
      return false;
    }
    return !failed_;
  }

  void finish() {
    (void)flush();
    if (started_) {
      auto client = server_.client();
      if (failed_ || !client.connected() || !writeChunkedEnd(client)) client.stop();
      server_.setContentLength(CONTENT_LENGTH_NOT_SET);
    }
  }

  [[gnu::noinline]] void openObj(const char* key = nullptr) {
    if (key) {
      if (!writeKey(key)) return;
    } else {
      if (!prepare()) return;
      if (!first_ && !appendRawChar(buf_, cap_, used_, ',')) { failed_ = true; return; }
    }
    if (!appendRawChar(buf_, cap_, used_, '{')) { failed_ = true; return; }
    first_ = true;
  }

  [[gnu::noinline]] void closeObj() {
    if (!prepare()) return;
    if (!appendRawChar(buf_, cap_, used_, '}')) { failed_ = true; return; }
    first_ = false;
  }

  [[gnu::noinline]] void openArr(const char* key) {
    if (!writeKey(key)) return;
    if (!appendRawChar(buf_, cap_, used_, '[')) { failed_ = true; return; }
    first_ = true;
  }

  [[gnu::noinline]] void closeArr() {
    if (!prepare()) return;
    if (!appendRawChar(buf_, cap_, used_, ']')) { failed_ = true; return; }
    first_ = false;
  }

  [[gnu::noinline]] void arrU32(uint32_t v) {
    if (!prepare()) return;
    if ((!first_ && !appendRawChar(buf_, cap_, used_, ',')) ||
        !appendU32(buf_, cap_, used_, v)) {
      failed_ = true;
      return;
    }
    first_ = false;
  }

  [[gnu::noinline]] void kvStr(const char* key, const char* s) {
    if (!writeKey(key)) return;
    if (appendJsonString(buf_, cap_, used_, s)) return;
    if (!flush() || !appendJsonString(buf_, cap_, used_, s)) failed_ = true;
  }

  [[gnu::noinline]] void kvBool(const char* key, bool v) {
    if (!writeKey(key)) return;
    const bool ok = v ? appendLit(buf_, cap_, used_, "true")
                      : appendLit(buf_, cap_, used_, "false");
    if (!ok) failed_ = true;
  }

  [[gnu::noinline]] void kvU32(const char* key, uint32_t v) {
    if (!writeKey(key)) return;
    if (!appendU32(buf_, cap_, used_, v)) failed_ = true;
  }

  [[gnu::noinline]] void kvI32(const char* key, int32_t v) {
    if (!writeKey(key)) return;
    if (!appendI32(buf_, cap_, used_, v)) failed_ = true;
  }

  [[gnu::noinline]] void kvU64(const char* key, uint64_t v) {
    if (!writeKey(key)) return;
    if (!appendU64(buf_, cap_, used_, v)) failed_ = true;
  }

  [[gnu::noinline]] void kvI64(const char* key, int64_t v) {
    if (!writeKey(key)) return;
    if (!appendI64(buf_, cap_, used_, v)) failed_ = true;
  }

  [[gnu::noinline]] void kvFloat(const char* key, float v, uint8_t decimals = 4) {
    if (!writeKey(key)) return;
    if (!appendScaledFloat(buf_, cap_, used_, v, decimals)) failed_ = true;
  }

 private:
  [[gnu::noinline]] bool prepare() {
    if (failed_) return false;
    return used_ < kFlushThreshold || flush();
  }

  [[gnu::noinline]] bool writeKey(const char* key) {
    if (!prepare()) return false;
    const bool ok = (first_ || appendRawChar(buf_, cap_, used_, ',')) &&
                    appendRawChar(buf_, cap_, used_, '"') &&
                    appendRawStr(buf_, cap_, used_, key) &&
                    appendLit(buf_, cap_, used_, "\":");
    if (!ok) {
      failed_ = true;
      return false;
    }
    first_ = false;
    return true;
  }

  WebServer& server_;
  char* rawBuf_;
  char* buf_;
  size_t cap_;
  size_t used_ = 0;
  bool first_ = true;
  bool started_ = false;
  bool failed_ = false;
};

// Keep per-sensor serialization separate to limit register spills on the S3.
[[gnu::noinline]]
static void appendSensorStatus(StatusChunkWriter& w, const SensorView& view,
                               uint64_t snapshotMs, SensorRegistry& registry) {
  const auto& telemetry = view.runtime.telemetry;
  const auto sensorType = telemetry.sensorType;
  const uint16_t capabilities = telemetry.capabilities;
  const bool liveSensor = lil::protocol::isLiveSensor(sensorType);
  const bool batteryProtection =
      (telemetry.flags & lil::protocol::kBatteryProtectionActive) != 0;
  const bool recordingActive = (view.runtime.hasRecordingStatus &&
      view.runtime.recording.state == lil::recording::State::Recording) ||
      (view.runtime.hasTelemetry &&
       liveSensor &&
       (telemetry.operatingMode == lil::protocol::SensorOperatingMode::kContinuousMotion ||
        telemetry.operatingMode == lil::protocol::SensorOperatingMode::kContinuousPrecision));
  const bool periodicPrecision =
      (sensorType == lil::protocol::EnvironmentalSensorType::kLsm6dsox ||
       sensorType == lil::protocol::EnvironmentalSensorType::kTmp117) &&
      !recordingActive;
  const uint64_t ageMs = (view.runtime.hasTelemetry &&
                          snapshotMs >= view.runtime.lastSeenMonotonicMs)
                             ? snapshotMs - view.runtime.lastSeenMonotonicMs
                             : 0;
  const uint32_t onlineLimitMs =
      batteryProtection ? 26UL * 60UL * 60UL * 1000UL :
      liveSensor && !periodicPrecision ? 15000UL :
      max(view.config.sleepSeconds < 60 ? 5000UL : 120000UL, view.config.sleepSeconds * 3000UL);
  char macText[18];
  formatMacText(view.config.mac, macText);
  w.openObj();
  w.kvStr("mac", macText);
  w.kvStr("name", view.config.name);
  uint32_t historyRevision = 0;
  auto* history = registry.normalHistory();
  if (history) {
    const auto info = history->info(view.config.mac);
    historyRevision = info.revision;
    w.kvBool("normalHistory", !recordingActive &&
        view.config.environmentalSensorType != lil::protocol::EnvironmentalSensorType::kMax30102 &&
        sensorType != lil::protocol::EnvironmentalSensorType::kMax30102);
    w.openObj("history");
    w.kvU32("points", info.points);
    w.kvU32("durablePoints", info.durablePoints);
    w.kvU32("pendingPoints", info.pendingPoints);
    w.kvU32("capacityPoints", info.capacityPoints);
    w.kvU32("oldest", info.oldest);
    w.kvU32("newest", info.newest);
    w.kvU32("intervalSeconds", info.intervalSeconds);
    w.kvBool("writeFailed", info.writeFailed);
    w.kvU32("dropped", info.dropped);
    w.kvBool("available", info.available);
    w.closeObj();
  }
  w.kvU32("sleepSeconds", view.config.sleepSeconds);
  w.kvU32("revision", view.config.revision);
  w.kvBool("provisioned", view.config.provisioned);
  w.kvU32("profileSlot", view.config.thingSpeakProfileSlot);
  w.kvU32("channelId", view.config.thingSpeakChannelId);
  w.kvBool("uploadEnabled", view.config.cloudUploadEnabled);
  w.kvBool("writeKeySet", view.config.thingSpeakWriteKey[0] != '\0');
  w.kvU32("temperatureField", view.config.thingSpeakFields.temperature);
  w.kvU32("humidityField", view.config.thingSpeakFields.humidity);
  w.kvU32("pressureField", view.config.thingSpeakFields.pressure);
  w.kvU32("iaqField", view.config.thingSpeakFields.iaq);
  w.kvU32("batteryField", view.config.thingSpeakFields.battery);
  w.kvU32("gasResistanceField", view.config.thingSpeakFields.gasResistance);
  w.kvU32("configuredSensorType",
          static_cast<uint8_t>(view.config.environmentalSensorType));
  w.kvBool("configPending", !commissioningConfirmed(view.config, view.runtime));
  w.kvBool("resetPending", (view.config.pendingFlags & lil::protocol::kFactoryReset) != 0);
  w.kvU32("sensorType", static_cast<uint8_t>(sensorType));
  w.kvFloat("temperatureOffsetC", view.config.temperatureOffsetC, 4);
  w.kvFloat("batteryCalibrationFactor", view.config.batteryCalibrationFactor, 4);
  w.kvBool("seen", view.runtime.hasTelemetry);
  w.kvBool("restored", view.runtime.hasPersistedTelemetry);
  w.kvBool("online", view.runtime.hasTelemetry && ageMs <= onlineLimitMs);
  w.kvU64("ageMs", ageMs);
  w.kvI32("rssi", view.runtime.stationRssi);
  w.kvFloat("sensorTxPowerDbm",
            static_cast<float>(view.runtime.sensorTxPowerQuarterDbm) * 0.25F, 2);
  const auto& timing = telemetry.live;
  w.kvBool("timingKnown",
           view.runtime.hasTelemetry &&
           (timing.flags & lil::protocol::kLiveTimingKnown) != 0);
  w.kvI64("acquisitionAgeMs",
          (!view.runtime.hasTelemetry || timing.acquisitionAgeMs == UINT16_MAX)
              ? -1
              : int64_t(timing.acquisitionAgeMs) + int64_t(ageMs));
  w.kvI64("estimateAgeMs",
          (!view.runtime.hasTelemetry || timing.estimateAgeMs == UINT16_MAX)
              ? -1
              : int64_t(timing.estimateAgeMs) + int64_t(ageMs));
  w.kvU32("measurementWindowMs", uint16_t(timing.windowMs));
  w.kvU32("warmupMs", uint16_t(timing.warmupMs));
  w.kvU32("processingMs", uint16_t(timing.processingMs));
  w.kvU32("receivedIntervalMs", view.runtime.receivedIntervalMs);
  if (view.runtime.hasRecordingStatus && !batteryProtection) {
    const auto& recording = view.runtime.recording;
    char session[17];
    formatSessionText(recording.session, session);
    w.openObj("recording");
    w.kvU32("state", static_cast<uint8_t>(recording.state));
    w.kvU32("pending", uint32_t(recording.pending));
    w.kvU32("capacity", uint32_t(recording.capacity));
    w.kvU32("elapsedMs", uint32_t(recording.elapsedMs));
    w.kvU32("dropped", uint32_t(recording.dropped));
    w.kvStr("session", session);
    w.closeObj();
  }
  const auto& pulse = telemetry.pulse;
  w.kvFloat("heartRate",
            (capabilities & lil::protocol::kHeartRate) ? float(pulse.beatsPerMinute) : 0.0F, 2);
  w.kvU32("red", uint32_t(pulse.red));
  w.kvU32("infrared", uint32_t(pulse.infrared));
  w.kvU32("pulseQuality", pulse.quality);
  w.kvU32("pulseStatus", pulse.status);
  w.kvBool("live", !batteryProtection && liveSensor);
  w.kvBool("batteryProtection", batteryProtection);
  w.kvU32("liveRevision", view.runtime.receivedPackets);
  w.kvBool("normalSampling", periodicPrecision);
  w.kvU32("reportIntervalMs",
          batteryProtection ? 86400000UL : liveSensor && !periodicPrecision ?
              (sensorType == lil::protocol::EnvironmentalSensorType::kLsm6dsox && recordingActive ?
                  lil::timing::imuRecordingIntervalMs(view.runtime.recording.elapsedMs) :
                  lil::protocol::liveReportIntervalMs(sensorType)) : view.config.sleepSeconds * 1000UL);
  const auto& motion = telemetry.motion;
  static constexpr char kAxisKeys[6][3] = {"ax", "ay", "az", "gx", "gy", "gz"};
  w.openObj("motionReference");
  w.kvBool("enabled", view.motionReference.enabled);
  for (size_t axis = 0; axis < 3; ++axis) {
    w.kvFloat(kAxisKeys[axis], view.motionReference.accelerationG[axis], 6);
    w.kvFloat(kAxisKeys[axis + 3], view.motionReference.angularRateDps[axis], 4);
  }
  w.closeObj();
  for (size_t axis = 0; axis < 3; ++axis) {
    w.kvFloat(kAxisKeys[axis], float(motion.accelerationG[axis]), 6);
    w.kvFloat(kAxisKeys[axis + 3], float(motion.angularRateDps[axis]), 4);
  }
  w.kvFloat("peakAcceleration", float(motion.peakAccelerationG), 6);
  w.kvFloat("peakAngularRate", float(motion.peakAngularRateDps), 4);
  w.kvU32("motionSamples", uint16_t(motion.sampleCount));
  w.kvBool("motionOverrun", motion.fifoOverrun != 0);
  w.kvFloat("temperature", float(telemetry.temperatureC),
            sensorType == lil::protocol::EnvironmentalSensorType::kTmp117 ? 6 : 4);
  w.kvFloat("humidity", float(telemetry.humidityPercent), 4);
  w.kvFloat("pressure", float(telemetry.pressureHpa), 4);
  w.kvFloat("iaq", float(telemetry.iaq), 4);
  w.kvU32("iaqAccuracy", telemetry.iaqAccuracy);
  w.kvU32("iaqCalibrationPhase",
          static_cast<uint8_t>(telemetry.iaqCalibrationPhase));
  w.kvU32("iaqCalibrationElapsedMinutes",
          uint16_t(telemetry.iaqCalibrationElapsedMinutes));
  w.kvU32("iaqCalibrationRemainingMinutes",
          uint16_t(telemetry.iaqCalibrationRemainingMinutes));
  w.kvBool("bme680QuickStartComplete", view.config.bme680QuickStartComplete);
  w.kvFloat("gasResistanceOhms", float(telemetry.gasResistanceOhms), 4);
  if (capabilities & lil::protocol::kSpectral) {
    w.openArr("spectral");
    for (size_t ch = 0; ch < 10; ++ch) {
      w.arrU32(uint16_t(telemetry.extended.spectral.channels[ch]));
    }
    w.closeArr();
    w.kvU32("spectralGain", uint8_t(telemetry.extended.spectral.gainCode));
    w.kvU32("spectralIntMs", uint16_t(telemetry.extended.spectral.integrationMs));
    w.kvU32("spectralStatus", uint8_t(telemetry.extended.spectral.status));
  }
  if (capabilities & lil::protocol::kDistance) {
    w.kvU32("distanceMm", uint16_t(telemetry.extended.distance.distanceMm));
    w.kvU32("signalRateKcps", uint16_t(telemetry.extended.distance.signalRateKcps));
    w.kvU32("ambientRateKcps", uint16_t(telemetry.extended.distance.ambientRateKcps));
    w.kvU32("rangeStatus", uint8_t(telemetry.extended.distance.rangeStatus));
    w.kvU32("distanceMode", uint8_t(telemetry.extended.distance.mode));
  } else if (sensorType ==
             lil::protocol::EnvironmentalSensorType::kVl53l1x) {
    w.kvU32("rangeStatus", uint8_t(telemetry.extended.distance.rangeStatus));
  }
  if (capabilities & lil::protocol::kAirQualityGas) {
    w.kvU32("eco2", uint16_t(telemetry.extended.airQuality.eco2Ppm));
    w.kvU32("tvoc", uint16_t(telemetry.extended.airQuality.tvocPpb));
    w.kvU32("ccsRawCurrent", uint8_t(telemetry.extended.airQuality.rawCurrentUa));
    w.kvU32("ccsRawAdc", uint16_t(telemetry.extended.airQuality.rawAdc));
    w.kvU32("ccsStatus", uint8_t(telemetry.extended.airQuality.status));
    w.kvU32("ccsError", uint8_t(telemetry.extended.airQuality.errorId));
  } else if (sensorType ==
             lil::protocol::EnvironmentalSensorType::kCcs811) {
    w.kvU32("ccsStatus", uint8_t(telemetry.extended.airQuality.status));
    w.kvU32("ccsError", uint8_t(telemetry.extended.airQuality.errorId));
  }
  w.kvU32("capabilities", capabilities);
  w.kvU32("telemetryFlags", uint16_t(telemetry.flags));
  w.kvU32("batteryMv", uint16_t(telemetry.batteryMillivolts));
  w.kvU32("pcbVersion", telemetry.pcbVersion);
  w.kvU32("operatingMode", static_cast<uint8_t>(
      (view.runtime.hasTelemetry || view.runtime.hasPersistedTelemetry)
          ? telemetry.operatingMode
          : lil::protocol::SensorOperatingMode::kUnknown));
  w.kvU32("appliedRevision", uint32_t(telemetry.appliedConfigRevision));
  w.kvU32("historyRevision",
          history ? historyRevision : registry.historyRevision(view.config.mac));
  w.closeObj();
}

char* WebPortal::ensureStatusChunkBuffer() {
  if (!statusChunkBuf_) {
    // Keep the reusable 2.9 KiB chunk buffer in internal SRAM to eliminate
    // per-request malloc/free churn and PSRAM write-allocate cache misses.
    statusChunkBuf_ = static_cast<char*>(heap_caps_malloc(
        StatusChunkWriter::kAllocBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!statusChunkBuf_) {
      statusChunkBuf_ = static_cast<char*>(heap_caps_malloc(
          StatusChunkWriter::kAllocBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    }
  }
  return statusChunkBuf_;
}

void WebPortal::sendJsonStatus() {
  // WebServer handlers are serialized; allocate the view snapshot buffer lazily
  // in PSRAM (with internal-RAM fallback) to keep the sensor array out of internal DRAM.
  if (sensorViews_ == nullptr) {
    void* raw = heap_caps_malloc(kMaxSensors * sizeof(SensorView),
                                 MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!raw) {
      raw = heap_caps_malloc(kMaxSensors * sizeof(SensorView), MALLOC_CAP_8BIT);
    }
    if (!raw) {
      sendNoCache(server_);
      server_.send(503, "application/json",
                   "{\"success\":false,\"message\":\"Status buffer unavailable\"}");
      return;
    }
    sensorViews_ = new (raw) SensorView[kMaxSensors]();
  }
  if (!ensureStatusChunkBuffer()) {
    sendNoCache(server_);
    server_.send(503, "application/json",
                 "{\"success\":false,\"message\":\"Status memory temporarily unavailable\"}");
    return;
  }

  const size_t count = registry_->views(sensorViews_, kMaxSensors);
  const uint64_t snapshotMs = lil::timing::signedUsToMs(esp_timer_get_time());
  size_t provisionedCount = 0;
  size_t pendingCount = 0;
  size_t uploadEnabledCount = 0;
  for (size_t i = 0; i < count; ++i) {
    if (sensorViews_[i].config.provisioned) {
      ++provisionedCount;
      if (sensorViews_[i].config.cloudUploadEnabled) ++uploadEnabledCount;
    } else {
      ++pendingCount;
    }
  }

  sendNoCache(server_);
  StatusChunkWriter w(server_, statusChunkBuf_, StatusChunkWriter::kBufBytes);
  w.openObj();
  w.kvU32("capacity", kMaxSensors);
  w.kvBool("storageAvailable", store_->storageAvailable());
  w.kvU64("uptimeMs", snapshotMs);
  w.kvU32("freeHeap", ESP.getFreeHeap());

  constexpr uint32_t internalCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  constexpr uint32_t externalCaps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
  multi_heap_info_t heap;
  heap_caps_get_info(&heap, internalCaps);
  w.openObj("memory");
  w.kvU32("internalFreeBytes", heap.total_free_bytes);
  w.kvU32("internalMinimumFreeBytes", heap.minimum_free_bytes);
  w.kvU32("internalLargestBlockBytes", heap.largest_free_block);
  heap_caps_get_info(&heap, externalCaps);
  w.kvU32("psramFreeBytes", heap.total_free_bytes);
  w.kvU32("psramLargestBlockBytes", heap.largest_free_block);
  w.closeObj();

  char stationIpBuf[16];
  char apIpBuf[16];
  w.openObj("wifi");
  w.kvBool("connected", wifi_->stationConnected());
  w.kvStr("ssid", wifi_->stationSsidCstr());
  w.kvStr("ip", wifi_->formatStationIp(stationIpBuf));
  w.kvBool("apActive", wifi_->setupPortalActive());
  w.kvStr("apIp", wifi_->formatAccessPointIp(apIpBuf));
  w.kvStr("apSsid", wifi_->accessPointSsid());
  w.kvU32("channel", wifi_->channel());
  w.kvStr("hostname", "w-charger");
  w.closeObj();

  w.openObj("espnow");
  w.kvU32("received", gateway_->receivedPackets());
  w.kvU32("invalid", gateway_->invalidPackets());
  w.kvU32("dropped", gateway_->droppedPackets());
  w.kvU32("persistenceDrops", gateway_->persistenceDrops());
  w.kvU32("peerFailures", gateway_->peerFailures());
  w.kvU32("replyBusyDrops", gateway_->replyBusyDrops());
  w.kvU32("replyMacFailures", gateway_->replyMacFailures());
  w.closeObj();

  w.openObj("cloud");
  w.kvI32("lastHttpStatus", thingSpeak_->lastHttpStatus());
  w.kvI32("lastEntryId", thingSpeak_->lastEntryId());
  w.kvBool("lastUploadFailed", thingSpeak_->lastUploadFailed());
  w.kvU32("successfulUploads", thingSpeak_->successfulUploads());
  w.kvU32("failedUploads", thingSpeak_->failedUploads());
  w.kvU64("lastAttemptAgeMs", thingSpeak_->lastAttemptAgeMs());
  w.kvU64("lastSuccessAgeMs", thingSpeak_->lastSuccessAgeMs());
  w.kvU32("droppedJobs", thingSpeak_->droppedJobs());
  w.kvU32("configuredSensors", provisionedCount);
  w.kvU32("pendingSensors", pendingCount);
  w.kvU32("uploadEnabledSensors", uploadEnabledCount);
  w.closeObj();

  w.openArr("sensors");
  for (size_t i = 0; i < count && !w.failed(); ++i) {
    appendSensorStatus(w, sensorViews_[i], snapshotMs, *registry_);
  }
  w.closeArr();
  w.closeObj();
  w.finish();
}

void WebPortal::sendRecordings() {
  uint8_t mac[6];
  if (!SensorRegistry::parseMac(webArg(server_, "mac"), mac) || !registry_->contains(mac)) {
    sendJsonResult(false, "Sensor not found"); return;
  }
  JsonDocument doc(psramJsonAllocator()); doc["freeBytes"] = recordingArchive.freeBytes();
  auto sessions = doc["sessions"].to<JsonArray>();
  for (const auto& info : recordingArchive.list(mac)) recordingInfoJson(sessions.add<JsonObject>(), info);
  if (doc.overflowed()) { sendJsonResult(false, "Recording list memory unavailable"); return; }
  sendNoCache(server_);
  sendStreamedJsonDocument(server_, doc);
}
template <class Append>
static void sendPointPage(WebServer& server, const JsonDocument& header, size_t count,
                          Append append) {
  constexpr int external = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
  constexpr int internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
  constexpr size_t kPrefix = StatusChunkWriter::kChunkPrefix;
  constexpr size_t kSuffix = StatusChunkWriter::kChunkSuffix;
  size_t capacity = 16384, threshold = 11680;  // Eight TCP segments.
  auto* rawBuf = static_cast<char*>(heap_caps_malloc(kPrefix + capacity + kSuffix, external));
  if (!rawBuf) {
    capacity = 4096;
    threshold = 2920;
    rawBuf = static_cast<char*>(heap_caps_malloc(kPrefix + capacity + kSuffix, internal));
  }
  sendNoCache(server);
  bool started = false;
  auto flush = [&](const char*, size_t length) {
#ifdef ESP_PLATFORM
    (void)esp_task_wdt_reset();
#endif
    auto client = server.client();
    if (!client.connected()) return false;
    if (!started) {
      client.setNoDelay(true);
      server.setContentLength(CONTENT_LENGTH_UNKNOWN);
      server.send(200, "application/json", "");
      started = true;
    }
    return writeFramedChunk(client, rawBuf, kPrefix, length) && client.connected();
  };
  const bool ok = rawBuf &&
      writePointPage(header, count, rawBuf + kPrefix, capacity, threshold, append, flush);
  heap_caps_free(rawBuf);
  if (!started) {
    server.send(503, "application/json", "{\"success\":false,\"message\":\"Page buffer unavailable\"}");
    return;
  }
  auto client = server.client();
  if (!ok || !client.connected() || !writeChunkedEnd(client)) client.stop();
  server.setContentLength(CONTENT_LENGTH_NOT_SET);
}

void WebPortal::sendRecording() {
  uint8_t mac[6];
  const uint64_t session = recordingSession(webArg(server_, "session"));
  if (!session || !SensorRegistry::parseMac(webArg(server_, "mac"), mac) || !registry_->contains(mac)) {
    sendJsonResult(false, "Invalid recording"); return;
  }
  uint32_t requestedCapacity = 128;
  if (!readUnsignedArgument(server_, "limit", requestedCapacity, 1, 512, true)) {
    sendJsonResult(false, "Invalid recording page size"); return;
  }
  uint32_t offset = 0, fromMs = UINT32_MAX;
  if (!readUnsignedArgument(server_, "offset", offset, 0, UINT32_MAX, true) ||
      !readUnsignedArgument(server_, "fromMs", fromMs, 0, UINT32_MAX, true)) {
    sendJsonResult(false, "Invalid recording cursor"); return;
  }
  size_t capacity = requestedCapacity;
  const size_t fallbackCapacity = min(capacity, size_t(128));
  bool usedFallback = false;
  auto* records = static_cast<lil::recording::Record*>(
      allocatePsramOrGuardedInternal(capacity * sizeof(lil::recording::Record),
                                     fallbackCapacity * sizeof(lil::recording::Record),
                                     &usedFallback));
  if (usedFallback) capacity = fallbackCapacity;
  if (!records) { sendJsonResult(false, "Recording buffer unavailable"); return; }
  RecordingInfo info{};
  const size_t count = recordingArchive.read(mac, session, offset, records, capacity, info, fromMs);
  if (!info.session) { heap_caps_free(records); sendJsonResult(false, "Recording not found"); return; }
  if (info.readError) { heap_caps_free(records); sendJsonResult(false, "Stored recording could not be read. Retry before exporting."); return; }
  JsonDocument metadata; recordingInfoJson(metadata.to<JsonObject>(), info);
  metadata["nextOffset"] = offset;
  sendPointPage(server_, metadata, count, [records](char* dst, size_t cap, size_t& used, size_t i) {
    return appendRecordingPointJson(dst, cap, used, records[i]);
  });
  heap_caps_free(records);
}
void WebPortal::deleteRecording() {
  uint8_t mac[6];
  uint64_t pending;
  const uint64_t session = recordingSession(webArg(server_, "session"));
  if (!session || !SensorRegistry::parseMac(webArg(server_, "mac"), mac) ||
      !registry_->pendingRecordingSession(mac, pending)) {
    sendJsonResult(false, "Invalid recording"); return;
  }
  // A partial session still being replayed cannot be removed underneath ACKs.
  if (pending == session) {
    sendJsonResult(false, "Wait for synchronization or start a replacement recording on the sensor");
    return;
  }
  const bool removed = recordingArchive.remove(mac, session);
  sendJsonResult(removed, removed ? "Recording deleted" : "Recording could not be deleted");
}

void WebPortal::setMotionReference() {
  uint8_t mac[6];
  const bool clear = webArg(server_, "clear") == "1";
  const bool saved = SensorRegistry::parseMac(webArg(server_, "mac"), mac) && registry_->setMotionReference(mac, clear);
  sendJsonResult(saved, saved ? (clear ? "Motion reference cleared." : "All six axes are now relative to this resting position.") :
      "Could not set the reference. Keep the sensor still on the table and wait for a fresh motion reading.");
}

void WebPortal::sendSparklines() {
  auto* history = registry_->normalHistory();
  if (!history || !sensorViews_) {
    sendNoCache(server_);
    const SparklineWireHeader empty{kSparklineMagic, kSparklineVersion, 0};
    server_.setContentLength(sizeof(empty));
    server_.send(200, "application/octet-stream", "");
    server_.sendContent(reinterpret_cast<const char*>(&empty), sizeof(empty));
    return;
  }
  if (!sparklineBuf_) {
    if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) >
        SparklineCache::kMaxWireBytes + 64U * 1024U) {
      sparklineBuf_ = static_cast<uint8_t*>(
          heap_caps_malloc(SparklineCache::kMaxWireBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    }
    if (!sparklineBuf_) {
      sparklineBuf_ = static_cast<uint8_t*>(
          heap_caps_malloc(SparklineCache::kMaxWireBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
  }
  if (!sparklineBuf_) {
    server_.send(503, "application/octet-stream", "");
    return;
  }
  const size_t count = registry_->views(sensorViews_, kMaxSensors);
  uint8_t macs[kMaxSensors][6]{};
  size_t macCount = 0;
  for (size_t i = 0; i < count; ++i) {
    if (sensorViews_[i].config.provisioned) {
      memcpy(macs[macCount++], sensorViews_[i].config.mac, 6);
    }
  }
  const size_t bytes = macCount
      ? history->encodeSparklines(sparklineBuf_, SparklineCache::kMaxWireBytes, macs, macCount)
      : 0;
  sendNoCache(server_);
  if (bytes >= sizeof(SparklineWireHeader)) {
    server_.setContentLength(bytes);
    server_.send(200, "application/octet-stream", "");
    server_.sendContent(reinterpret_cast<const char*>(sparklineBuf_), bytes);
  } else {
    const SparklineWireHeader empty{kSparklineMagic, kSparklineVersion, 0};
    server_.setContentLength(sizeof(empty));
    server_.send(200, "application/octet-stream", "");
    server_.sendContent(reinterpret_cast<const char*>(&empty), sizeof(empty));
  }
}

void WebPortal::sendJsonHistory() {
  uint32_t afterMs = 0;
  if (!readUnsignedArgument(server_, "afterMs", afterMs, 0, UINT32_MAX, true)) {
    sendJsonResult(false, "Invalid history cursor"); return;
  }
  uint8_t mac[6]{};
  if (!SensorRegistry::parseMac(webArg(server_, "mac"), mac)) {
    sendJsonResult(false, "Invalid sensor MAC address");
    return;
  }
  HistorySource source;
  if (!registry_->historySource(mac, source)) {
    sendJsonResult(false, "Sensor not found");
    return;
  }
  using Type = lil::protocol::EnvironmentalSensorType;
  const bool optical = source.configured == Type::kMax30102 || source.reported == Type::kMax30102;
  const bool live = webArg(server_, "source") == "live";
  if (registry_->normalHistory() && !live && !optical) {
    sendPagedHistory(mac);
    return;
  }
  const bool reportedLive = lil::protocol::isLiveSensor(source.reported);
  if (live || optical || (reportedLive && !source.batteryProtection)) {
    const auto liveType = reportedLive ? source.reported :
        lil::protocol::isLiveSensor(source.configured) ? source.configured : Type::kMax30102;
    const size_t liveCapacity = liveHistoryCapacity(liveType);
    auto* samples = static_cast<LiveSample*>(
        allocatePsramOrGuardedInternal(liveCapacity * sizeof(LiveSample)));
    if (!samples) { sendJsonResult(false, "Live history is temporarily unavailable"); return; }
    const uint32_t* cursor = webHasArg(server_, "afterMs") ? &afterMs : nullptr;
    const size_t count = registry_->liveHistory(mac, samples, liveCapacity, cursor);
    const uint32_t now = millis();
    JsonDocument header;
    header["live"] = true;
    header["bucketSeconds"] = lil::protocol::liveReportIntervalMs(liveType) / 1000.0F;
    sendPointPage(server_, header, count, [samples, now](char* cb, size_t capacity,
                                                       size_t& clen, size_t i) {
      const auto& sample = samples[i];
      return appendLivePointJson(cb, capacity, clen, sample.telemetry, sample.receivedMs, now);
    });
    heap_caps_free(samples);
    return;
  }
  sendNoCache(server_);
  server_.send(503, "application/json",
               "{\"success\":false,\"message\":\"History storage is unavailable\"}");
}

void WebPortal::sendPagedHistoryBinary(const uint8_t mac[6]) {
  uint32_t after = 0, until = 0, oldest = 0, limit = 0;
  if (!readUnsignedArgument(server_, "after", after, 0, UINT32_MAX, true) ||
      !readUnsignedArgument(server_, "until", until, 0, UINT32_MAX, true) ||
      !readUnsignedArgument(server_, "oldest", oldest, 0, UINT32_MAX, true) ||
      !readUnsignedArgument(server_, "limit", limit, 0, UINT32_MAX, true)) {
    sendJsonResult(false, "Invalid history stream parameters");
    return;
  }
  auto* history = registry_->normalHistory();
  const auto info = history->info(mac);
  if (!info.available) {
    sendJsonResult(false, "History storage is unavailable; existing files were preserved.");
    return;
  }
  if (!until) until = info.newest;
  if (!oldest) oldest = info.oldest;
  if (info.oldest && oldest < info.oldest) {
    sendJsonResult(false, "History changed while loading. Retry the selected window.");
    return;
  }
  char* rawBuf = ensureStatusChunkBuffer();
  if (!rawBuf) {
    sendJsonResult(false, "History stream buffer unavailable");
    return;
  }
  // Zero-copy framed layout inside StatusChunkWriter::kAllocBytes (2934 B):
  //   [0..11]      first-chunk hex header prefix
  //   [12..59]     48-byte BinaryHistoryHeader (bytes [48..59] reused as prefix for chunks 2..N)
  //   [60..2923]   2864-byte row chunk scratch passed directly to PagedHistory::streamBinary()
  //   [2924..2933] spare space + 2-byte CRLF chunk suffix
  constexpr size_t kPrefix = StatusChunkWriter::kChunkPrefix;
  constexpr size_t kHeaderSize = sizeof(BinaryHistoryHeader);
  constexpr size_t kTrailerSize = sizeof(BinaryHistoryTrailer);
  constexpr size_t kScratchOffset = kPrefix + kHeaderSize;
  constexpr size_t kScratchCap = StatusChunkWriter::kBufBytes - kHeaderSize - kTrailerSize;
  static_assert(kHeaderSize >= kPrefix, "Header must fit subsequent chunk prefixes");
  static_assert((kScratchOffset & 3U) == 0, "Binary history scratch must be 4-byte aligned");
  static_assert(kScratchOffset + kScratchCap + kTrailerSize + StatusChunkWriter::kChunkSuffix <=
                    StatusChunkWriter::kAllocBytes,
                "Binary history chunk layout exceeds allocated buffer");

  BinaryHistoryHeader hdr{};
  hdr.magic = kBinaryHistoryMagic;
  hdr.version = kBinaryHistoryVersion;
  hdr.headerBytes = sizeof(BinaryHistoryHeader);
  hdr.bucketSeconds = info.intervalSeconds;
  hdr.capacityPoints = info.capacityPoints;
  hdr.pointsTotal = info.points;
  hdr.durablePoints = info.durablePoints;
  hdr.pendingPoints = info.pendingPoints;
  hdr.oldest = oldest;
  hdr.newest = info.newest;
  hdr.until = until;
  hdr.nextAfter = 0;
  hdr.flags = 0;
  memcpy(rawBuf + kPrefix, &hdr, kHeaderSize);

  sendNoCache(server_);
  auto client = server_.client();
  client.setNoDelay(true);
  server_.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server_.send(200, "application/octet-stream", "");

  struct EmitState {
    NetworkClient* client;
    char* rawBuf;
    bool firstChunk;
    bool streamOk;
  } emitState{&client, rawBuf, true, true};

  auto emitFn = [](const uint8_t*, size_t len, void* ctx) -> bool {
#ifdef ESP_PLATFORM
    (void)esp_task_wdt_reset();
#endif
    auto* st = static_cast<EmitState*>(ctx);
    if (!st->client->connected()) {
      st->streamOk = false;
      return false;
    }
    if (st->firstChunk) {
      st->firstChunk = false;
      st->streamOk = writeFramedChunk(*st->client, st->rawBuf, kPrefix, kHeaderSize + len) &&
                     st->client->connected();
    } else {
      st->streamOk = writeFramedChunk(*st->client, st->rawBuf + kHeaderSize, kPrefix, len) &&
                     st->client->connected();
    }
    return st->streamOk;
  };

  const auto result = history->streamBinary(
      mac, after, until, oldest, limit,
      reinterpret_cast<uint8_t*>(rawBuf + kScratchOffset), kScratchCap,
      emitFn, &emitState);

  if (emitState.streamOk && client.connected()) {
    BinaryHistoryTrailer trailer{};
    trailer.kind = 0;
    trailer.status = result.stale ? 1U : (result.readError ? 2U : 0U);
    trailer.count = 0;
    trailer.nextAfter = result.nextAfter;
    memcpy(rawBuf + kScratchOffset, &trailer, kTrailerSize);
    if (emitState.firstChunk) {
      emitState.streamOk = writeFramedChunk(client, rawBuf, kPrefix, kHeaderSize + kTrailerSize);
    } else {
      emitState.streamOk = writeFramedChunk(client, rawBuf + kHeaderSize, kPrefix, kTrailerSize);
    }
    if (emitState.streamOk) emitState.streamOk = writeChunkedEnd(client);
  }
  if (!emitState.streamOk) client.stop();
  server_.setContentLength(CONTENT_LENGTH_NOT_SET);
}

void WebPortal::sendPagedHistory(const uint8_t mac[6]) {
  const String format = webArg(server_, "format");
  if (format == "bin-v2") {
    sendPagedHistoryBinary(mac);
    return;
  }
  uint32_t after=0,until=0,oldest=0,requestedCapacity=128;
  if(!readUnsignedArgument(server_,"after",after,0,UINT32_MAX,true)||
     !readUnsignedArgument(server_,"until",until,0,UINT32_MAX,true)||
     !readUnsignedArgument(server_,"oldest",oldest,0,UINT32_MAX,true)||
     !readUnsignedArgument(server_,"limit",requestedCapacity,1,512,true)){
    sendJsonResult(false,"Invalid history page");return;
  }
  auto* history=registry_->normalHistory();const auto info=history->info(mac);
  if(!info.available){sendJsonResult(false,"History storage is unavailable; existing files were preserved.");return;}
  if(!until)until=info.newest;
  if(!oldest)oldest=info.oldest;
  size_t capacity=requestedCapacity;
  const size_t fallbackCapacity = min(capacity, size_t(128));
  bool usedFallback = false;
  auto* points = static_cast<NormalHistoryPoint*>(
      allocatePsramOrGuardedInternal(capacity * sizeof(NormalHistoryPoint),
                                     fallbackCapacity * sizeof(NormalHistoryPoint),
                                     &usedFallback));
  if (usedFallback) capacity = fallbackCapacity;
  if(!points){sendJsonResult(false,"History memory is temporarily unavailable");return;}
  bool stale=false,error=false;const size_t count=history->read(mac,after,until,oldest,points,capacity,stale,error);
  if(stale||error){heap_caps_free(points);sendJsonResult(false,stale?"History changed while loading. Retry the selected window.":"History page failed CRC validation.");return;}
  char macText[18];
  formatMacText(mac, macText);
  JsonDocument header;
  header["mac"] = macText;
  header["paged"] = true;
  header["bucketSeconds"]=info.intervalSeconds;header["capacityPoints"]=info.capacityPoints;
  header["pointsTotal"]=info.points;header["durablePoints"]=info.durablePoints;header["pendingPoints"]=info.pendingPoints;
  header["until"]=until;header["oldest"]=oldest;header["nextAfter"]=count==capacity&&points[count-1].timestamp<until?points[count-1].timestamp:0;
  const bool compact = format == "array-v1";
  const uint32_t columns=compact?historyColumnMask(points,count):0;
  if(compact){header["format"]="array-v1";JsonArray fields=header["fields"].to<JsonArray>();
    for(size_t i=0;i<kHistoryColumnCount;++i)if(columns&(1UL<<i))fields.add(kHistoryColumns[i]);}
  std::optional<JsonDocument> row;
  if (!compact) row.emplace();
  sendPointPage(server_, header, count, [&](char* dst, size_t cap, size_t& used, size_t i) {
    if (compact) return appendCompactHistoryPoint(dst, cap, used, points[i], columns);
    row->clear();
    historyPointJson(*row, points[i]);
    if (row->overflowed()) return false;
    const size_t bytes = serializeJson(*row, dst + used, cap - used);
    if (!bytes || bytes >= cap - used) return false;
    used += bytes;
    return true;
  });
  heap_caps_free(points);
}

void WebPortal::saveDashboardLayout() {
  uint32_t columns = 0, comfortable = 0;
  if (!readUnsignedArgument(server_, "columns", columns, 0, 3) ||
      !readUnsignedArgument(server_, "comfortable", comfortable, 0, 1)) {
    sendJsonResult(false, "Invalid dashboard layout");
    return;
  }
  const String order = webArg(server_, "order"), hidden = webArg(server_, "hidden");
  if (order.length() > kMaxSensors * 18 || hidden.length() > kMaxSensors * 18) {
    sendJsonResult(false, "Too many dashboard sensors");
    return;
  }
  DashboardLayout layout{};
  layout.columns = columns;
  layout.comfortable = comfortable;
  const auto parse = [&](const String& text, bool hide) {
    std::string_view remaining(text.c_str(), text.length());
    while (!remaining.empty()) {
      const auto end = remaining.find(',');
      const auto token = remaining.substr(0, end);
      remaining.remove_prefix(end == remaining.npos ? remaining.size() : end + 1);
      if (token.empty()) continue;
      uint8_t mac[6];
      if (!webinput::parseMac(token, mac) || !registry_->provisioned(mac)) return false;
      size_t index = 0;
      while (index < layout.count && memcmp(layout.entries[index].mac, mac, sizeof(mac))) ++index;
      if (hide) {
        if (index == layout.count) return false;
        layout.entries[index].hidden = 1;
      } else {
        if (index < layout.count || layout.count == kMaxSensors) return false;
        memcpy(layout.entries[layout.count++].mac, mac, sizeof(mac));
      }
    }
    return true;
  };
  if (!parse(order, false) || !parse(hidden, true)) {
    sendJsonResult(false, "Dashboard sensor list is invalid or changed. Reload and try again.");
    return;
  }
  const bool saved = store_->saveDashboardLayout(layout);
  if (saved) {
    dashboardLayout_ = layout;
    dashboardLayoutLoaded_ = true;
  }
  sendJsonResult(saved, saved ? "Dashboard layout saved." : "Could not save dashboard layout.");
}

void WebPortal::sendJsonConfig() {
  JsonDocument document(psramJsonAllocator());
  document["storageAvailable"] = store_->storageAvailable();
  document["hostname"] = "w-charger";
  document["wifiSsid"] = config_->wifiSsid;
  document["wifiPasswordSet"] = config_->wifiPassword[0] != '\0';
  document["adminPasswordSet"] = authenticationEnabled();
  document["userApiKey"] = config_->thingSpeakUserApiKey;
  document["defaultSleepSeconds"] = config_->defaultSleepSeconds;
  document["fallbackChannel"] = config_->fallbackWifiChannel;
  document["apActive"] = wifi_->setupPortalActive();
  document["apSsid"] = wifi_->accessPointSsid();
  document["apIp"] = wifi_->accessPointIp();
  document["accessPointPassword"] = config_->accessPointPassword;
  document["csrfToken"] = csrfToken_;
  if (!dashboardLayoutLoaded_) {
    store_->loadDashboardLayout(dashboardLayout_);
    dashboardLayoutLoaded_ = true;
  }
  const auto& layout = dashboardLayout_;
  JsonObject dashboard=document["dashboard"].to<JsonObject>();
  dashboard["columns"]=layout.columns;dashboard["comfortable"]=bool(layout.comfortable);
  JsonArray order=dashboard["order"].to<JsonArray>();JsonArray hidden=dashboard["hidden"].to<JsonArray>();
  for (size_t i = 0; i < layout.count; ++i) {
    char macText[18];
    formatMacText(layout.entries[i].mac, macText);
    order.add(macText);
    if (layout.entries[i].hidden) hidden.add(macText);
  }
  JsonArray channels = document["thingSpeakChannels"].to<JsonArray>();
  for (size_t i = 0; i < kMaxThingSpeakChannels; ++i) {
    const auto& profile = config_->thingSpeakChannels[i];
    if (!profile.occupied) {
      continue;
    }
    JsonObject item = channels.add<JsonObject>();
    item["slot"] = i;
    item["name"] = static_cast<const char*>(profile.name);
    item["channelId"] = profile.channelId;
    item["readApiKey"] = static_cast<const char*>(profile.readApiKey);
    item["writeApiKey"] = static_cast<const char*>(profile.writeApiKey);
  }
  if (document.overflowed()) {
    sendNoCache(server_);
    server_.send(503, "application/json",
                 "{\"success\":false,\"message\":\"Configuration memory temporarily unavailable\"}");
    return;
  }
  sendNoCache(server_);
  sendStreamedJsonDocument(server_, document);
}

void WebPortal::sendWifiScan() {
  if (webArg(server_, "refresh") == "1") {
    wifi_->requestNetworkScan();
  }
  size_t count;
  const WifiNetwork* networks = wifi_->cachedNetworks(count);
  JsonDocument document(psramJsonAllocator());
  document["scanning"] = wifi_->networkScanInProgress();
  JsonArray items = document["networks"].to<JsonArray>();
  for (size_t i = 0; i < count; ++i) {
    JsonObject item = items.add<JsonObject>();
    item["ssid"] = networks[i].ssid;
    item["rssi"] = networks[i].rssi;
    item["channel"] = networks[i].channel;
    item["secure"] = networks[i].secure;
  }
  if (document.overflowed()) {
    sendNoCache(server_);
    server_.send(503, "application/json",
                 "{\"success\":false,\"message\":\"Configuration memory temporarily unavailable\"}");
    return;
  }
  sendNoCache(server_);
  sendStreamedJsonDocument(server_, document);
}

static bool validField(const String& value, size_t minimum, size_t maximum) {
  return value.c_str() && webinput::validText({value.c_str(), value.length()}, minimum, maximum);
}

static bool validNetworkFields(const String& ssid, const String& password, const String& key) {
  return validField(ssid, 1, 32) && validField(password, 0, 64) && validField(key, 0, 40);
}

void WebPortal::saveSetup() {
  if (config_->wifiSsid[0] != '\0') {
    sendJsonResult(false,
                   "The station is already configured. Use Settings.");
    return;
  }
  uint32_t defaultSleep = 0;
  if (!readUnsignedArgument(server_, "defaultSleep", defaultSleep,
                            kMinSleepSeconds, kMaxSleepSeconds)) {
    sendJsonResult(false, "Invalid measurement interval"); return;
  }
  const String adminPassword = webArg(server_, "adminPassword");
  const String confirmAdminPassword = webArg(server_, "confirmAdminPassword");
  if ((!adminPassword.isEmpty() &&
       !validField(adminPassword, 8, 64)) ||
      adminPassword != confirmAdminPassword) {
    sendJsonResult(false,
                   "The website passwords must match and contain 8 to 64 characters.");
    return;
  }
  const String ssid = webArg(server_, "ssid");
  const String password = webArg(server_, "wifiPassword");
  const String userApiKey = webArg(server_, "userApiKey");
  if (!validNetworkFields(ssid, password, userApiKey)) {
    sendJsonResult(false, "Check Wi-Fi and the measurement interval.");
    return;
  }

  auto previousConfig = cloneStationConfig(*config_);
  if (!previousConfig) {
    sendJsonResult(false, "Configuration memory temporarily unavailable.");
    return;
  }
  copyText(config_->hostname, "w-charger");
  copyText(config_->wifiSsid, ssid);
  copyText(config_->wifiPassword, password);
  copyText(config_->thingSpeakUserApiKey, userApiKey);
  config_->defaultSleepSeconds = defaultSleep;
  // Keep the setup portal alive through this reboot.  WifiService clears it
  // and persists completion only after the home WLAN really connects.
  config_->setupPortalRequired = true;
  const bool saved = setAdminPassword(adminPassword) && store_->saveStationConfig(*config_);
  if (!saved) {
    *config_ = *previousConfig;
  }
  sendJsonResult(saved,
                 saved ? "Setup saved. W-Charger is restarting."
                       : "Setup could not be saved.",
                 saved);
}

void WebPortal::saveSetupSensor() {
  uint8_t mac[6];
  SetupSensor setup;
  uint32_t sleepSeconds = 0, sensorTypeValue = 0;
  if (!readUnsignedArgument(server_, "sleepSeconds", sleepSeconds,
                            kMinSleepSeconds, kMaxSleepSeconds) ||
      !readUnsignedArgument(server_, "sensorType", sensorTypeValue, 0, 255)) {
    sendJsonResult(false, "Invalid sensor type or interval"); return;
  }
  const auto sensorType =
      static_cast<lil::protocol::EnvironmentalSensorType>(sensorTypeValue);
  const bool validSensorType = lil::protocol::isValidSensorType(sensorType);
  if (!wifi_->setupPortalActive() ||
      !SensorRegistry::parseMac(webArg(server_, "mac"), mac) ||
      !registry_->unprovisionedSensor(mac, setup)) {
    sendJsonResult(false,
                   "The sensor could not be configured. Check the selection and connection.");
    return;
  }
  const auto effectiveType = sensorType == lil::protocol::EnvironmentalSensorType::kAutoDetect
                                 ? setup.reported : sensorType;
  const bool bme680 = lil::protocol::isBoschGasSensor(effectiveType);
  const String name = webArg(server_, "name");
  if (name.isEmpty() || name.length() > 24 || !validSensorType ||
      (bme680 && sleepSeconds % 300 != 0)) {
    sendJsonResult(false,
                   "Sensor name, sensor type or interval is invalid.");
    return;
  }

  ThingSpeakFieldMapping fields{};
  if (bme680) {
    fields.iaq = 4;
    fields.gasResistance = 5;
    fields.battery = 6;
  } else if (effectiveType == lil::protocol::EnvironmentalSensorType::kBme280) {
    fields.battery = 4;
  } else if (effectiveType == lil::protocol::EnvironmentalSensorType::kBmp280) {
    fields.humidity = 0;
    fields.battery = 4;
  }
  const bool saved = registry_->updateConfig(
      mac, name, sleepSeconds, 0, String(), false, fields, 0xFF, sensorType,
      setup.temperatureOffsetC, setup.batteryCalibrationFactor);
  sendJsonResult(saved,
                 saved ? "Sensor added. Cloud settings and calibration can be completed later in the dashboard."
                       : "Sensor could not be saved.");
}

void WebPortal::saveStation() {
  const String ssid = webArg(server_, "ssid");
  const String wifiPassword = webArg(server_, "wifiPassword");
  const String apPassword = webArg(server_, "apPassword");
  const String userApiKey = webArg(server_, "userApiKey");
  const String newAdminPassword = webArg(server_, "newAdminPassword");
  const String confirmAdminPassword = webArg(server_, "confirmAdminPassword");
  const bool removeAdminPassword = webHasArg(server_, "removeAdminPassword");
  uint32_t defaultSleep = 0, fallbackChannelValue = 0;
  if (!readUnsignedArgument(server_, "defaultSleep", defaultSleep,
                            kMinSleepSeconds, kMaxSleepSeconds) ||
      !readUnsignedArgument(server_, "fallbackChannel", fallbackChannelValue, 1, 13)) {
    sendJsonResult(false, "Invalid station interval or radio channel"); return;
  }
  if (!validNetworkFields(ssid, wifiPassword, userApiKey) ||
      (!apPassword.isEmpty() && !validField(apPassword, 8, 63)) ||
      (!newAdminPassword.isEmpty() && !validField(newAdminPassword, 8, 64)) ||
      newAdminPassword != confirmAdminPassword ||
      (removeAdminPassword && !newAdminPassword.isEmpty())) {
    sendJsonResult(false, "Invalid station configuration");
    return;
  }
  auto previousConfig = cloneStationConfig(*config_);
  if (!previousConfig) {
    sendJsonResult(false, "Configuration memory temporarily unavailable.");
    return;
  }
  const bool ssidChanged = ssid != previousConfig->wifiSsid;
  const uint8_t fallbackChannel = static_cast<uint8_t>(fallbackChannelValue);

  copyText(config_->hostname, "w-charger");
  copyText(config_->wifiSsid, ssid);
  if (!wifiPassword.isEmpty() || ssidChanged) {
    copyText(config_->wifiPassword, wifiPassword);
  }
  if (!apPassword.isEmpty()) {
    copyText(config_->accessPointPassword, apPassword);
  }
  copyText(config_->thingSpeakUserApiKey, userApiKey);
  if (removeAdminPassword) config_->adminPassword[0] = '\0';
  config_->defaultSleepSeconds = defaultSleep;
  config_->fallbackWifiChannel = fallbackChannel;
  const bool saved = (removeAdminPassword || newAdminPassword.isEmpty() ||
                      setAdminPassword(newAdminPassword)) && store_->saveStationConfig(*config_);
  const bool authenticationChanged =
      saved && strcmp(previousConfig->adminPassword, config_->adminPassword) != 0;
  if (!saved) {
    *config_ = *previousConfig;
  }
  const bool restartRequested = webArg(server_, "restartNow") == "1";
  const bool restartRequired =
      saved && (ssidChanged || !wifiPassword.isEmpty() ||
                (!apPassword.isEmpty() && apPassword != previousConfig->accessPointPassword) ||
                defaultSleep != previousConfig->defaultSleepSeconds ||
                fallbackChannel != previousConfig->fallbackWifiChannel || restartRequested);
  if (authenticationChanged) {
    clearAuthSessions();
    refreshCsrfToken();
    expireSessionCookie(server_);
  }
  sendJsonResult(saved,
                 saved ? (restartRequired
                              ? "Network or measurement settings saved. W-Charger is restarting."
                              : "Settings saved and applied.")
                       : "Save failed",
                 restartRequired, authenticationChanged);
}

void WebPortal::saveSensor() {
  uint8_t mac[6];
  uint32_t sleepSeconds = 0, channelId = 0, sensorTypeValue = 0;
  if (!readUnsignedArgument(server_, "sleepSeconds", sleepSeconds,
                            kMinSleepSeconds, kMaxSleepSeconds) ||
      !readUnsignedArgument(server_, "channelId", channelId, 0, UINT32_MAX, true) ||
      !readUnsignedArgument(server_, "sensorType", sensorTypeValue, 0, 255)) {
    sendJsonResult(false, "Invalid sensor configuration"); return;
  }
  String writeKey = webArg(server_, "writeKey");
  uint8_t profileSlot = 0xFF;
  const String slot = webArg(server_, "profileSlot");
  if (slot != "-1" && (!slot.isEmpty() || webHasArg(server_, "profileSlot"))) {
    uint32_t parsedSlot = 0;
    if (!webinput::unsignedDecimal({slot.c_str(), slot.length()}, parsedSlot, 0,
                                    kMaxThingSpeakChannels - 1) ||
        !config_->thingSpeakChannels[parsedSlot].occupied) {
      sendJsonResult(false, "Invalid channel profile"); return;
    }
    const auto& profile = config_->thingSpeakChannels[parsedSlot];
    profileSlot = static_cast<uint8_t>(parsedSlot);
    channelId = profile.channelId;
    writeKey = profile.writeApiKey;
  }
  const bool uploadEnabled = webHasArg(server_, "uploadEnabled");
  ThingSpeakFieldMapping fields{};
  if (!readFieldArgument(server_, "temperatureField", fields.temperature) ||
      !readFieldArgument(server_, "humidityField", fields.humidity) ||
      !readFieldArgument(server_, "pressureField", fields.pressure) ||
      !readFieldArgument(server_, "iaqField", fields.iaq) ||
      !readFieldArgument(server_, "batteryField", fields.battery) ||
      !readFieldArgument(server_, "gasResistanceField", fields.gasResistance)) {
    sendJsonResult(false, "ThingSpeak fields must be integers from 0 to 8"); return;
  }
  const auto sensorType =
      static_cast<lil::protocol::EnvironmentalSensorType>(sensorTypeValue);
  const bool validSensorType = lil::protocol::isValidSensorType(sensorType);
  SensorSettingsSnapshot existing;
  const String name = webArg(server_, "name");
  if (!validSensorType || !validField(name, 1, 24) || !validField(writeKey, 0, 32) ||
      !SensorRegistry::parseMac(webArg(server_, "mac"), mac) ||
      !registry_->settingsSnapshot(mac, existing)) {
    sendJsonResult(false, "Invalid sensor configuration");
    return;
  }
  float temperatureOffsetC = existing.temperatureOffsetC;
  if (webHasArg(server_, "temperatureOffsetC")) {
    const String offset = webArg(server_, "temperatureOffsetC");
    if (!webinput::finiteDecimal(offset.c_str(), offset.length(), temperatureOffsetC, -10.0F, 10.0F)) {
      sendJsonResult(false, "Invalid temperature offset");
      return;
    }
  }
  const bool bme680Effective =
      lil::protocol::isBoschGasSensor(sensorType) ||
      (sensorType == lil::protocol::EnvironmentalSensorType::kAutoDetect &&
       lil::protocol::isBoschGasSensor(existing.reported));
  if (bme680Effective && sleepSeconds % 300 != 0) {
    sendJsonResult(
        false,
        "A detected BME680/BME688 requires a five-minute interval or a multiple of five minutes.");
    return;
  }
  float batteryCalibrationFactor = existing.batteryCalibrationFactor;
  if (webHasArg(server_, "resetBatteryCalibration")) {
    batteryCalibrationFactor = 1.0F;
  } else {
    const String batteryReference = webArg(server_, "batteryReferenceVoltage");
    if (!batteryReference.isEmpty()) {
      float referenceVoltage = 0.0F;
      const uint16_t measuredMillivolts =
          existing.batteryMillivolts;
      if (!webinput::finiteDecimal(batteryReference.c_str(), batteryReference.length(),
                                   referenceVoltage, 2.0F, 5.0F) ||
          !existing.batteryValid || measuredMillivolts < 2000) {
        sendJsonResult(
            false,
            "Battery calibration failed. Check the reference voltage and latest measurement.");
        return;
      }
      if (existing.appliedRevision != existing.revision) {
        sendJsonResult(
            false,
            "Wait for the sensor to apply its previous settings before calibrating the battery.");
        return;
      }
      batteryCalibrationFactor *=
          referenceVoltage * 1000.0F / measuredMillivolts;
      if (!(batteryCalibrationFactor >= 0.7F && batteryCalibrationFactor <= 1.3F)) {
        sendJsonResult(
            false,
            "The calculated correction factor is implausible. Check the PCB version, voltage divider and multimeter value.");
        return;
      }
    }
  }
  if (!validThingSpeakFields(fields, uploadEnabled)) {
    sendJsonResult(
        false,
        "Do not assign ThingSpeak fields 1-8 more than once. At least "
        "one measurement must be enabled.");
    return;
  }
  const bool storedKeyUsable = profileSlot == 0xFF &&
                               channelId == existing.thingSpeakChannelId &&
                               existing.thingSpeakWriteKey[0] != '\0';
  if (writeKey.isEmpty() && storedKeyUsable) {
    writeKey = existing.thingSpeakWriteKey;
  }
  if (uploadEnabled &&
      (channelId == 0 || writeKey.isEmpty())) {
    sendJsonResult(false,
                   "Cloud upload requires a Channel ID and Write API Key.");
    return;
  }
  const bool saved = registry_->updateConfig(
      mac, name, sleepSeconds, channelId, writeKey,
      uploadEnabled, fields, profileSlot, sensorType, temperatureOffsetC,
      batteryCalibrationFactor);
  sendJsonResult(saved,
                 saved ? "Sensor settings will be sent at the next check-in."
                       : "Sensor not found");
}

void WebPortal::saveChannelProfile() {
  const bool explicitSlot = webHasArg(server_, "slot");
  uint32_t requestedSlot = 0;
  if (explicitSlot &&
      !readUnsignedArgument(server_, "slot", requestedSlot, 0, kMaxThingSpeakChannels - 1)) {
    sendJsonResult(false, "Invalid channel profile"); return;
  }
  const int slot = explicitSlot ? static_cast<int>(requestedSlot) : freeChannelSlot(*config_);
  const String name = webArg(server_, "name");
  uint32_t channelId = 0;
  if (!readUnsignedArgument(server_, "channelId", channelId, 1)) {
    sendJsonResult(false, "Invalid Channel ID"); return;
  }
  const String readApiKey = webArg(server_, "readApiKey");
  const String writeApiKey = webArg(server_, "writeApiKey");
  if (slot < 0 || name.length() > 24 ||
      readApiKey.length() > 32 || writeApiKey.length() > 32) {
    sendJsonResult(false,
                   slot < 0 ? "A maximum of six channels is supported."
                            : "Check the Channel ID and API keys.");
    return;
  }
  for (size_t i = 0; i < kMaxThingSpeakChannels; ++i) {
    if (static_cast<int>(i) != slot && config_->thingSpeakChannels[i].occupied &&
        config_->thingSpeakChannels[i].channelId == channelId) {
      sendJsonResult(false, "This Channel ID is already saved in another local profile.");
      return;
    }
  }
  std::unique_ptr<ChannelBackup> backup(new (std::nothrow) ChannelBackup(*config_, slot));
  if (!backup) {
    sendJsonResult(false, "Configuration memory temporarily unavailable.");
    return;
  }
  auto& profile = config_->thingSpeakChannels[slot];
  profile = ThingSpeakChannelProfile{};
  profile.occupied = true;
  if (name.isEmpty())
    snprintf(profile.name, sizeof(profile.name), "Channel %lu", static_cast<unsigned long>(channelId));
  else
    copyText(profile.name, name);
  profile.channelId = channelId;
  copyText(profile.readApiKey, readApiKey);
  copyText(profile.writeApiKey, writeApiKey);
  if (!slot) syncDefaultChannel(*config_);
  const bool stationSaved = store_->saveStationConfig(*config_);
  const bool saved = stationSaved && registry_->syncThingSpeakProfile(slot, profile);
  if (!saved) {
    backup->restore(*config_, slot);
    if (stationSaved) store_->saveStationConfig(*config_);
  }
  sendJsonResult(saved, saved ? "ThingSpeak channel saved."
                               : "Channel could not be saved.");
}

void WebPortal::deleteChannelProfile() {
  uint32_t slot = 0;
  if (!readUnsignedArgument(server_, "slot", slot, 0, kMaxThingSpeakChannels - 1) ||
      !config_->thingSpeakChannels[slot].occupied) {
    sendJsonResult(false, "Channel not found.");
    return;
  }
  std::unique_ptr<ChannelBackup> backup(new (std::nothrow) ChannelBackup(*config_, slot));
  if (!backup) {
    sendJsonResult(false, "Configuration memory temporarily unavailable.");
    return;
  }
  clearChannelProfile(*config_, slot);
  const bool stationSaved = store_->saveStationConfig(*config_);
  const bool saved = stationSaved && registry_->removeThingSpeakProfile(slot);
  if (!saved) {
    backup->restore(*config_, slot);
    if (stationSaved) store_->saveStationConfig(*config_);
  }
  sendJsonResult(saved, saved ? "ThingSpeak channel removed."
                               : "Channel could not be removed.");
}

void WebPortal::createThingSpeakChannel() {
  uint8_t mac[6];
  SensorConfig sensor{};
  if (!SensorRegistry::parseMac(webArg(server_, "mac"), mac) ||
      !registry_->findConfig(mac, sensor)) {
    sendJsonResult(false, "Sensor not found");
    return;
  }
  const String requestedName = webArg(server_, "name");
  if (requestedName.length() > 24) {
    sendJsonResult(false, "The sensor name is too long.");
    return;
  }
  if (freeChannelSlot(*config_) < 0) {
    sendJsonResult(false, "A maximum of six channels is supported.");
    return;
  }
  ThingSpeakAccountJob::Request request;
  request.operation = ThingSpeakAccountJob::Operation::QuickCreate;
  copyText(request.name, requestedName.isEmpty() ? sensor.name : requestedName.c_str());
  runThingSpeakMutation(std::move(request));
}

uint32_t WebPortal::queueChannelList(const char* owner) {
  ThingSpeakAccountJob::Request request;
  memcpy(request.account, config_->thingSpeakUserApiKey, sizeof(request.account));
  return thingSpeak_->startAccountJob(std::move(request), owner);
}

void WebPortal::listThingSpeakChannels() {
  const bool asynchronous = webHasArg(server_, "ticket");
  uint32_t ticket = 0;
  if (asynchronous && !readUnsignedArgument(server_, "ticket", ticket, 1)) {
    sendJsonResult(false, "Invalid channel list ticket.");
    return;
  }
  char owner[33];
  if (!thingSpeakJobOwner(owner)) return;
  if (!asynchronous) {
    // Legacy callers wait here, but TLS stays on the worker.
    ticket = queueChannelList(owner);
    if (!ticket) {
      sendJsonResult(false, config_->thingSpeakUserApiKey[0] == '\0'
                         ? "Save the ThingSpeak User API Key first."
                         : "ThingSpeak account worker is busy or unavailable. Try again shortly.");
      return;
    }
  }
  const uint32_t startedMs = asynchronous ? 0 : millis();
  ThingSpeakApiResult result;
  for (;;) {
    const auto poll = thingSpeak_->collectAccountJob(ticket, config_->thingSpeakUserApiKey,
                                                    owner, result);
    if (poll == ThingSpeakAccountJob::Poll::Ready) {
      sendThingSpeakChannels(result);
      return;
    }
    if (asynchronous) {
      if (poll == ThingSpeakAccountJob::Poll::Pending) {
        sendNoCache(server_);
        server_.send(202, "application/json", "{\"success\":true,\"pending\":true}");
      } else {
        sendJsonResult(false, "Channel list request is no longer available. Load channels again.");
      }
      return;
    }
    if (poll == ThingSpeakAccountJob::Poll::Missing || uint32_t(millis() - startedMs) >= 16000UL) {
      sendJsonResult(false, "ThingSpeak channel list timed out. Try again shortly.");
      return;
    }
#ifdef ESP_PLATFORM
    (void)esp_task_wdt_reset();
#endif
    delay(20);
  }
}

void WebPortal::startThingSpeakChannelList() {
  char owner[33];
  if (thingSpeakJobOwner(owner)) sendThingSpeakTicket(queueChannelList(owner));
}

bool WebPortal::thingSpeakJobOwner(char (&owner)[33]) {
  if (!authenticationEnabled()) {
    owner[0] = '\0';
    return true;
  }
  const int index = findActiveSessionIndex(false);
  if (index >= 0) {
    const auto& token = authSessions_[index].token;
    static_assert(sizeof(token) == sizeof(owner));
    if (strnlen(token, sizeof(token)) == 32) {
      memcpy(owner, token, sizeof(owner));
      return true;
    }
  }
  sendJsonResult(false, "ThingSpeak session is unavailable.");
  return false;
}

void WebPortal::sendThingSpeakTicket(uint32_t ticket) {
  if (!ticket) {
    sendJsonResult(false, config_->thingSpeakUserApiKey[0] == '\0' ? "Save the ThingSpeak User API Key first." :
                   "ThingSpeak account worker is busy or unavailable. Try again shortly.");
    return;
  }
  sendNoCache(server_);
  char body[40];
  size_t len = 0;
  if (!appendLit(body, sizeof(body), len, "{\"success\":true,\"ticket\":") ||
      !appendU32(body, sizeof(body), len, ticket) || !appendRawChar(body, sizeof(body), len, '}')) {
    server_.send(500, "application/json", "{\"success\":false}");
    return;
  }
  body[len] = '\0';
  server_.send(202, "application/json", body);
}

void WebPortal::runThingSpeakMutation(ThingSpeakAccountJob::Request&& request) {
  if (restartPending_) {
    sendJsonResult(false, "The station is restarting. Try again when it is available.");
    return;
  }
  const bool asynchronous = webHasArg(server_, "requestId");
  if (asynchronous) {
    if (!readUnsignedArgument(server_, "requestId", request.nonce, 1)) {
      sendJsonResult(false, "Invalid ThingSpeak request identifier.");
      return;
    }
  } else if (thingSpeak_->mutationPending()) {
    sendJsonResult(false, "Another ThingSpeak change is in progress. Try again shortly.");
    return;
  }
  // Keep TLS on the worker for both asynchronous and legacy requests.
  char owner[33];
  if (!thingSpeakJobOwner(owner)) return;
  if (!asynchronous) {
    request.nonce = millis();
    if (!request.nonce) request.nonce = 1;
  }
  request.configResetGeneration = configResetGeneration_;
  memcpy(request.account, config_->thingSpeakUserApiKey, sizeof(request.account));
  const uint32_t ticket = thingSpeak_->startAccountJob(std::move(request), owner);
  if (asynchronous) {
    sendThingSpeakTicket(ticket);
    return;
  }
  if (!ticket) {
    sendJsonResult(false, config_->thingSpeakUserApiKey[0] == '\0'
                       ? "Save the ThingSpeak User API Key first."
                       : "ThingSpeak account worker is busy or unavailable. Try again shortly.");
    return;
  }
  const uint32_t startedMs = millis();
  ThingSpeakMutationResult result;
  for (;;) {
    finishThingSpeakMutation();
    const auto poll = thingSpeak_->collectAccountJob(
        ticket, config_->thingSpeakUserApiKey, owner, result);
    if (poll == ThingSpeakAccountJob::Poll::Ready) {
      sendThingSpeakMutation(result);
      return;
    }
    if (poll == ThingSpeakAccountJob::Poll::Missing ||
        uint32_t(millis() - startedMs) >= 16000UL) {
      sendThingSpeakMutation({false, "ThingSpeak operation timed out. Reload account channels before retrying."});
      return;
    }
#ifdef ESP_PLATFORM
    (void)esp_task_wdt_reset();
#endif
    delay(20);
  }
}

void WebPortal::finishThingSpeakMutation() {
  if (!thingSpeak_->mutationReady()) return;
  ThingSpeakAccountJob::Request request;
  ThingSpeakApiResult result;
  if (thingSpeak_->takeMutation(request, result))
    thingSpeak_->finishMutation(applyThingSpeakMutation(request, result));
}

void WebPortal::pollThingSpeakMutation() {
  uint32_t ticket = 0;
  if (!readUnsignedArgument(server_, "ticket", ticket, 1)) {
    sendJsonResult(false, "Invalid ThingSpeak operation ticket.");
    return;
  }
  char owner[33];
  if (!thingSpeakJobOwner(owner)) return;
  ThingSpeakMutationResult result;
  switch (thingSpeak_->collectAccountJob(ticket, config_->thingSpeakUserApiKey,
                                         owner, result)) {
    case ThingSpeakAccountJob::Poll::Pending:
      sendNoCache(server_);
      server_.send(202, "application/json", "{\"success\":true,\"pending\":true}");
      return;
    case ThingSpeakAccountJob::Poll::Missing:
      result.message = "ThingSpeak operation is no longer available. Reload account channels before retrying.";
      sendThingSpeakMutation(result, true);
      return;
    case ThingSpeakAccountJob::Poll::Ready:
      sendThingSpeakMutation(result, true);
      return;
  }
}

void WebPortal::sendThingSpeakMutation(const ThingSpeakMutationResult& result, bool polled) {
  JsonDocument document;
  document["success"] = result.success;
  document["message"] = result.message;
  document["restart"] = false;
  document["authenticationChanged"] = false;
  if (result.channelId) {
    document["channelId"] = result.channelId;
    document["slot"] = result.slot;
  }
  sendResultDocument(server_, document, result.success || polled ? 200 : 400);
}

ThingSpeakMutationResult WebPortal::applyThingSpeakMutation(const ThingSpeakAccountJob::Request& request,
                                                             const ThingSpeakApiResult& result) {
  if (!result.success) return {false, result.error};
  if (request.configResetGeneration != configResetGeneration_)
    return {false, "The cloud request succeeded, but the station reset its settings before local completion."};
  if (strcmp(request.account, config_->thingSpeakUserApiKey))
    return {false, "The cloud request succeeded for the previous account. Local profiles were not changed."};
  using Operation = ThingSpeakAccountJob::Operation;
  switch (request.operation) {
    case Operation::QuickCreate:
    case Operation::Create:
      return importThingSpeakChannel(request, result);
    case Operation::Update:
      return applyThingSpeakUpdate(request, result);
    case Operation::Clear:
      return {true, "All channel measurements were cleared."};
    case Operation::Delete:
      return applyThingSpeakDelete(request.channelId);
    case Operation::List:
      return {false, "Invalid ThingSpeak mutation."};
  }
  return {};
}

void WebPortal::sendThingSpeakChannels(const ThingSpeakApiResult& result) {
  if (!result.success) {
    sendJsonResult(false, result.error.c_str());
    return;
  }

  JsonDocument remote(psramJsonAllocator());
  if (deserializeJson(remote, result.response) ||
      !remote.is<JsonArray>()) {
    sendJsonResult(false, "ThingSpeak returned an invalid channel list.");
    return;
  }

  JsonDocument document(psramJsonAllocator());
  document["success"] = true;
  document["message"] = "ThingSpeak channels loaded.";
  JsonArray channels = document["channels"].to<JsonArray>();
  for (JsonObjectConst source : remote.as<JsonArrayConst>()) {
    const uint32_t channelId = source["id"] | 0U;
    if (channelId == 0) {
      continue;
    }
    String readKey;
    String writeKey;
    extractApiKeys(source, readKey, writeKey);
    int localSlot = -1;
    for (size_t slot = 0; slot < kMaxThingSpeakChannels; ++slot) {
      if (config_->thingSpeakChannels[slot].occupied &&
          config_->thingSpeakChannels[slot].channelId == channelId) {
        localSlot = static_cast<int>(slot);
        if (readKey.isEmpty()) {
          readKey = config_->thingSpeakChannels[slot].readApiKey;
        }
        if (writeKey.isEmpty()) {
          writeKey = config_->thingSpeakChannels[slot].writeApiKey;
        }
        break;
      }
    }
    JsonObject item = channels.add<JsonObject>();
    item["id"] = channelId;
    item["name"] = source["name"] | "Unnamed channel";
    for (const char* key : {"description", "metadata", "url", "latitude", "longitude", "elevation"})
      item[key] = source[key] | "";
    item["tags"] = tagsAsText(source["tags"]);
    item["publicFlag"] = source["public_flag"] | false;
    item["lastEntryId"] = source["last_entry_id"] | 0U;
    item["createdAt"] = source["created_at"] | "";
    item["updatedAt"] = source["updated_at"] | "";
    item["readApiKey"] = readKey;
    item["writeApiKey"] = writeKey;
    item["localSlot"] = localSlot;
    char digits[11], url[64];
    size_t digitCount = 0;
    if (!appendU32(digits, sizeof(digits), digitCount, channelId)) {
      sendJsonResult(false, "Invalid ThingSpeak channel ID.");
      return;
    }
    struct Link { const char* key; const char* prefix; const char* suffix; };
    static constexpr Link links[] = {
        {"channelUrl", "https://thingspeak.com/channels/", ""},
        {"privateUrl", "https://thingspeak.com/channels/", "/private_show"},
        {"feedUrl", "https://api.thingspeak.com/channels/", "/feeds.json"}};
    for (const auto& link : links) {
      size_t length = 0;
      if (!appendRawStr(url, sizeof(url), length, link.prefix) ||
          !appendRawBytes(url, sizeof(url), length, digits, digitCount) ||
          !appendRawStr(url, sizeof(url), length, link.suffix)) {
        sendJsonResult(false, "Invalid ThingSpeak channel URL.");
        return;
      }
      item[link.key] = JsonString(url, length);
    }
    JsonArray fields = item["fields"].to<JsonArray>();
    char key[] = "field1";
    for (; key[5] <= '8'; ++key[5]) fields.add(source[key] | "");
    if (document.overflowed()) break;
  }
  // Free the parsed upstream response before serializing the station response.
  remote.clear();
  if (document.overflowed()) {
    sendJsonResult(false, "Not enough memory to format ThingSpeak channels.");
    return;
  }
  sendNoCache(server_);
  sendStreamedJsonDocument(server_, document);
}

void WebPortal::submitChannelSettings(uint32_t channelId) {
  const String name = webArg(server_, "name");
  ThingSpeakAccountJob::Request request;
  const auto form = managedChannelSettings(server_, name, request.settings);
  if (form == ChannelForm::Invalid) {
    sendJsonResult(false, channelId ? "Check the Channel ID, name and fields."
                                    : "Check the name and channel fields.");
    return;
  }
  request.operation = channelId ? ThingSpeakAccountJob::Operation::Update
                                : ThingSpeakAccountJob::Operation::Create;
  request.channelId = channelId;
  copyText(request.name, name);
  if (form == ChannelForm::NoMemory) {
    sendJsonResult(false, "Insufficient memory for channel settings.");
    return;
  }
  runThingSpeakMutation(std::move(request));
}

void WebPortal::createManagedThingSpeakChannel() {
  submitChannelSettings(0);
}

ThingSpeakMutationResult WebPortal::importThingSpeakChannel(const ThingSpeakAccountJob::Request& request,
                                                             const ThingSpeakApiResult& result) {
  JsonDocument remote(psramJsonAllocator());
  if (deserializeJson(remote, result.response)) {
    return {false, "Channel created, but the response was invalid. Reload account channels before retrying."};
  }
  const uint32_t channelId = remote["id"] | 0U;
  if (!channelId) return {false, "The cloud response contained no Channel ID. Reload account channels before retrying."};
  String readKey;
  String writeKey;
  extractApiKeys(remote.as<JsonObjectConst>(), readKey, writeKey);
  const bool quick = request.operation == ThingSpeakAccountJob::Operation::QuickCreate;
  if (quick && writeKey.isEmpty())
    return {false, "Channel created without a Write API Key in the response. Reload account channels before retrying.", channelId};
  const int localSlot = freeChannelSlot(*config_);
  if (localSlot >= 0) {
    std::unique_ptr<ChannelBackup> previousConfig(new (std::nothrow) ChannelBackup(*config_, localSlot));
    if (!previousConfig) {
      return {false, "Configuration memory temporarily unavailable.", channelId};
    }
    auto& profile = config_->thingSpeakChannels[localSlot];
    profile.occupied = true;
    memcpy(profile.name, request.name, sizeof(profile.name));
    profile.channelId = channelId;
    copyText(profile.readApiKey, readKey);
    copyText(profile.writeApiKey, writeKey);
    if (!localSlot) syncDefaultChannel(*config_);
    if (!store_->saveStationConfig(*config_)) {
      previousConfig->restore(*config_, localSlot);
      return {false, "ThingSpeak channel " + String(channelId) +
                     " was created, but its local profile could not be saved. Reload account channels before retrying.",
              channelId};
    }
  }
  if (localSlot < 0) return {!quick, "ThingSpeak channel created. The local profile list is full.", channelId};
  if (quick) return {true, "ThingSpeak channel " + String(channelId) + " was created. Assign its fields next.", channelId, localSlot};
  return {true, "ThingSpeak channel created and imported locally.", channelId, localSlot};
}

void WebPortal::updateManagedThingSpeakChannel() {
  uint32_t channelId = 0;
  if (!readUnsignedArgument(server_, "channelId", channelId, 1)) {
    sendJsonResult(false, "Invalid Channel ID"); return;
  }
  submitChannelSettings(channelId);
}

ThingSpeakMutationResult WebPortal::applyThingSpeakUpdate(const ThingSpeakAccountJob::Request& request,
                                                           const ThingSpeakApiResult& result) {
  bool changed[kMaxThingSpeakChannels]{};
  bool localChanged = false;
  for (size_t slot = 0; slot < kMaxThingSpeakChannels; ++slot) {
    const auto& profile = config_->thingSpeakChannels[slot];
    changed[slot] = profile.occupied && profile.channelId == request.channelId;
    localChanged |= changed[slot];
  }
  if (!localChanged) return {true, "ThingSpeak channel updated."};

  String readKey;
  String writeKey;
  {
    JsonDocument remote(psramJsonAllocator());
    if (!deserializeJson(remote, result.response)) {
      extractApiKeys(remote.as<JsonObjectConst>(), readKey, writeKey);
    }
  }
  auto previousConfig = cloneStationConfig(*config_);
  if (!previousConfig) {
    return {false, "Configuration memory temporarily unavailable."};
  }
  for (size_t slot = 0; slot < kMaxThingSpeakChannels; ++slot) {
    if (!changed[slot]) continue;
    auto& profile = config_->thingSpeakChannels[slot];
    memcpy(profile.name, request.name, sizeof(profile.name));
    if (!readKey.isEmpty()) copyText(profile.readApiKey, readKey);
    if (!writeKey.isEmpty()) copyText(profile.writeApiKey, writeKey);
    if (!slot) syncDefaultChannel(*config_);
  }
  // Save the station profile before applying it to live sensor assignments.
  // A successful cloud mutation remains successful even if this local save
  // fails; only local state can be restored here.
  const bool stationSaved = store_->saveStationConfig(*config_);
  bool localSaved = stationSaved;
  if (stationSaved) {
    for (size_t slot = 0; slot < kMaxThingSpeakChannels; ++slot) if (changed[slot]) {
      localSaved = registry_->syncThingSpeakProfile(slot, config_->thingSpeakChannels[slot]) && localSaved;
    }
  }
  if (!localSaved) {
    *config_ = *previousConfig;
    if (stationSaved) {
      // Rollback is best effort when NVS remains unavailable. Registry helpers
      // also retain pending persistence so restored assignments can retry.
      store_->saveStationConfig(*previousConfig);
      for (size_t slot = 0; slot < kMaxThingSpeakChannels; ++slot) if (changed[slot])
        registry_->syncThingSpeakProfile(slot, previousConfig->thingSpeakChannels[slot]);
    }
  }
  return {localSaved, localSaved ? "ThingSpeak channel updated."
                                : "Cloud updated, but the local assignment could not be saved."};
}

void WebPortal::runChannelAction(ThingSpeakAccountJob::Operation operation) {
  uint32_t channelId;
  if (!readUnsignedArgument(server_, "channelId", channelId, 1)) {
    sendJsonResult(false, "Invalid Channel ID");
    return;
  }
  ThingSpeakAccountJob::Request request;
  request.operation = operation;
  request.channelId = channelId;
  runThingSpeakMutation(std::move(request));
}

void WebPortal::clearManagedThingSpeakChannel() {
  runChannelAction(ThingSpeakAccountJob::Operation::Clear);
}

void WebPortal::deleteManagedThingSpeakChannel() {
  runChannelAction(ThingSpeakAccountJob::Operation::Delete);
}

ThingSpeakMutationResult WebPortal::applyThingSpeakDelete(uint32_t channelId) {
  std::unique_ptr<StationConfig> previousConfig;
  static_assert(kMaxThingSpeakChannels <= 32);
  uint32_t removed = 0;
  for (size_t slot = 0; slot < kMaxThingSpeakChannels; ++slot) {
    auto& profile = config_->thingSpeakChannels[slot];
    if (!profile.occupied || profile.channelId != channelId) {
      continue;
    }
    if (!previousConfig) {
      previousConfig = cloneStationConfig(*config_);
      if (!previousConfig) return {false, "Configuration memory temporarily unavailable."};
    }
    clearChannelProfile(*config_, slot);
    removed |= 1U << slot;
  }
  const bool stationSaved = !removed || store_->saveStationConfig(*config_);
  bool localSaved = stationSaved;
  if (stationSaved && removed) {
    for (size_t slot = 0; slot < kMaxThingSpeakChannels; ++slot) {
      if (removed & (1U << slot)) {
        localSaved = registry_->removeThingSpeakProfile(slot) && localSaved;
      }
    }
  }
  if (!localSaved) {
    *config_ = *previousConfig;
    if (stationSaved) {
      store_->saveStationConfig(*previousConfig);
      for (size_t slot = 0; slot < kMaxThingSpeakChannels; ++slot) {
        if (removed & (1U << slot)) {
          registry_->syncThingSpeakProfile(slot, previousConfig->thingSpeakChannels[slot]);
        }
      }
    }
  }
  return {localSaved, localSaved ? "ThingSpeak channel and local assignment deleted."
                                 : "Cloud channel deleted, but the local assignment could not be fully updated."};
}

void WebPortal::resetSensor() {
  requestSensorReset(false);
}

void WebPortal::resetSensorIaqCalibration() {
  requestSensorReset(true);
}

void WebPortal::requestSensorReset(bool iaqOnly) {
  uint8_t mac[6];
  const bool ok = SensorRegistry::parseMac(webArg(server_, "mac"), mac) &&
      (iaqOnly ? registry_->requestIaqCalibrationReset(mac) : registry_->requestFactoryReset(mac));
  const char* message = iaqOnly
      ? "The IAQ learning state will be cleared at the next check-in, then calibration will restart."
      : "The sensor will be reset at its next check-in.";
  sendJsonResult(ok, ok ? message : "Sensor not found");
}

void WebPortal::deleteSensor() {
  uint8_t mac[6];
  const bool ok = SensorRegistry::parseMac(webArg(server_, "mac"), mac) &&
                  registry_->deleteSensor(mac, webArg(server_, "pendingOnly") == "1");
  if (ok && !otaService.forget(mac)) {
    sendJsonResult(false, "Sensor removed, but OTA cleanup failed. Check pending updates.");
    return;
  }
  sendJsonResult(
      ok,
      ok ? "Sensor removed from the station. A powered sensor will be detected again at its next check-in."
         : "Sensor not found");
}

void WebPortal::factoryReset() {
  if (webArg(server_, "confirm") != "RESET") {
    sendJsonResult(false, "Confirmation does not match");
    return;
  }
  // Ignore local changes from earlier account jobs even if the reset only
  // partially succeeds, since clearing NVS can succeed before formatting.
  ++configResetGeneration_;
  if (gateway_ != nullptr) gateway_->pauseForReset();
  if (registry_ != nullptr) registry_->resetForFactory();
  dashboardLayout_ = DashboardLayout{};
  dashboardLayoutLoaded_ = false;
  const bool cleared = store_->factoryReset() && otaService.forget();
  sendJsonResult(cleared,
                 cleared
                     ? "Factory settings cleared. W-Charger is restarting."
                     : "Factory settings could not be cleared.",
                 true);
}

void WebPortal::sendJsonResult(bool success, const char* message,
                               bool restartRequired,
                               bool authenticationChanged) {
  JsonDocument document;
  document["success"] = success;
  document["message"] = message ? message : "";
  document["restart"] = restartRequired;
  document["authenticationChanged"] = authenticationChanged;
  if (sendResultDocument(server_, document, success ? 200 : 400) && restartRequired) {
    scheduleRestart();
  }
}

void WebPortal::scheduleRestart() {
  restartDelay_.wait(millis(), 2500);
  restartPending_ = true;
}

}  // namespace station
