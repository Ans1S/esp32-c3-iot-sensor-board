#include "wifi_service.h"

#include <algorithm>
#include <utility>
#include <cstring>
#include <esp_mac.h>
#include <esp_wifi.h>

namespace station {

namespace {
constexpr uint32_t kReconnectIntervalMs = 10000;
constexpr uint32_t kMaxReconnectIntervalMs = 60000;
constexpr uint32_t kPortalReconnectIntervalMs = 30000;
constexpr uint32_t kRecoveryPortalDelayMs = 30000;
constexpr uint32_t kRecoveryRetryIntervalMs = 15000;
constexpr uint32_t kMdnsRetryIntervalMs = 5000;
constexpr uint16_t kDnsPort = 53;
constexpr uint32_t kPortalStartSettleMs = 150;
const IPAddress kPortalIp(192, 168, 4, 1);
const IPAddress kPortalSubnet(255, 255, 255, 0);
}

bool WifiService::begin(const StationConfig& config) {
  memcpy(config_.hostname, config.hostname, sizeof(config_.hostname));
  memcpy(config_.wifiSsid, config.wifiSsid, sizeof(config_.wifiSsid));
  memcpy(config_.wifiPassword, config.wifiPassword, sizeof(config_.wifiPassword));
  memcpy(config_.accessPointPassword, config.accessPointPassword, sizeof(config_.accessPointPassword));
  config_.fallbackWifiChannel = config.fallbackWifiChannel;
  config_.setupPortalRequired = config.setupPortalRequired;
  setupPortalActive_ = false;
  setupPortalCompletionPending_ = false;
  lastRecoveryAttemptMs_ = 0;
  hasRecoveryAttempt_ = false;
  hasMdnsAttempt_ = false;
  hasDisconnectedSince_ = false;
  lastStaChannel_ = 0;
  lastChannelPollMs_ = 0;
  connectedSsid_[0] = '\0';
  reconnectBackoffMs_ = kReconnectIntervalMs;
  if (esp_read_mac(stationMac_, ESP_MAC_WIFI_STA) != ESP_OK) return false;
  snprintf(apSsid_, sizeof(apSsid_), "W-Charger-%02X%02X%02X",
           stationMac_[3], stationMac_[4], stationMac_[5]);

  // Do not reuse the Arduino Wi-Fi driver's credentials or its autonomous
  // reconnect task. The station owns reconnection below. In particular, do
  // not cycle through WIFI_OFF here: on the ESP32-S3 that stop/start sequence
  // can race the Arduino network-event task during PHY wake-up after a cold
  // boot (the resulting panic is reported as an MMU/cache error).
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  // Pre-configure WIFI_PS_NONE before STA_START so Arduino's event handler
  // cannot enable modem sleep during startup.
  WiFi.setSleep(false);
  // Set hostname before enabling the STA interface so DHCP includes it.
  WiFi.setHostname(config_.hostname);
  const bool setupRequired = config_.wifiSsid[0] == '\0' ||
                             config_.setupPortalRequired;
  Serial.printf("[WiFi] Starting radio (%s) ...\n",
                setupRequired ? "Setup AP+STA" : "home Wi-Fi STA");
  if (!WiFi.mode(setupRequired ? WIFI_AP_STA : WIFI_STA)) {
    Serial.println("[WiFi] Radio mode could not be initialized");
    return false;
  }
  WiFi.setSleep(false);  // Confirm WIFI_PS_NONE after driver start.

  if (setupRequired) {
    if (!startSetupPortalAccessPoint()) {
      return false;
    }
  } else {
    // WIFI_STA above is the only active interface. Calling softAPdisconnect()
    // here would perform another asynchronous interface transition while the
    // PHY is still starting.
    dnsServer_.stop();
    disconnectedSinceMs_ = millis();
    hasDisconnectedSince_ = true;
  }
  startStationConnection();
  return true;
}

void WifiService::startStationConnection() {
  if (config_.wifiSsid[0] == '\0') {
    return;
  }
  Serial.printf("[WiFi] Connecting to '%s' ...\n", config_.wifiSsid);
  WiFi.begin(config_.wifiSsid, config_.wifiPassword);
  lastReconnectAttemptMs_ = millis();
}

void WifiService::startMdnsIfNeeded() {
  if (mdnsStarted_ || !stationConnected()) {
    return;
  }
  const uint32_t now = millis();
  if (hasMdnsAttempt_ && now - lastMdnsAttemptMs_ < kMdnsRetryIntervalMs) return;
  lastMdnsAttemptMs_ = now;
  hasMdnsAttempt_ = true;
  if (MDNS.begin(config_.hostname)) {
    MDNS.addService("http", "tcp", 80);
    mdnsStarted_ = true;
    Serial.printf("[mDNS] http://%s.local/ active\n", config_.hostname);
  } else {
    Serial.println("[mDNS] Start failed; retrying in 5 seconds");
  }
}

void WifiService::loop() {
  collectNetworkScan();
  if (setupPortalActive_) {
    dnsServer_.processNextRequest();
  }
  const wl_status_t currentStatus = WiFi.status();
  if (currentStatus != lastReportedStatus_) {
    lastReportedStatus_ = currentStatus;
    if (currentStatus == WL_CONNECTED) {
      const String ssid = WiFi.SSID();
      const size_t copyLen = std::min(ssid.length(), sizeof(connectedSsid_) - 1);
      memcpy(connectedSsid_, ssid.c_str(), copyLen);
      connectedSsid_[copyLen] = '\0';
      const auto ip = WiFi.localIP();
      Serial.printf("[WiFi] Connected: %s, IP %u.%u.%u.%u, channel %ld\n",
                    connectedSsid_, ip[0], ip[1], ip[2], ip[3],
                    static_cast<long>(WiFi.channel()));
    } else {
      connectedSsid_[0] = '\0';
      Serial.printf("[WiFi] Status %d, not connected yet\n",
                    static_cast<int>(currentStatus));
    }
  }

  if (currentStatus == WL_CONNECTED) {
    disconnectedSinceMs_ = 0;
    hasDisconnectedSince_ = false;
    lastRecoveryAttemptMs_ = 0;
    hasRecoveryAttempt_ = false;
    reconnectBackoffMs_ = kReconnectIntervalMs;
    if (!networkScanInProgress_) {
      const uint32_t nowMs = millis();
      if (lastStaChannel_.load(std::memory_order_relaxed) == 0 ||
          uint32_t(nowMs - lastChannelPollMs_) >= 500UL) {
        lastChannelPollMs_ = nowMs;
        uint8_t primary = 0;
        wifi_second_chan_t secondary = WIFI_SECOND_CHAN_NONE;
        if (esp_wifi_get_channel(&primary, &secondary) == ESP_OK &&
            primary >= 1 && primary <= 13 && !networkScanInProgress_) {
          lastStaChannel_.store(primary, std::memory_order_relaxed);
        }
      }
    }
    startMdnsIfNeeded();
    if (setupPortalActive_ && stationConnected()) stopSetupPortal();
    return;
  }

  if (!hasDisconnectedSince_) {
    disconnectedSinceMs_ = millis();
    hasDisconnectedSince_ = true;
  }
  if (mdnsStarted_) {
    MDNS.end();
    mdnsStarted_ = false;
    lastMdnsAttemptMs_ = 0;
    hasMdnsAttempt_ = false;
  }

  const uint32_t reconnectIntervalMs =
      setupPortalActive_ ? kPortalReconnectIntervalMs : reconnectBackoffMs_;
  if (config_.wifiSsid[0] != '\0' && !stationConnected() &&
      !networkScanInProgress_ &&
      uint32_t(millis() - lastReconnectAttemptMs_) >= reconnectIntervalMs) {
    WiFi.disconnect(false, false);
    startStationConnection();
    if (!setupPortalActive_ && reconnectBackoffMs_ < kMaxReconnectIntervalMs) {
      reconnectBackoffMs_ = std::min(kMaxReconnectIntervalMs, reconnectBackoffMs_ * 2U);
    }
  }

  if (!setupPortalActive_ && config_.wifiSsid[0] != '\0' &&
      !stationConnected() && hasDisconnectedSince_ &&
      uint32_t(millis() - disconnectedSinceMs_) >= kRecoveryPortalDelayMs &&
      (!hasRecoveryAttempt_ ||
       uint32_t(millis() - lastRecoveryAttemptMs_) >= kRecoveryRetryIntervalMs)) {
    lastRecoveryAttemptMs_ = millis();
    hasRecoveryAttempt_ = true;
    startRecoveryPortal();
  }
}

bool WifiService::startRecoveryPortal() {
  if (!WiFi.mode(WIFI_AP_STA)) {
    Serial.println("[RECOVERY] Could not enable AP+STA mode");
    return false;
  }
  WiFi.setSleep(false);
  delay(kPortalStartSettleMs);
  return startSetupPortalAccessPoint();
}

bool WifiService::startSetupPortalAccessPoint() {
  // A fixed private address makes the fallback URL predictable even when the
  // operating system does not display its captive-portal dialog.
  if (!WiFi.softAPConfig(kPortalIp, kPortalIp, kPortalSubnet)) {
    Serial.println("[PORTAL] Could not configure the access-point address");
    return false;
  }
  // Mirror the store's repair policy. Never turn an invalid password into an open AP.
  const size_t length = strnlen(config_.accessPointPassword, sizeof(config_.accessPointPassword));
  const char* apPassword = length >= 8 && length < sizeof(config_.accessPointPassword)
                               ? config_.accessPointPassword : kDefaultSetupPassword;
  if (!WiFi.softAP(apSsid_, apPassword,
                   config_.fallbackWifiChannel, false, 4)) {
    Serial.println("[PORTAL] Could not start the setup access point");
    return false;
  }
  delay(kPortalStartSettleMs);
  const IPAddress portalIp = WiFi.softAPIP();
  // Keep wildcard DNS answers short-lived so clients do not cache 192.168.4.1
  // after leaving the setup access point.
  dnsServer_.setTTL(5);
  if (portalIp != kPortalIp ||
      !dnsServer_.start(kDnsPort, "*", portalIp)) {
    Serial.println("[PORTAL] DNS server could not start");
    WiFi.softAPdisconnect(true);
    return false;
  }
  setupPortalActive_ = true;
  Serial.printf("[PORTAL] Setup Wi-Fi ready: %s, http://%u.%u.%u.%u/\n",
                apSsid_, portalIp[0], portalIp[1], portalIp[2], portalIp[3]);
  return true;
}

void WifiService::stopSetupPortal() {
  if (!setupPortalActive_) {
    return;
  }
  dnsServer_.stop();
  // softAPdisconnect() already removes only the AP interface and leaves STA
  // enabled. A second WiFi.mode(WIFI_STA) transition is both redundant and
  // unsafe while ESP-NOW is active.
  if (!WiFi.softAPdisconnect(true)) {
    Serial.println("[PORTAL] SoftAP stop failed; retrying");
    return;
  }
  setupPortalActive_ = false;
  if (config_.setupPortalRequired) {
    setupPortalCompletionPending_ = true;
  }
}

uint8_t WifiService::channel() const {
  const uint8_t cached = lastStaChannel_.load(std::memory_order_relaxed);
  // When STA is connected and the cached channel is populated, avoid acquiring
  // the internal Wi-Fi driver lock via esp_wifi_get_channel() on every reply.
  if (cached >= 1 && cached <= 13 &&
      (networkScanInProgress_.load(std::memory_order_acquire) ||
       WiFi.status() == WL_CONNECTED)) {
    return cached;
  }
  if (!networkScanInProgress_.load(std::memory_order_acquire)) {
    uint8_t primary = 0;
    wifi_second_chan_t secondary = WIFI_SECOND_CHAN_NONE;
    if (esp_wifi_get_channel(&primary, &secondary) == ESP_OK &&
        primary >= 1 && primary <= 13 &&
        !networkScanInProgress_.load(std::memory_order_acquire)) return primary;
  }
  return cached >= 1 && cached <= 13 ? cached : config_.fallbackWifiChannel;
}

bool WifiService::stationConnected() const {
  return WiFi.status() == WL_CONNECTED;
}

bool WifiService::setupPortalActive() const {
  return setupPortalActive_;
}

bool WifiService::consumeSetupPortalCompletion() {
  const bool completed = setupPortalCompletionPending_;
  setupPortalCompletionPending_ = false;
  return completed;
}

String WifiService::stationSsid() const {
  return String(stationSsidCstr());
}

const char* WifiService::stationSsidCstr() const {
  return (stationConnected() && connectedSsid_[0] != '\0') ? connectedSsid_ : config_.wifiSsid;
}

String WifiService::stationIp() const {
  char buf[16];
  return String(formatStationIp(buf));
}

const char* WifiService::formatStationIp(char out[16]) const {
  if (!stationConnected()) {
    out[0] = '-';
    out[1] = '\0';
    return out;
  }
  const IPAddress ip = WiFi.localIP();
  snprintf(out, 16, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  return out;
}

String WifiService::accessPointIp() const {
  char buf[16];
  return String(formatAccessPointIp(buf));
}

const char* WifiService::formatAccessPointIp(char out[16]) const {
  if (!setupPortalActive_) {
    out[0] = '-';
    out[1] = '\0';
    return out;
  }
  const IPAddress ip = WiFi.softAPIP();
  snprintf(out, 16, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  return out;
}

const uint8_t* WifiService::stationMac() const {
  return stationMac_;
}

bool WifiService::requestNetworkScan() {
  if (networkScanInProgress_.load(std::memory_order_acquire)) {
    return true;
  }
  WiFi.scanDelete();
  // Publish scan-in-progress before esp_wifi_scan_start() begins channel
  // hopping on Core 0 so espnow-gateway never advertises a transient scan
  // channel as stable.
  networkScanInProgress_.store(true, std::memory_order_release);
  const int16_t result = WiFi.scanNetworks(true, true);
  if (result == WIFI_SCAN_RUNNING) {
    return true;
  }
  if (result >= 0) {
    collectNetworkScan();
    return true;
  }
  networkScanInProgress_.store(false, std::memory_order_release);
  return false;
}

bool WifiService::networkScanInProgress() const {
  return networkScanInProgress_;
}

void WifiService::collectNetworkScan() {
  if (!networkScanInProgress_.load(std::memory_order_acquire)) return;
  const int16_t found = WiFi.scanComplete();
  if (found == WIFI_SCAN_RUNNING) return;
  networkScanInProgress_.store(false, std::memory_order_release);
  networkCacheCount_ = 0;
  if (found <= 0) {
    WiFi.scanDelete();
    return;
  }
  // The Arduino scan accessors take an 8-bit index.
  for (int16_t i = 0; i < found && i <= UINT8_MAX; ++i) {
    String ssid = WiFi.SSID(i);
    if (ssid.isEmpty()) continue;
    const int32_t rssi = WiFi.RSSI(i);
    size_t slot = 0;
    while (slot < networkCacheCount_ && networkCache_[slot].ssid != ssid) ++slot;
    if (slot == kNetworkCacheSize) {
      slot = 0;
      for (size_t j = 1; j < networkCacheCount_; ++j) {
        if (networkCache_[j].rssi < networkCache_[slot].rssi) slot = j;
      }
    }
    auto& network = networkCache_[slot];
    if (slot < networkCacheCount_ && rssi <= network.rssi) continue;
    if (slot == networkCacheCount_) ++networkCacheCount_;
    network.ssid = std::move(ssid);
    network.rssi = rssi;
    network.channel = static_cast<uint8_t>(WiFi.channel(i));
    network.secure = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
  }
  for (size_t i = 1; i < networkCacheCount_; ++i) {
    WifiNetwork key = std::move(networkCache_[i]);
    size_t j = i;
    while (j > 0 && networkCache_[j - 1].rssi < key.rssi) {
      networkCache_[j] = std::move(networkCache_[j - 1]);
      --j;
    }
    networkCache_[j] = std::move(key);
  }
  WiFi.scanDelete();
}

}  // namespace station
