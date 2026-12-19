#pragma once

#include <DNSServer.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <atomic>

#include "app_config.h"

namespace station {

struct WifiNetwork {
  String ssid;
  int32_t rssi = 0;
  uint8_t channel = 0;
  bool secure = false;
};

class WifiService {
 public:
  bool begin(const StationConfig& config);
  void loop();
  uint8_t channel() const;
  bool stationConnected() const;
  bool setupPortalActive() const;
  bool consumeSetupPortalCompletion();
  String stationSsid() const;
  String stationIp() const;
  String accessPointIp() const;
  const char* stationSsidCstr() const;
  const char* formatStationIp(char out[16]) const;
  const char* formatAccessPointIp(char out[16]) const;
  const char* accessPointSsid() const { return apSsid_; }
  const uint8_t* stationMac() const;
  bool requestNetworkScan();
  bool networkScanInProgress() const;
  // Main-loop view valid until the next scan is collected.
  const WifiNetwork* cachedNetworks(size_t& count) const {
    count = networkCacheCount_;
    return networkCache_;
  }

 private:
  void startStationConnection();
  void startMdnsIfNeeded();
  void stopSetupPortal();
  bool startSetupPortalAccessPoint();
  bool startRecoveryPortal();
  void collectNetworkScan();

  static constexpr size_t kNetworkCacheSize = 20;

  // Reconnects use the boot settings even while new settings await restart.
  struct {
    decltype(StationConfig::hostname) hostname;
    decltype(StationConfig::wifiSsid) wifiSsid;
    decltype(StationConfig::wifiPassword) wifiPassword;
    decltype(StationConfig::accessPointPassword) accessPointPassword;
    uint8_t fallbackWifiChannel;
    bool setupPortalRequired;
  } config_{};
  DNSServer dnsServer_;
  uint8_t stationMac_[6]{};
  char apSsid_[sizeof("W-Charger-000000")]{};
  char connectedSsid_[sizeof(StationConfig::wifiSsid)]{};
  uint32_t lastReconnectAttemptMs_ = 0;
  uint32_t reconnectBackoffMs_ = 10000;
  uint32_t lastMdnsAttemptMs_ = 0;
  uint32_t lastRecoveryAttemptMs_ = 0;
  uint32_t disconnectedSinceMs_ = 0;
  uint32_t lastChannelPollMs_ = 0;
  bool hasMdnsAttempt_ = false;
  bool hasRecoveryAttempt_ = false;
  bool hasDisconnectedSince_ = false;
  std::atomic<uint8_t> lastStaChannel_{0};
  wl_status_t lastReportedStatus_ = WL_NO_SHIELD;
  bool mdnsStarted_ = false;
  bool setupPortalActive_ = false;
  bool setupPortalCompletionPending_ = false;
  std::atomic<bool> networkScanInProgress_{false};
  WifiNetwork networkCache_[kNetworkCacheSize]{};
  size_t networkCacheCount_ = 0;
};

}  // namespace station
