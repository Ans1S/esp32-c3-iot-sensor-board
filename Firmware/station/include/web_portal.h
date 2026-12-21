#pragma once

#include <WebServer.h>

#include "app_config.h"
#include "config_store.h"
#include "espnow_gateway.h"
#include "sensor_registry.h"
#include "thingspeak_service.h"
#include "wifi_service.h"
#include "login_throttle.h"
#include "precision_cadence.h"

namespace station {

class WebPortal {
 public:
  bool begin(StationConfig& config, ConfigStore& store, WifiService& wifi,
             SensorRegistry& registry, ThingSpeakService& thingSpeak,
             EspNowGateway& gateway);
 void loop();

 private:
  struct AuthSession {
    char token[33]{};
    uint64_t createdAtMs = 0;
    bool active = false;
  };

  bool authenticationEnabled() const;
  bool isAuthenticated();
  bool requireAuthentication(bool redirectToLogin = false);
  bool verifyAdminPassword(const String& password) const;
  bool setAdminPassword(const String& password);
  void refreshCsrfToken();
  bool hasActiveSession() const;
  const char* createAuthSession();
  void clearAuthSessions();
  void revokeCurrentSession();
  int findActiveSessionIndex(bool pruneExpired = true);
  bool loginBlocked(uint32_t& retryAfterSeconds);
  bool recordFailedLogin(uint32_t& retryAfterSeconds);
  void clearLoginFailures();
  bool validRequestOrigin() const;
  void handleLogin();
  void handleLogout();
  bool verifyCsrf();
  void sendJsonStatus();
  void sendDiscoveryStatus();
  void sendJsonHistory();
  void sendSparklines();
  void sendPagedHistory(const uint8_t mac[6]);
  void sendPagedHistoryBinary(const uint8_t mac[6]);
  char* ensureStatusChunkBuffer();
  void saveDashboardLayout();
  void sendRecordings();
  void sendRecording();
  void deleteRecording();
  void setMotionReference();
  void sendJsonConfig();
  void sendWifiScan();
  void saveSetup();
  void saveSetupSensor();
  void saveStation();
  void saveSensor();
  void saveChannelProfile();
  void deleteChannelProfile();
  void createThingSpeakChannel();
  uint32_t queueChannelList(const char* owner);
  void listThingSpeakChannels();
  void startThingSpeakChannelList();
  void sendThingSpeakChannels(const ThingSpeakApiResult& result);
  bool thingSpeakJobOwner(char (&owner)[33]);
  void sendThingSpeakTicket(uint32_t ticket);
  void pollThingSpeakMutation();
  void runThingSpeakMutation(ThingSpeakAccountJob::Request&& request);
  void finishThingSpeakMutation();
  void sendThingSpeakMutation(const ThingSpeakMutationResult& result, bool polled = false);
  ThingSpeakMutationResult applyThingSpeakMutation(const ThingSpeakAccountJob::Request& request,
                                                   const ThingSpeakApiResult& result);
  ThingSpeakMutationResult importThingSpeakChannel(const ThingSpeakAccountJob::Request& request,
                                                   const ThingSpeakApiResult& result);
  ThingSpeakMutationResult applyThingSpeakUpdate(const ThingSpeakAccountJob::Request& request,
                                                 const ThingSpeakApiResult& result);
  ThingSpeakMutationResult applyThingSpeakDelete(uint32_t channelId);
  void submitChannelSettings(uint32_t channelId);
  void createManagedThingSpeakChannel();
  void updateManagedThingSpeakChannel();
  void runChannelAction(ThingSpeakAccountJob::Operation operation);
  void clearManagedThingSpeakChannel();
  void deleteManagedThingSpeakChannel();
  void requestSensorReset(bool iaqOnly);
  void resetSensor();
  void resetSensorIaqCalibration();
  void deleteSensor();
  void factoryReset();
  void sendJsonResult(bool success, const char* message,
                      bool restartRequired = false,
                      bool authenticationChanged = false);
  void scheduleRestart();

  WebServer server_{80};
  StationConfig* config_ = nullptr;
  ConfigStore* store_ = nullptr;
  WifiService* wifi_ = nullptr;
  SensorRegistry* registry_ = nullptr;
  ThingSpeakService* thingSpeak_ = nullptr;
  EspNowGateway* gateway_ = nullptr;
  lil::timing::RetryBackoff restartDelay_{};
  bool restartPending_ = false;
  uint32_t configResetGeneration_ = 0;
  AuthSession authSessions_[4]{};
  LoginThrottle loginThrottle_{};
  char csrfToken_[33]{};
  SensorView* sensorViews_ = nullptr;
  char* statusChunkBuf_ = nullptr;
  uint8_t* sparklineBuf_ = nullptr;
  DashboardLayout dashboardLayout_{};
  bool dashboardLayoutLoaded_ = false;
  bool otaUploadSeen_ = false;
  bool otaUploadAuthorized_ = false;
  bool otaUploadOk_ = false;
  bool otaUploadEnded_ = false;
  bool otaUploadFleetMode_ = false;
  String otaUploadError_;
};

}  // namespace station
