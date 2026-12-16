#pragma once
constexpr int WIFI_OFF = 0;
constexpr int WIFI_STA = 1;
enum wl_status_t { WL_NO_SHIELD };
struct TestWifi {
  int currentMode = WIFI_OFF;
  unsigned shutdowns = 0;
  void persistent(bool) {}
  void disconnect(bool, bool) {}
  void setSleep(bool) {}
  bool failStation = false;
  bool mode(int mode) {
    if (mode == WIFI_STA && failStation) return false;
    currentMode = mode;
    if (mode == WIFI_OFF) ++shutdowns;
    return true;
  }
  int getMode() const { return currentMode; }
};
inline TestWifi WiFi;
