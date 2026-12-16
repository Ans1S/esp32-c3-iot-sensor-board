#pragma once
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
constexpr esp_err_t ESP_ERR_ESPNOW_FULL = 4;
constexpr esp_err_t ESP_ERR_ESPNOW_NO_MEM = 3;
constexpr esp_err_t ESP_ERR_ESPNOW_NOT_FOUND = 5;
constexpr esp_err_t ESP_ERR_ESPNOW_EXIST = 1;
constexpr int WIFI_IF_STA = 0;
enum TestPhyMode { WIFI_PHY_MODE_11G, WIFI_PHY_MODE_11B };
enum TestRate { WIFI_PHY_RATE_6M, WIFI_PHY_RATE_12M, WIFI_PHY_RATE_24M, WIFI_PHY_RATE_1M_L };
struct esp_now_rate_config_t { TestPhyMode phymode; TestRate rate; bool ersu, dcm; };
inline unsigned rateChanges = 0;
inline TestRate lastRate{};
inline esp_err_t esp_now_set_peer_rate_config(const uint8_t*, const esp_now_rate_config_t* cfg) {
  ++rateChanges;
  lastRate = cfg->rate;
  return ESP_OK;
}
constexpr size_t ESP_NOW_MAX_TOTAL_PEER_NUM = 20;
enum esp_now_send_status_t { ESP_NOW_SEND_SUCCESS, ESP_NOW_SEND_FAIL };
struct wifi_tx_info_t {};
struct RxControl { int8_t rssi = -55; };
struct esp_now_recv_info_t { const uint8_t* src_addr; RxControl* rx_ctrl; };
struct esp_now_peer_info_t { uint8_t peer_addr[6]; uint8_t channel; int ifidx; bool encrypt; };
using SendCallback = void(*)(const wifi_tx_info_t*, esp_now_send_status_t);
using ReceiveCallback = void(*)(const esp_now_recv_info_t*, const uint8_t*, int);
inline SendCallback testSendCallback = nullptr;
inline ReceiveCallback testReceiveCallback = nullptr;
inline esp_err_t esp_now_init() { return ESP_OK; }
inline esp_err_t esp_now_deinit() { return ESP_OK; }
inline esp_err_t esp_now_register_send_cb(SendCallback callback) {
  testSendCallback = callback; return ESP_OK;
}
inline esp_err_t esp_now_register_recv_cb(ReceiveCallback callback) {
  testReceiveCallback = callback; return ESP_OK;
}
inline void esp_now_unregister_send_cb() { testSendCallback = nullptr; }
inline void esp_now_unregister_recv_cb() { testReceiveCallback = nullptr; }
inline bool testPeerExists = true, testPeerFull = false;
inline unsigned testPeerAdds = 0, testPeerFetches = 0, testPeerDeletes = 0;
inline bool esp_now_is_peer_exist(const uint8_t*) { return testPeerExists; }
inline esp_err_t esp_now_add_peer(const esp_now_peer_info_t*) {
  ++testPeerAdds;
  return testPeerFull ? ESP_ERR_ESPNOW_FULL : ESP_OK;
}
inline esp_err_t esp_now_fetch_peer(bool first, esp_now_peer_info_t* peer) {
  ++testPeerFetches;
  if (!first) return -1;
  peer->peer_addr[0] = 4;
  return ESP_OK;
}
inline esp_err_t esp_now_del_peer(const uint8_t*) {
  ++testPeerDeletes;
  testPeerFull = false;
  return ESP_OK;
}
esp_err_t esp_now_send(const uint8_t*, const uint8_t*, size_t);
