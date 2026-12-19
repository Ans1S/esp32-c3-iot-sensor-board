#include <Arduino.h>
#include <esp_task_wdt.h>
#include <time.h>

#include "app_config.h"
#include "ota_service.h"
#include "config_store.h"
#include "espnow_gateway.h"
#include "sensor_registry.h"
#include "thingspeak_service.h"
#include "web_portal.h"
#include "wifi_service.h"

namespace {
station::ConfigStore configStore;
station::StationConfig stationConfig;
station::WifiService wifiService;
station::SensorRegistry sensorRegistry;
station::ThingSpeakService thingSpeakService;
station::EspNowGateway espNowGateway;
station::WebPortal webPortal;

[[noreturn]] void fatal(const char* message) {
  Serial.printf("[FATAL] %s; restarting in 30 seconds\n", message);
  delay(30000);
  ESP.restart();
  for (;;) {
    delay(1000);
  }
}

// Keep the ~1 KiB StationConfig copy off loop()'s persistent stack frame so
// every HTTP request has nearly 1 KiB more stack headroom on loopTask.
[[gnu::noinline]] bool persistSetupPortalCompletion() {
  if (!stationConfig.setupPortalRequired) return true;
  station::StationConfig updated = stationConfig;
  updated.setupPortalRequired = false;
  if (!configStore.saveStationConfig(updated)) {
    Serial.println("[WARN] Setup portal state could not be saved");
    return false;
  }
  stationConfig.setupPortalRequired = false;
  Serial.println("Home Wi-Fi connected. Setup Wi-Fi was disabled.");
  return true;
}
}  // namespace

void setup() {
  Serial.begin(115200);
  const uint32_t serialStarted = millis();
  while (!Serial && millis() - serialStarted < 250) {
    delay(10);
  }

  Serial.println();
  Serial.println("========================================");
  Serial.printf("W-Charger Station firmware %s\n", lil::ota::kVersion);
  Serial.println("========================================");

  if (!configStore.begin()) {
    fatal("NVS configuration storage could not be opened");
  }
  configStore.loadStationConfig(stationConfig);
  if(!station::pagedHistory.begin(configStore.storageAvailable())){
    fatal("History storage could not be initialized");
  }

  if (!sensorRegistry.begin(configStore,
                            stationConfig.defaultSleepSeconds, &station::pagedHistory)) {
    fatal("Sensor registry could not be initialized");
  }
  if (!wifiService.begin(stationConfig)) {
    fatal("Wi-Fi could not be started");
  }
  // History buckets use UTC Unix timestamps. SNTP keeps running across Wi-Fi
  // reconnects; no browser has to remain open for the station to timestamp
  // and retain measurements.
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  if (!thingSpeakService.begin(sensorRegistry)) {
    fatal("ThingSpeak task could not be started");
  }
  if (!station::otaService.begin()) {
    Serial.println("[WARN] OTA staging unavailable; install the new partition layout by USB");
  }
  const esp_task_wdt_config_t wdtConfig{30000, 0, true};
  if (esp_task_wdt_reconfigure(&wdtConfig) != ESP_OK) {
    (void)esp_task_wdt_init(&wdtConfig);
  }
  if (!espNowGateway.begin(sensorRegistry, thingSpeakService, wifiService)) {
    fatal("ESP-NOW gateway could not be started");
  }
  if (!webPortal.begin(stationConfig, configStore, wifiService, sensorRegistry,
                       thingSpeakService, espNowGateway)) {
    fatal("Web interface could not be started");
  }
  (void)esp_task_wdt_add(nullptr);
  // Place loopTask (Web-UI/HTTP) at priority 2 on Core 1: above ThingSpeak TLS
  // (prio 1) and below bursty flash/cache workers (prio 3).
  vTaskPrioritySet(nullptr, 2);

  if (wifiService.setupPortalActive()) {
    Serial.printf("Setup Wi-Fi active: %s\n",
                  wifiService.accessPointSsid());
    Serial.println("Setup password: visible in the local web interface");
    Serial.printf("Setup address: http://%s/\n",
                  wifiService.accessPointIp().c_str());
    Serial.println("Setup through the captive portal does not require a web login.");
  } else {
    Serial.println("Setup Wi-Fi disabled (home Wi-Fi is already configured).");
    Serial.println("Waiting for home Wi-Fi. If unavailable, recovery access starts automatically after 30 seconds.");
  }
}

void loop() {
  wifiService.loop();
  static bool completionPending = false;
  static uint32_t lastAttemptMs = 0;
  const bool completed = wifiService.consumeSetupPortalCompletion();
  if (completed || (completionPending && millis() - lastAttemptMs >= 5000)) {
    lastAttemptMs = millis();
    completionPending = !persistSetupPortalCompletion();
  }
  webPortal.loop();
  (void)esp_task_wdt_reset();
  vTaskDelay(1);
}
