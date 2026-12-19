#include "sleep_controller.h"

#ifdef ESP_PLATFORM
#include <esp_wifi.h>
#else
#include <WiFi.h>
#endif
#include <esp_sleep.h>

#include "sensor_log.h"
#include "logical_clock.h"

namespace sensor {

[[noreturn]] void SleepController::deepSleep(uint32_t seconds,
                                             PowerController& power,
                                             uint32_t additionalMilliseconds) {
  power.prepareForDeepSleep();
#ifdef ESP_PLATFORM
  (void)esp_wifi_stop();
#else
  if (WiFi.getMode() != WIFI_OFF) {
    WiFi.mode(WIFI_OFF);
  }
#endif
  flushDiagnosticLogging();

  uint64_t sleepMicroseconds =
      static_cast<uint64_t>(seconds) * 1000000ULL +
      static_cast<uint64_t>(additionalMilliseconds) * 1000ULL;
  if (sleepMicroseconds == 0) {
    sleepMicroseconds = 1000000ULL;
  }
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_sleep_pd_config(ESP_PD_DOMAIN_XTAL, ESP_PD_OPTION_OFF);
#ifdef ESP_PLATFORM
#if SOC_PM_SUPPORT_RC_FAST_PD
  esp_sleep_pd_config(ESP_PD_DOMAIN_RC_FAST, ESP_PD_OPTION_OFF);
#endif
#if SOC_PM_SUPPORT_VDDSDIO_PD
  esp_sleep_pd_config(ESP_PD_DOMAIN_VDDSDIO, ESP_PD_OPTION_OFF);
#endif
#endif
  esp_sleep_enable_timer_wakeup(sleepMicroseconds);
  accountForDeepSleep(sleepMicroseconds);
  esp_deep_sleep_start();
  __builtin_unreachable();
}

}  // namespace sensor
