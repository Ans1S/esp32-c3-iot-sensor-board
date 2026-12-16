#pragma once
#include "ota_protocol.h"
#include "sensor_config_store.h"
#include "adc_reader.h"
namespace sensor {
// Confirm a trial image after a reply matched to the paired station and request,
// without requesting an update or extending a low-battery reporting window.
bool confirmOtaBootAfterContact();
class EspNowTransport;
void beginOtaBootGuard();
bool otaBootPending();
// True when an unconfirmed trial boot or a recorded OTA attempt needs one
// Op::Hello report even if the station did not flag an active update job.
bool otaAttemptPending();
void finishOtaBootGuard();
void checkOta(EspNowTransport& radio, const SensorRuntimeConfig& config,
              AdcReader& adc, BatteryReading& battery);
}
