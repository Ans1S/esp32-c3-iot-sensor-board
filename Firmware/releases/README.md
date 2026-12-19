# Firmware packages

## Firmware 4.4.19 / 40419

Install the station application over USB first (offset `0x10000`, preserving Wi-Fi, sensors, settings and history). In **Firmware updates**, upload signed PCB V3 and/or PCB V4 packages for automatic fleet rollout or single-node updates. This release focuses on deep ESP32-C3 sensor energy optimization: an 80 MHz base CPU clock with QIO flash and scoped 160 MHz `CpuBoostGuard` for BSEC2 math and OTA SHA-256 verification, BME680/BME688 15-second report coalescing and `readMaintenance()` (eliminating 600 s / 900 s double-wakes and untransmitted 320 °C raw-fallback heater pulses), Light-sleep `ESP_ERR_SLEEP_REJECT` retry handling with a 4 ms threshold and zero multi-millisecond busy-waiting, explicit RTC GPIO input-buffer/resistor disable and `XTAL`/`RC_FAST`/`VDDSDIO` deep-sleep power-down (preserving the `880f36f` hold-release fix), and bounded single-retry ADC glitch rejection.

[Complete bundle](w-charger-4.4.19.zip) · [Station application](station-4.4.19.bin) · [PCB V3](sensor-v3-4.4.19.ota) · [PCB V4](sensor-v4-4.4.19.ota) · [Installation](INSTALL-4.4.19.txt) · [Checksums](SHA256SUMS-4.4.19.txt) · [Release notes](RELEASE-NOTES-4.4.19.txt)

## Previous full release 4.4.18 / 40418

Install the station application over USB first (offset `0x10000`, preserving Wi-Fi, sensors, settings and history). In **Firmware updates**, upload signed PCB V3 and/or PCB V4 packages for automatic fleet rollout or single-node updates. This release adds dual-slot compressed OTA staging with Core 0 compression and Core 1 chunk prefetching, `WCH2` binary normal-history streaming, 4-slot atomic ESP-NOW batch recording pools, responsive dashboard and OTA UI updates, dual-core race-condition and V4 ADC power-leak fixes, major stack-frame reductions on both MCUs (station peak 3,040 → 1,152 B; sensor peak 1,072 → 720 B), zero hot-loop RV32IMC hardware divisions, and 39 UBSan-sanitized host/concurrency test suites.

[Complete bundle](w-charger-4.4.18.zip) · [Station application](station-4.4.18.bin) · [PCB V3](sensor-v3-4.4.18.ota) · [PCB V4](sensor-v4-4.4.18.ota) · [Installation](INSTALL-4.4.18.txt) · [Checksums](SHA256SUMS-4.4.18.txt) · [Release notes](RELEASE-NOTES-4.4.18.txt)

## Earlier releases

Older release archives (`v4.4.17`, `v4.4.16`, `v4.4.11`, `v4.4.10`, `v4.4.5`, `v4.4.3` and earlier) are preserved in [GitHub Releases](https://github.com/Ans1S/esp32-c3-iot-sensor-board/releases) and Git tags.

## Verification

- Verify downloaded files against [SHA256SUMS.txt](SHA256SUMS.txt) or the release-specific `SHA256SUMS-<version>.txt`.
- Sensor `.ota` packages are signed with the existing installation ECDSA-P256 key and verified against `Firmware/shared/include/ota_public_key.h`.
- Software tests and builds do not replace physical measurements of sensor accuracy, radio range, current draw or power-loss recovery. See [Hardware test plan](../HARDWARE_TESTPLAN.md).
