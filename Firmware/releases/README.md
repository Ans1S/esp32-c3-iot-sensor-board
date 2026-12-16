# Firmware packages

## Firmware 4.4.17 / 40417

Install the station application over USB first (offset `0x10000`, preserving Wi-Fi, sensors, settings and history). In **Firmware updates**, choose the signed package matching each sensor PCB. This release delivers direct ESP-IDF `esp_wifi_*` bringup on both sensor boards (−105 KiB flash, −2 KiB static RAM), 160 MHz + QIO race-to-sleep, station-hinted OTA gating, adaptive PHY rates on both station and sensors, RTC calibration/probe/gain caches, light-sleep waiting for AS7341/VL53L1X, ESP-NOW v2.0 multi-record batching (up to 16 records per frame), Core 0 priority 19 gateway + PSRAM queues, 256-slot PSRAM history cache, DMA-SRAM SHA-256 OTA verification, gzipped `/updates` and `/login` with `ETag`/`304`, single-write chunked `/api/status`, and `-O2 -fjump-tables` LX7 codegen.

[Complete bundle](w-charger-4.4.17.zip) · [Station application](station-4.4.17.bin) · [PCB V3](sensor-v3-4.4.17.ota) · [PCB V4](sensor-v4-4.4.17.ota) · [Installation](INSTALL-4.4.17.txt) · [Checksums](SHA256SUMS-4.4.17.txt) · [Release notes](RELEASE-NOTES-4.4.17.txt)

## Previous full release 4.4.16 / 40416

Install the station application over USB first (offset `0x10000`, preserving Wi-Fi, sensors, settings and history). In **Firmware updates**, choose the signed package matching each sensor PCB. This release includes the assembly-verified optimization pass across ESP32-S3 station and ESP32-C3 V3/V4 sensor firmware: zero-DOM streaming `/api/status`, smaller stack frames, eliminated software-FP and division hotspots, dead-code removal, and dashboard/OTA UI responsiveness fixes.

[Complete bundle](w-charger-4.4.16.zip) · [Station application](station-4.4.16.bin) · [PCB V3](sensor-v3-4.4.16.ota) · [PCB V4](sensor-v4-4.4.16.ota) · [Installation](INSTALL-4.4.16.txt) · [Checksums](SHA256SUMS-4.4.16.txt) · [Release notes](RELEASE-NOTES-4.4.16.txt)

## Earlier releases

Older release archives (`v4.4.11`, `v4.4.10`, `v4.4.5`, `v4.4.3` and earlier) are preserved in [GitHub Releases](https://github.com/Ans1S/esp32-c3-iot-sensor-board/releases) and Git tags.

## Verification

- Verify downloaded files against [SHA256SUMS.txt](SHA256SUMS.txt) or the release-specific `SHA256SUMS-<version>.txt`.
- Sensor `.ota` packages are signed with the existing installation ECDSA-P256 key and verified against `Firmware/shared/include/ota_public_key.h`.
- Software tests and builds do not replace physical measurements of sensor accuracy, radio range, current draw or power-loss recovery. See [Hardware test plan](../HARDWARE_TESTPLAN.md).
