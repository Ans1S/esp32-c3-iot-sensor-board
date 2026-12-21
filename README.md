<div align="center">

# W-Charger

**A second life for disposable vape batteries**

Low-power ESP32-C3 sensor nodes · ESP-NOW · Local ESP32-S3 dashboard

[Energy use](#energy-use) · [Hardware](#hardware) · [Dashboard](#dashboard) · [Get started](#get-started)

<img src="Readme/pcb-v4-with-battery-framed.webp" alt="W-Charger V4 sensor board connected to a rechargeable cell recovered from a disposable vape" width="600">

</div>

W-Charger turns suitable **rechargeable cells from spent vapes** into power sources for wireless sensors. Each node sends readings over ESP-NOW to a station that stores the data and hosts a local dashboard over Wi-Fi.

> [!CAUTION]
> Use only compatible cells assessed by a qualified professional. Leave embedded batteries in place and take spent vapes to a [designated collection point](https://www.epa.gov/electronics-batteries-management/battery-collection-tip-sheet-safely-collecting-and-managing-e). Disconnect the cell before the first USB upload.

## Energy use

**What happens between reports?** A BME280 node reporting every 15 minutes spends most of that time in deep sleep. The BME688 node wakes twice more to maintain its air-quality calibration, with the radio off.

![15-minute reporting cycle. Both nodes send at minutes 0 and 15. Only the BME688 wakes locally at minutes 5 and 10.](Readme/reporting-cycle.svg)

- **Hardware** — V4 switches off the sensor supply and I²C pull-ups between scheduled measurements. It also switches the battery voltage divider off after sampling.
- **Firmware** — The ESP32-C3 combines air-quality maintenance and reporting when they fall within 15 seconds of each other, avoiding a second wake and heater cycle.
- **Sensor choice** — A paired CCS811 keeps its heater powered and uses light sleep. Choose a BME280 for temperature, humidity and pressure alone.

Runtime depends on usable cell capacity, sensor choice, reporting interval and radio retries. [Power modes and measurement plan](Firmware/POWER_MANAGEMENT.md)

## Hardware

Both boards use an ESP32-C3 and a four-pin I²C connector. V3 uses a 3.3 V regulator. V4 adds a buck-boost supply and enables low-voltage protection by default.

**V4 battery protection** pauses measurements below 2.80 V or after an invalid voltage reading. The node checks again after 24 hours and resumes at 2.95 V. Firmware thresholds alone cannot establish cell safety.

<details>
<summary><strong>Compare the sensor boards</strong></summary>

| PCB V3 | PCB V4 |
| :---: | :---: |
| ![Front of V3](Readme/V3.webp) | ![Front of V4](Readme/FrontV4.webp) |
| ![Back of V3](Readme/pcb-v3-back.webp) | ![Back of V4](Readme/pcb-v4-back.webp) |
| 3.3 V regulator and switchable sensor supply | Buck-boost supply, switched I²C pull-ups and side-entry connector |

[KiCad files and parts lists](PCB/) · [V4 production files](PCB/Version%204/ESP32-C3-V4/production/) · [Power management](Firmware/POWER_MANAGEMENT.md)

</details>

<details>
<summary><strong>Supported sensors and recording modes</strong></summary>

| What to measure | Supported modules |
| --- | --- |
| Temperature, humidity and pressure | BME280 · BMP280 (temperature and pressure) · TMP117 (temperature) |
| Indoor air quality | BME680 · BME688 · CCS811 |
| Light spectrum or distance | AS7341 · VL53L1X |
| Motion or optical pulse | LSM6DSOX · MAX30102 |

[SW2 recordings](Firmware/RECORDINGS.md) work with LSM6DSOX, TMP117 and MAX30102. The MAX30102 only measures during recordings. Pulse estimates are experimental.

Both boards can also report battery voltage without an external sensor.

</details>

## Dashboard

Check battery voltage and recent trends from a phone or desktop. Tap a reading to explore its history or export the original samples as CSV. The station keeps collecting data when the browser is closed.

![Station overview with battery levels, trend lines and readings for light, air quality and distance](Readme/station-overview-4.4.19.webp)

<p align="center">
  <img src="Readme/station-mobile-overview-4.4.19.webp" alt="Spectral light and battery readings" width="30%">
  <img src="Readme/station-mobile-history-4.4.19.webp" alt="One day of indoor air quality" width="30%">
  <img src="Readme/station-mobile-settings-4.4.19.webp" alt="Station Wi-Fi settings" width="30%">
</p>

<p align="center"><em>Station 4.4.19 with simulated data</em></p>

<details>
<summary><strong>History, recordings, settings and wireless updates</strong></summary>

### Measurement history

Choose a time range and point to a sample for its exact value. The station recycles older history as storage fills. [Recording and export guide](Firmware/RECORDINGS.md)

![Desktop history with a one-day air quality chart and current readings](Readme/station-history-4.4.19.webp)

### Record motion, temperature or pulse

Press **SW2** on a supported node to start a fast recording. Press it again to stop and sync the session to the station. This example shows one minute of acceleration and rotation on three axes.

![Saved LSM6DSOX recording with acceleration and angular rate charts in dark mode](Readme/station-recording-4.4.19.webp)

### Station settings

Set the default measurement interval, manage Wi-Fi and protect the dashboard with a password.

![Station settings with Wi-Fi, access and cloud options](Readme/station-settings-4.4.19.webp)

### Wireless sensor updates

Stage a signed package for the matching PCB. A sleeping node picks it up at its next eligible contact.

![Compatible V4 package queued for a motion node and firmware versions across the network](Readme/station-ota-4.4.19.webp)

</details>

## Get started

[Download 4.4.19](Firmware/releases/w-charger-4.4.19.zip) · [Installation and checksums](Firmware/releases/README.md) · [Changelog](Firmware/CHANGELOG.md)

For a new build, clone the repository and install Python, PlatformIO and Python’s `cryptography` package. [Create one signing key](Firmware/OTA.md#initial-installation) for all boards. Keep your existing key when updating.

1. **Flash the station over USB.** After flashing, join `W-Charger-XXXXXX` and configure Wi-Fi at `http://192.168.4.1/`.
   ```sh
   python Firmware/upload.py station
   ```

2. **Flash the sensor over USB.** For a V3 board, replace `sensor-v4` with `sensor-v3`.

   ```sh
   python Firmware/upload.py sensor-v4
   ```

3. **Pair the node.** Select **Nearby sensors** during setup or **Find sensors** on the dashboard. Name the node and wait for confirmation.

<details>
<summary><strong>Update an existing installation</strong></summary>

Check the [layout migration guide](Firmware/RECORDINGS.md#one-time-usb-migration) first. On compatible stations, this USB update preserves settings, pairing and history.

```sh
python Firmware/upload.py station --application-only
```

Then use **Firmware updates** for sensor packages signed with your trusted key.

</details>

<details>
<summary><strong>Documentation, network access and licensing</strong></summary>

[Overview](Firmware/README.md) · [Station](Firmware/station/README.md) · [Sensor nodes](Firmware/sensor/README.md) · [Recordings](Firmware/RECORDINGS.md)

- **Network access** — Keep the station on a trusted network. The dashboard uses HTTP, and ESP-NOW packets lack per-device authentication.
- **Development** — Only [Firmware](Firmware/README.md) is maintained. See the [architecture](Firmware/ARCHITECTURE.md), [tests](Firmware/tests/README.md), [hardware test plan](Firmware/HARDWARE_TESTPLAN.md) and [publication review](Firmware/PUBLICATION_REVIEW.md).
- **Screenshots** — Run `node Readme/generate-ui-screenshots.cjs` with Playwright, Chromium and Sharp to render the embedded pages locally with demo data.
- **License** — [MIT](LICENSE). Bosch BSEC2 has its own license.

</details>
