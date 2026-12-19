# Firmware change inventory

## 4.4.19 / 40419 — 2026-12-19

- **ESP32-C3 sensor V3/V4 energy optimization:**
  - Switch both sensor targets to an 80 MHz base CPU clock with QIO flash
    (retaining the 80 MHz APB clock across I2C, ADC, timers and ESP-NOW),
    remove the dead `CONFIG_PM_ENABLE` / `esp_pm_configure()` block, and add a
    scoped 160 MHz `CpuBoostGuard` exclusively for CPU-bound BSEC2 math and OTA
    SHA-256 verification.
  - Eliminate the BME680/BME688 double-wake and double-heater bug on 600 s and
    900 s reporting intervals by coalescing a fresh BSEC ULP sample with any
    report due within 15 seconds (`kBme680ReportCoalesceMs`), and skip
    untransmitted 320 °C raw-fallback heater pulses during maintenance-only
    wakes (`readMaintenance()`).
  - Harden `lowPowerSensorWaitUs()` by checking `esp_light_sleep_start()`
    return codes (up to 2 bounded retries on `ESP_ERR_SLEEP_REJECT`), lowering
    the Light-sleep threshold from 8 ms to 4 ms, dropping any active CPU boost
    during cooperative fallback waits, and eliminating multi-millisecond active
    busy-waiting without 64-bit divisions.
  - Explicitly disable input buffers and internal pull-ups/pull-downs on all
    three RTC GPIOs (`GPIO3` ADC, `GPIO4` SCL, `GPIO5` SDA) before deep sleep,
    explicitly clear all stale wakeup sources (`ESP_SLEEP_WAKEUP_ALL`) and power
    down `XTAL`, `RC_FAST` and `VDDSDIO` in `SleepController::deepSleep()`, and
    release the `GPIO9` internal pull-up after the cold-boot SW2 transfer check.
    Preserves the `880f36f` deep-sleep GPIO hold fix (`gpio_hold_dis()` /
    `gpio_deep_sleep_hold_dis()`; `gpio_deep_sleep_hold_en()` is absent from
    both linked ELFs).
  - Add bounded single re-measurement in `AdcReader` on ESP32-C3 hardware when
    a burst shows excessive trimmed pin spread (> 120 mV), an implausible high
    voltage (> 4,350 mV / out-of-range), or a sub-2,800 mV reading before
    entering 24-hour protection, catching transient ADC glitches without
    smoothing genuine cell voltages.
- **Verification:** All 39 UBSan-sanitized host C++ suites (extended with
  BME680 maintenance-only and 600 s coalescing regressions), Python package and
  library-patch checks, all three PlatformIO production builds, signed OTA
  package verification and RISC-V ELF disassembly checks passed.
- Preserves ESP-NOW protocol V5, partition layouts, V4 battery protection
  (2,800 / 2,950 mV), Bosch forced/ULP schedules, SW2 recording semantics,
  station functionality and the existing OTA signing identity.

## 4.4.18 / 40418 — 2026-12-19

- **ESP32-S3 station:** Introduce dual-slot compressed OTA staging (independent
  PCB V3 and PCB V4 slots within the existing 1.75 MiB raw partition, supporting
  automatic fleet rollout and single-target updates) with Core 0 background
  compression (`ota-stage`) and Core 1 chunk prefetching (`ota-prefetch`).
  Eliminate ABBA lock-order inversion and stale-chunk leaks across sequential
  updates via atomic slot-generation counters, remove cross-core `String` data
  races on upload error reporting, roll back both slot metadata and per-node
  progress on NVS failures, and prevent a stale rollback from an earlier release
  from blacklisting a newly staged update. Add `WCH2` binary normal-history
  streaming (`PagedHistory::streamBinary()` / `packVerifiedWireBatch()`) with
  timestamp-cursor relocation across concurrent partial flushes and explicit
  `stale` detection on mid-stream clears or node removal. Harden `RecordingArchive`
  with thread-safe space-reservation checks, conservative 4 KiB block re-sync,
  and byte-exact replay/partial-overlap verification. Add 4-slot atomic ESP-NOW
  batch RX/persist pools, responsive dashboard and dual-slot OTA UI updates
  (with optional compact `WCH_WEB_TOOLS` build profile), 5-second captive-portal
  DNS TTL, RFC-7232 weak ETag matching, and stack-frame reductions cutting peak
  station stack usage from 3,040 B to 1,152 B (`OtaService::forget` 3,040 → 64 B,
  `upload` 656 → 64 B, `cancel` 720 → 96 B, `streamBinary` 544 → 240 B).
- **ESP32-C3 sensor V3/V4 & shared:** Fix V4 ADC divider MOSFET power leak on
  early OTA aborts between offsets 57,344 and 65,536 via RAII
  `AdcMeasurementGuard` / `AdcReader::cancelBatteryMeasurement()`. Add
  `peekBatchCount_` state, bounds and flash-commit guards to
  `Journal::acknowledgeBatch()`, shrink `RecordingStore::clearForReset()` stack
  from 1,072 B to < 192 B (peak sensor stack frame now 720 B), eliminate all
  hot-path RV32IMC hardware divisions (`Journal::peekBatch()` and constant `/ 104`
  in `Lsm6dsoxDriver::read()` / `MotionFeedbackTracker::value()`), inline
  `Journal::Page::width()` (`16U << c`) and IEEE-754 integer-order helpers
  (`float_bits.h`), reducing `PrecisionSensors::read()` soft-FP calls by 33%.
- **Verification:** Expand host regression coverage to 39 UBSan-sanitized suites
  including multi-update OTA, NVS/flash fault rollback, partial-flush streaming,
  batch journal/archive/gateway pipelines and a new multi-threaded dual-core
  race-condition stress suite (`concurrency_stress_test.cpp`).
- Preserves ESP-NOW protocol V5, partition layouts, V4 battery protection
  (2,800 / 2,950 mV), Bosch forced/ULP schedules, SW2 recording semantics and
  the existing OTA signing identity.

## 4.4.17 / 40417 — 2026-12-16

- **ESP32-C3 sensor V3/V4 & shared:** Replace Arduino `<WiFi.h>` with direct
  ESP-IDF `esp_wifi_*` bringup (`nvs_enable=0`, `ampdu_rx/tx=0`, reduced Wi-Fi
  buffers, `WIFI_STORAGE_RAM`), cutting ~105 KiB flash and ~2 KiB static RAM
  per sensor target. Switch both sensor boards to 160 MHz + QIO race-to-sleep.
  Gate normal-cycle OTA checks via additive V5 `ConfigFlag` hints
  (`kStationOtaHintSupported`, `kOtaCheckRequested`) and RTC boot-confirmation
  cache; overlap V4 100 ms ADC settling before 64 KiB OTA battery checks.
  Add RSSI-tiered PHY rates (12M/6M/1M_L) with streak recovery, 90 ms
  discovery dwell, `esp_timer_get_time()` radio timing, 1.5 ms light-sleep
  wakeup compensation, RTC calibration/probe/gain caches (BME280, auto-detect,
  AS7341), light-sleep waiting for AS7341/VL53L1X, placement-new BSEC state,
  packed 8-byte `Journal::Page`, cached `peekRecord_` validation, and ESP-NOW
  v2.0 multi-record batching (`kRecordBatchMessage`, up to 16 records / 1,024 B
  per frame with automatic single-record fallback).
- **ESP32-S3 station:** Add adaptive per-peer TX PHY rates (6M/12M/24M OFDM
  with 1M_L fallback), raise `espnow-gateway` priority to 19 on Core 0, move
  persistence/archive queues (~23.3 KiB) into PSRAM, expand `PagedHistory`
  cache from 128 to 256 slots with in-place append and lazy `FilesystemGuard`,
  cache `RecordingArchive` free space by epoch and add batched `appendBatch()`,
  use a 4 KiB internal DMA-SRAM buffer for hardware SHA-256 OTA verification,
  gzip `/updates` and `/login` with `ETag`/`304`, frame `/api/status` chunks in
  a single write from persistent internal SRAM, use deterministic SVG gradient
  IDs, and enable `-O2 -fjump-tables` LX7 codegen.
- Preserves ESP-NOW protocol V5, partition layouts, V4 battery protection
  (2,800 / 2,950 mV), Bosch forced/ULP schedules, SW2 recording semantics and
  the existing OTA signing identity.

## 4.4.16 / 40416 — 2026-12-16

- **ESP32-S3 station:** Stream `/api/status` directly through a 2,920-byte
  zero-DOM chunked writer with RFC-8259 string escaping instead of building
  and double-traversing an ArduinoJson DOM every second. Remove unreachable
  legacy HTTP/runtime history paths, unused `bin-v1` route, dead `saveHistory`
  method, and small-array `std::sort` templates. Switch `sendJsonResult` to
  `const char*`, outline `WebServer` literal wrappers, deduplicate migration
  templates and PSRAM allocation guards, eliminate fixed-width runtime
  divisions, shrink `EspNowGateway::handleTelemetry` stack (816 → 464 B) and
  `filesystemPartitionErased` stack (1,024 → 256 B), and throttle
  `esp_wifi_get_channel()` polling in `WifiService::loop()`.
- **Station dashboard & OTA HTML/JS:** Add signature gating in `renderPending()`
  to prevent 1 Hz DOM thrashing, use `Map` lookup in `loadFirmwareVersions()`,
  and guard `#target` / `#nodes` updates on the OTA page so the dropdown never
  closes underneath an active selection.
- **ESP32-C3 sensor V3/V4 & shared:** Eliminate 27 soft-FP comparison sites
  and the sole 64-bit `__udivdi3` via exact IEEE-754 integer-order helpers
  (`float_bits.h`) and `usToMs(usToMs(...))`. Shrink task stack frames across
  `setup()` (656 → 384 B), `reportBatteryAndSleep()` (512 → 304 B),
  `checkOta()` (576 → 288 B), `clearForReset()` (560 → 176 B) and
  `LiveAcquisition::loop()` (672 → 448 B). Reduce RV32 `fence` sites from
  99 to 60, wake immediately on late 1,024-byte OTA blocks, scan erased
  journal words in 32-bit chunks, skip redundant CRC checks on acknowledged
  old-session slots, and remove dead/duplicate code (`Journal::clear`,
  `typeMismatch_`, `Ccs811I2cGuard`).
- Includes all 4.4.12–4.4.15 optimizations below. Preserves ESP-NOW protocol
  V5, partition layouts, V4 battery protection (2,800 / 2,950 mV), Bosch
  forced/ULP schedules, SW2 recording semantics and the existing OTA signing
  identity. See [assembly review](ASSEMBLY_REVIEW.md#release-4416--40416).

## 4.4.15 / 40415 — 2026-12-15 (local build)

- Align local C3 telemetry buffers, select the V5 payload length once per
  exchange and check for late replies before resending. Preserve pairing,
  battery protection and the three wire lengths.
- Reduce sensor FIFO, pulse, compensation and journal work. Check gain
  readback, failed I2C writes and SHA initialization.
- Stream station recording and history pages through bounded buffers.
  Reduce registry copies, retain durable acknowledgements and roll back
  failed OTA progress writes. Reject embedded NULs in calibration inputs.
- See the [assembly review](ASSEMBLY_REVIEW.md#local-build-4415) for
  coverage, measurements and trade-offs.

## 4.4.14 / 40414 — 2026-12-13 (local build)

- Share I2C register transactions across IMU, precision and extended drivers.
  Reject failed register selection and incomplete one-byte value writes.
- Register 26 station API routes through one authenticated dispatcher. Retain
  CSRF checks for mutations and dedicated handling for enrollment and upload.
- Prefer ESP32-S3-specific disassembly for station ELF metrics. See the
  [review](ASSEMBLY_REVIEW.md) for measurements and verification limits.

## 4.4.13 / 40413 — 2026-12-13 (local build)

- Use immutable ESP-NOW completion events and direct 1 kHz tick conversion
  on both sensor boards. Preserve queue sizes, callback fences and deadlines.
- Format recording timestamps using bounded unsigned differences. Preserve
  negative relative times and full 32-bit sample times.
- Remove unused 64-bit decimal helpers. Test large-value formatting and all
  16-bit ages against a 64-bit reference.

## 4.4.12 / 40412 — 2026-12-13 (local build)

- Defer broadcast peer setup until discovery. Use the existing live failure
  streak to select the next frame's power and rate. Preserve single-frame
  live attempts, trial boot validation and V5 packet formats.
- Wait for previous OTA sends before changing radio parameters. Retry one
  driver memory rejection after 5 ms. Avoid boosting power for a late reply.
- Defer station peer pruning until the driver table fills. Reset RSSI
  streaks on invalid readings. Preserve V3 and V4 power limits.
- See [assembly review](ASSEMBLY_REVIEW.md) for sensor processing, storage,
  history and serialization changes, build comparisons and test limits.

## 4.4.11 / 40411 — 2026-11-28

- Improve station and sensor onboarding, including bounded assisted discovery,
  multiple nearby stations and deliberate local transfer on PCB V3 and V4.
- Use a compact commissioning snapshot and a compressed setup page. Preserve
  form drafts, reconcile interrupted saves and distinguish node confirmation
  from the first measurement.
- Repair incomplete assignments, verify the Bosch gas variant and propagate
  recording-reset failures before acknowledging the station. [Onboarding review](ONBOARDING_REVIEW.md)

## 4.4.10 / 40410 — 2026-11-22

- **Five new I²C sensors** cover pressure (BMP280), indoor air quality (BME688 and CCS811), distance (VL53L1X) and spectral light (AS7341). Both PCB revisions use the same driver set.
- **Sensor nodes** reject repeated Bosch factory calibration data, retry failed acquisitions within a bounded window and recover the radio channel after a link change. The V4 low-battery cutoff also applies to continuous CCS811 operation.
- **Station** displays the new measurements, preserves compatible older latest-reading records during upgrades and caches history pages. CSV exports retain the underlying samples.
- **Sensor updates** can use 1,024-byte data blocks on compatible links, fall back to 192 bytes during a transfer and retry the handshake after a station restart.

The AS7341 driver checks saturation at the configured integration time. The VL53L1X driver reads corrected signal and ambient rates from separate result registers. The CCS811 driver allows clock stretching and waits for application start. BMP280 exposes temperature and pressure fields; the station offers BSEC calibration for both Bosch gas sensors.

Radio transfers recover missing peers, adapt transmit power during retries and use a bounded wait for late application replies. The station reuses its large-frame buffer and guards package verification against concurrent uploads. V3/V4 restore commanded GPIO levels after light sleep. A failed journal scan resets transient scan state so the next attempt can start cleanly.

Intermediate development builds 40406–40409 included Bosch double-precision compensation and forced-conversion recovery, bounded BSEC I²C waits, large-block OTA, watchdog and recording-journal fixes. This public release includes them and uses a higher release number for nodes already running those builds.

Station and sensor settings use the existing partition layouts. Update the station first. See the [release archive](releases/README.md) for signed packages, upgrade steps and checksums.

## 4.4.5 release — station dashboard and history

- Generate a gzip dashboard at build time and negotiate it per request while
  retaining the identity response, access checks and no-store headers.
- Send optional compact normal-history pages without changing the default API
  or saved data. Load only the chosen window and reuse an existing snapshot
  when extending it, validating the retained boundary before merging.
- Prefetch at most three seven-day pages only when the history is suitable and
  the station is not serving active live sensors or recording transfers.
- Offer year-scale periods and bound chart geometry while retaining raw cursor
  values and full on-demand CSV export. Explain the finite shared retention.
- Add browser, storage, serialization and long-uptime regression checks. These
  changes are included in the complete 4.4.5 release.

## 4.4.5 / 40405 - station and sensor efficiency, 2026-11-09

- Reuse discovery frames across channels, wait for send completion by
  notification and separate station reply dispatch from receive and
  persistence work. Preserve sequence matching and lost-ACK replay.
- Reduce MAX30102 autocorrelation work and battery ADC waits. Invalidate stale
  TMP117 data on I²C failures and wait for a fresh conversion after recovery.
- Stop history reads at the requested snapshot window, use the full pending
  capacity after a sensor type change and preserve archive rows on transient
  I/O errors. Keep OTA state and recording recovery bounded on failure.
- Coalesce streamed dashboard responses, copy only the new live sample suffix
  and expire ThingSpeak jobs with a single queue pass.
- Preserve ESP-NOW protocol V5 and existing partition and data formats. See
  [software tests, target builds and machine-code comparisons](https://github.com/Ans1S/esp32-c3-iot-sensor-board/blob/v4.4.5/Firmware/PERFORMANCE_FOLLOWUP_2026-11-09.md).

## 4.4.4 / 40404 - firmware efficiency release, 2026-11-07

- Main/radio/OTA follow-up: finalize telemetry only at actual send, copy only
  the compatible wire prefix, allocate OTA queues on demand with atomic
  callback publication, reuse checked acquisition snapshots, reuse the sensor
  sector buffer for resume hashing, prefetch station OTA reads with direct-read
  fallbacks, and remove a full registration payload temporary. Add full-slot,
  fault, exact-wire and operation-count checks. See
  [the flow/transfer review](https://github.com/Ans1S/esp32-c3-iot-sensor-board/blob/v4.4.5/Firmware/FLOW_TRANSFER_REVIEW.md) for measured scope and costs.

- Follow-up MCU work preserves exact BME280 compensation while reducing
  software-double operations; defers gyro square root to window readout;
  copies contiguous station live-history runs; validates CRC without a payload
  copy; and drains MAX30102 snapshots in bounded complete-frame bursts.
  See [the MCU follow-up](https://github.com/Ans1S/esp32-c3-iot-sensor-board/blob/v4.4.5/Firmware/MCU_OPTIMIZATION_REVIEW.md) for target machine code,
  unchanged numerical outputs, stack/code tradeoffs and hardware acceptance.

- Reuse an exact integer sliding sum for the MAX30102 centered mean. Preserve
  float residuals, energy accumulation, pulse decisions and recording cadence.
- Read normal-history flush verification sequentially while retaining durable
  synchronization, exact row comparison, CRC/value checks and retryable batches.
- Bound legacy-history gas conversion before narrowing finite extremes or
  unavailable placeholders; retain normal integer truncation.
- Pass packed numeric fields to ArduinoJson as values, avoiding unaligned
  scalar references in recording, status, history and OTA JSON conversion.
- Add numerical equivalence, file-operation/fault and unaligned-record tests,
  reproducible source/ELF inventory tools and a scoped before/after audit.
  See [the audit](https://github.com/Ans1S/esp32-c3-iot-sensor-board/blob/v4.4.5/Firmware/EFFICIENCY_AUDIT.md) for evidence and hardware limitations.

Release 4.4.4 packages include these changes. Earlier packages, protocol V5,
persisted layouts, signing identity, intervals and protection thresholds remain
unchanged. See releases/README.md for installation and validation limits.

## 4.4.3 / 40403 — station and sensor release, 2026-11-06

- Read contiguous normal-history and saved-recording rows sequentially on the
  station. Keep the same snapshot bounds, per-row CRC checks, corrupt-record
  offsets and durable archive acknowledgement behavior.
- Display the complete selected normal-history window before fetching older
  pages in the background. Keep navigation and full CSV export unavailable
  until the retained snapshot is complete; preserve the selected window and
  offer retry if an older page fails.

- Recover V3/V4 recording journals in batches of four consecutive flash
  records. Each record and its commit/acknowledgement state is still checked
  independently; unreadable batches fail recovery without acknowledging data.

This full release also includes the previously local 4.4.2 changes below.
## 4.4.2 / 40402 — local update, 2026-11-06

- Restart a sensor if its acquisition task does not release I2C/rail ownership
  within ten seconds. Startup rechecks battery protection before sensor use.
- Restart the station if an accepted ESP-NOW send never receives its driver
  completion callback. The gateway continues to serialize sends and waits ten
  seconds before recovery; unsaved queued data can be lost on restart.
- Propagate the latest OTA battery measurement to the sensor's protection
  flow. V4 immediately enters its existing 24-hour protection sleep on a low
  or invalid reading during an update, including in live mode.
- Reject out-of-range BSEC output counts before reading its fixed array and
  avoid signed overflow when rounding an extreme BSEC schedule timestamp.
- Parse MAC addresses with bounded hexadecimal fields and reject malformed
  values without partially changing the output. Validate restored OTA identity
  strings before displaying or using them.
- Keep the archive workspace timeout on the 64-bit monotonic clock and make a
  scheduled restart safe when the 32-bit millisecond counter wraps to zero.
- Stop an exceptionally long recording when its 32-bit timestamp range is
  exhausted, preserving the committed prefix and saturating its duration.
- Request the initial dashboard status while configuration is loading. Serve up
  to 512 history or recording rows per request when PSRAM is available, with a
  128-row internal-memory fallback. Older clients retain the 128-row default;
  complete snapshots, cursor validation and full CSV exports remain unchanged.
- Reduce the sensor's yield between successfully acknowledged recording rows
  and avoid a redundant journal lookup. Each row is still confirmed only after
  durable station storage and a verified sensor acknowledgement bitmap write.
- Restore saved recording charts after opening a measurement tile. Explicit
  archive selection takes priority over the previous normal-history view.
  Cache complete chart markup so rebuilding a parent cannot insert an empty
  graph; retain fixed snapshots and cursors during synchronization updates.
- Reject mismatched recording identities and inconsistent page cursors before
  publishing a snapshot. Failed refreshes retain the previous loaded graph.
- Return to the dashboard overview through either the header icon/title or
  the Overview navigation button, clearing the selected detail and layout
  editor. Support mouse, touch, Enter and Space activation of the header.
- Add browser regressions for TMP117 partial recordings, metric/archive
  switching, chart ancestor replacement, cache recovery, malformed pages and
  dashboard home navigation from details and settings.
- Keep device identity beside the sensor name in the detail header, with
  Firmware and Edit aligned right. Wrap the header on small screens and avoid
  duplicating these controls in the lower device information panel.

## 4.4.1 / 40401 — 2026-10-25

- Refresh the compact README with current overview, history, settings, saved
  recording and firmware-update views, plus a concise guide to each workflow.
  Render all examples locally from the embedded pages with fixed demo data.
- Extend local-data exclusions and publication guards to device exports,
  flash dumps and additional authentication files. Preserve release-text bytes
  across checkouts so distributed checksums also work for a fresh clone.
- Expire the station's live ring using a 64-bit monotonic timestamp. A full
  `millis()` wrap cannot revive old samples, and cached contacts or the first
  fresh sample after a long outage cannot reintroduce them. The existing
  one-minute window, sample IDs and recording formats remain unchanged.
- Preserve a reopened dashboard-layout draft when an earlier save completes.
- Show a retryable history timeout while retaining the previous complete
  snapshot. Navigation cancellation remains silent and cannot overwrite the
  selected sensor's state.
- Fix the dashboard status-error handler's obsolete notice-function call so
  a disconnected station reports its error and recovers without a script fault.
- Add interaction stress checks with 19 dashboard nodes, rapid navigation,
  failed/partial history reads, invalid cursors, timeouts and station restart.
  Extend host checks to both board power polarities, allocation failure,
  low-memory recovery, full PSRAM buffers and active-reader CRC faults.

These source corrections retain protocol V5, acquisition/reporting intervals,
SW2 recording, power limits and persistent data formats. This full release
includes all changes listed under 4.4.0 and the sensor fixes from earlier
releases. All three targets use 4.4.1 / 40401. Existing older packages remain
available. No board was flashed or measured during release preparation.

## 4.4.0 / 40400 — 2026-10-25

- Fix precision acquisition and recording replay stalls after long uptime by
  replacing inactive/expired signed retry deadlines with explicit unsigned
  elapsed backoffs. Failed durable recording acknowledgements also back off.
- Use 64-bit monotonic station uptime, sensor contact age and login blocking.
  A millis wrap cannot make an old contact fresh or revive an expired block.
- Pin touch-selected chart samples through pointer leave and status updates;
  retain the original readout when a point leaves the rolling window. Add
  adjacent-sample/clear actions and keep axis labels readable on small screens.
- Start the ThingSpeak upload task only for an enabled valid upload, and wake
  an idle worker through notifications instead of polling an empty queue.
- Add heap fragmentation diagnostics to the status API and document current
  V3/V4/station capacity and mobile interface research in
  [the resource review](RESOURCE_AND_UX_REVIEW.md).
- Make a compact current-readings overview the default. The whole sensor card
  opens details; every measurement tile opens its own history. Save visibility,
  order, column count and spacing on the station under a separate NVS key.
- Remove automatic orange security/cloud setup notices. Keep persistent errors
  visible and make settings, firmware and export explicit detail actions.
- Replace the normal 24-hour/900-point limit with bounded CRC-checked flash
  pages, fair per-node quotas and an adaptive filesystem reserve. Preserve
  TMP117/IMU float precision and separate manual recordings. Import legacy
  environmental history without changing sensor or Wi-Fi configuration.
- Load only the opened sensor's history in fixed pages. Offer longer periods
  and All retained data, reduce only SVG geometry, and keep raw cursor/CSV
  samples. Preserve expanded controls, focus and pinned values during updates.
- Add `station_s3_update` and `upload.py station --application-only` for USB
  application updates without rewriting bootloader or partitions. Normal
  uploads reject inherited full-erasure flags; explicit factory reset remains.

Protocol V5, NVS settings formats, partition layouts, acquisition schedules and
battery-protection policies are unchanged. PCB V3/V4 OTA packages retain the
existing installation signing identity. The station BIN is application-only at
`0x10000`. No device was flashed or measured during preparation.

## 4.3.5 / 40308 — 2026-10-17

Sensor PCB V4 OTA maintenance update for intermittent BME280 read failures.

- Require a valid BME280 forced-conversion sample before replenishing the
  bounded recovery budget. Initialization followed by a failed conversion now
  triggers the existing five-second deep-sleep retry path, including with
  automatic sensor detection. Persistent failures exhaust the three-attempt
  budget and return to the configured interval.
- Add optional Bosch probe and BME280 register/configuration/conversion
  diagnostics. Normal builds keep diagnostic logging disabled.
- Preserve BME280 power gating, BME680 maintenance, recording behavior and V4
  2800/2950 mV battery protection with 24-hour deep sleep.
- Regression tests cover failed conversions, retry exhaustion, valid-sample
  recovery, automatic detection and battery protection during recovery.

The package uses the existing installation signing identity and protocol V5.
The station and PCB V3 distribution remain at 4.3.4; no station update is
required for this sensor correction. This improves recovery latency and does
not establish the electrical cause of the reported intermittent fault.
No hardware was flashed or measured.

## 4.3.4 / 40307 — 2026-10-07

This inventory covers changes after commit `1f690bc` (firmware 4.3.1 / 40304)
and [merged PR #30](https://github.com/Ans1S/esp32-c3-iot-sensor-board/pull/30).
Its merge commit `f05381d` is the base for this release. The unpublished local
4.3.2/4.3.3 packages were intermediate checkpoints; 4.3.4 includes their fixes.

### Main improvements

- **More reliable sensor selection:** search both Bosch addresses for the
  explicitly selected type, release the previous bus/rail before replacement,
  and retry a slow module even after a positive initial mismatch. Three bounded
  startup attempts use five-second deep sleeps and prompt station reports.
  Success restores the configured cadence; V4 battery protection takes priority.
- **MAX30102 signal recovery:** independently adjust red/IR LED current, recover
  weak IR contact signals, permit pulse estimation with dim red, and retain more
  of slow small pulsations. Gain changes require new FIFO frames and a complete
  estimation window. No SpO2 or clinical accuracy claim; SW2 remains required.
- **Stable saved graphs:** wait for synchronization, load the complete selected
  recording before drawing, and retain the graph/cursor during status polling.
  Users can explicitly open an available partial snapshot or reload it. Full
  recording/minute navigation uses cached samples; CSV exports original data.
- **Durable configuration and storage:** acknowledge settings only after
  persistence succeeds, validate migration identities/complete reads, retain
  retryable cache state, preserve nonblank mount failures, and commit reset
  results before acknowledging commands.
- **Clearer station operation:** normal USB updates preserve settings/archives;
  only the factory-reset environment erases flash. Names and motion references
  survive removal/re-pairing. Pending sensor changes do not reuse old values or
  errors. BME280 omits IAQ/gas tiles; setup notices disappear after five seconds.
- **Safer publication:** remap compiler paths before building release binaries,
  withdraw older path-bearing binaries from the current tree, and check staged,
  pushed and historical blobs plus ZIP contents with redacted findings.

### Additional corrections

| Area | Changes |
| --- | --- |
| BME680 | Start periodic learning-state persistence even at accuracy zero; validate restored state/metadata, clear rejected readiness/retained IAQ, require fresh valid IAQ and stable raw heater/gas results, and avoid double clock-wrap adjustment. |
| LSM6DSOX | Reject stale FIFO backlog after long scheduling gaps, retain explicit gaps, validate maximum FIFO counts and reinitialize after bus faults. |
| Live acquisition | Cancel in-flight initialization/read safely on stop/profile changes; use an independent normal cadence and release the rail between normal windows. |
| Battery telemetry | Replace cached battery capability/failure flags together with voltage; keep V4 strict 2800/2950 mV hysteresis and 24-hour protection deep sleep. |
| Sensor settings | Check NVS migration version/identity, partial reads, durable revision/reset ordering and failed reset recovery; clear obsolete pairing snapshots after measurement changes. |
| Recording lifecycle | Freeze duration on first stop, make repeated stops idempotent, use the actual monotonic request time for late UTC anchoring, and match current request sequences for replay ACKs. |
| Recording archive | Serialize complete chunked JSON pages with real ArduinoJson, preserve unreadable/torn tails correctly, deduplicate durable appends and clamp finite extreme values before compact conversion. |
| Station registry | Validate telemetry semantics, preserve durable settings across failed/interleaved writes, remember MAC identities/references independently of pairing slots, and invalidate stale cloud jobs by generation. |
| Radio | Correlate configuration/recording responses with the active sequence and retain bounded recovery, existing V5 environmental lengths and trial-boot handling. |
| HTTP inputs | Require complete bounded decimal input before narrowing MAC/PCB/channel/field/interval/reset settings; reject non-finite and invalid ranges. |
| Browser forms | Preserve discovery drafts/focus; serialize discovery, save and export actions; keep immutable form snapshots and ignore delayed responses after reopening a form. |
| Browser recovery | Retry failed startup configuration, distinguish missing readings from zero, hide invalid IAQ advice, and show storage/connection failures. |
| Charts/export | Retain gaps and exact raw cursor/CSV values, optional display smoothing, readable sparse plots and XYZ overlays; cancel exports without retaining bandwidth reservations. |
| OTA | Use the actual `0x140000` sensor slot limit in manifest/package/browser validation; reject oversized signed images, rejected headers and file-selection races. Preserve the trusted installation key and rollback policy. |
| Release tooling | Supply V3/V4 4.3.4 signed packages and an application-only station image, verified payloads/identities/signatures and SHA-256 checksums; keep local keys/agent files/build outputs ignored. |
| Documentation | Refresh all six public READMEs, precision/recording/timing/power/architecture/OTA guides, reliability and MAX30102 investigations, and publication/change records. Local agent instructions and a project release skill remain unpublished. |
| Regression coverage | Expand to 22 production C++ suites, six real embedded-page Playwright suites, six cryptographic OTA tests, two upload-preservation tests, three library-patch checks and publication-guard regressions. |

### Compatibility and validation

Protocol V5 and the recording layout remain unchanged. Update the station for
dashboard/storage changes and the nodes for driver/recovery changes. Older
layouts still require the [one-time USB migration](RECORDINGS.md#one-time-usb-migration).
The station application is written at `0x10000`; it is not a sensor OTA package
or a factory image. See [current release files](releases/README.md).

The three PlatformIO targets and the documented host/browser/package checks
pass. No board was flashed. Physical accuracy, module replacement, RF/power-loss
behavior, sleep current, cutoff calibration and the reported BME280 low-voltage
hardware failure still require bench measurements. See
[reliability evidence](RELIABILITY_REVIEW.md), [MAX30102 research](MAX30102_REVIEW.md)
and [publication scope and historical limitations](PUBLICATION_REVIEW.md).
