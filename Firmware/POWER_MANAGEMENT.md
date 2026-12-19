# Power management

## Battery conversion and scheduling

The dashboard computes the [charge estimate](station/README.md) from existing
telemetry. It adds no sampling or radio traffic. On both ESP32-C3 targets,
the trimmed sum of twelve 16-bit ADC readings fits in 20 bits. Shifting it
left by 12 before RV32 MULHU extracts the Q20 product directly. Both divider
numerators fit the 32-bit gain product at maximum calibration. Integer division
after the shift preserves the previous nearest-millivolt rounding.

For a positive sleep interval, ceiling division uses one plus the quotient
of the interval minus one. This avoids overflow at the timer limit and uses
32-bit division for normal BSEC and reporting deadlines.

## Wake and acquisition costs

- A paired precision node checks identity at boot and initializes the driver
  in the acquisition task. This skips a discarded LSM6DSOX startup window
  (100 ms settling and 25 ms FIFO fill) or TMP117 reset wait (5 ms).
  MAX30102 discovery reads the part ID without starting the LEDs.
- LSM6DSOX acceleration uses 16 integer and eight fractional root steps.
  MAX30102 checks signal energy before computing lag correlations. Optical
  timestamps share one snapshot time and include processing time once.
- BME280 and BMP280 skip the forced conversion on repeated calibration
  blocks. BME680 and BME688 can advance the retained calibration clock
  without allocating a temporary driver before deep sleep.
- AS7341 reuses oscillator startup from initialization for the first capture.
  VL53L1X polls at 10 ms while ranging, allowing timer Light-sleep when
  permitted. CCS811 recovery reuses the 200 ms power-up wait.
- A failed Wi-Fi start releases transport resources. Live idle sleep requires
  both the SW2 and timer wake sources. Failed setup returns to polling so
  battery checks and button handling continue.

These are changes to software work and requested waits. Measure current
and elapsed time on each board before estimating battery life. Include a
discovery wake, a normal report, a retry, an idle maintenance wake and
a manual recording where supported.

## Default behavior

| Mode | Measurement and radio behavior | Between measurements |
| --- | --- | --- |
| BME280 / BMP280 | Forced measurement with 1x oversampling; battery and radio at the configured report interval | Sensor rail off, Wi-Fi off, ESP32-C3 deep sleep |
| BME680 / BME688 | BSEC ULP maintenance approximately every 300 seconds; V4 checks the battery first on every wake; radio only when a report is due | Sensor rail off and deep sleep until the next maintenance/report deadline |
| CCS811 | Paired nodes keep the rail powered. Report intervals of 60 s or longer use the 60 s pulsed heater, 10–59 s use the 10 s pulse, and 1–9 s use the 1 s drive | Wi-Fi off and timer Light-sleep between reports and battery checks. V4 checks voltage every 10 s during idle waits |
| AS7341 / VL53L1X | Two spectral passes or one range acquisition per normal window | Rail off between windows |
| Battery only | ADC and radio at the configured report interval | Sensor rail off, Wi-Fi off, deep sleep |
| LSM6DSOX | Normal: fresh 100 ms summary after startup at the configured interval. SW2 recording: continuous 104 Hz FIFO acquisition with faster summaries | Sensor rail off between normal windows; CPU and sensor active during manual recording |
| TMP117 | Normal: a fresh eight-conversion result at the configured interval. SW2 recording: the existing one-second cycle | Sensor rail off between normal windows; active during manual recording |
| MAX30102 | SW2-only optical acquisition | Sensor rail off while waiting for a recording |
| Discovery | One frame per visited channel. Ten-second sleeps initially, five-minute sleeps after ten minutes, up to three short sleeps following an enrollment invitation | Deep sleep |
| OTA | Download while awake only when an update is offered; bounded retries and session duration | Return to scheduled operation after completion/recovery |
| V4 battery protection | Below 2.8 V or invalid ADC: no external measurements, one bounded battery reporting window every 24 hours; resume at 2.95 V | Sensor/ADC rails off, Wi-Fi off, deep sleep |

Normal builds run the ESP32-C3 at an 80 MHz base CPU frequency with QIO flash
(keeping the 80 MHz APB clock unchanged for I2C, ADC, timers and ESP-NOW) and
apply a scoped 160 MHz `CpuBoostGuard` only during CPU-bound BSEC2 math and OTA
SHA-256 verification. `SENSOR_DIAGNOSTIC_LOGGING` and `CORE_DEBUG_LEVEL` default
to zero; temporary OTA stage logging is removed. Normal V4 builds enable battery
protection; V3 retains its opt-in policy. See [review, limits and hardware checks](SENSOR_REVIEW.md).

## Energy audit against the preceding repository release

Above the protection threshold, environmental nodes retain their deep-sleep
cadence. `main.cpp` enters live mode for a successfully started LSM6DSOX,
TMP117 or MAX30102 on a provisioned node; SW2 controls manual recording.
`EnvironmentalSensor::end()` releases I2C and turns sensor power off;
`SleepController::deepSleep()` disables all stale wakeup sources, powers down
`XTAL`, `RC_FAST` and `VDDSDIO`, disables Wi-Fi, disables input buffers and
internal pull-ups/pull-downs on RTC GPIOs (GPIO3/GPIO4/GPIO5), explicitly
releases all GPIO holds (`gpio_hold_dis()` / `gpio_deep_sleep_hold_dis()`) so
digital domains do not stay powered in deep sleep, and starts timer deep sleep.
V3/V4 retain their opposite GPIO10 polarities. V4's ADC divider is gated; V3's
divider is physically permanent.

BME680/BME688 maintenance wakes run `readMaintenance()` (skipping untransmitted
320 °C raw-fallback heater pulses if BSEC defers to a future slot) and coalesce
a fresh BSEC ULP reading with an imminent scheduled report (within 15 seconds)
so 600 s and 900 s reporting intervals do not trigger a second wake and second
heater pulse shortly after the BSEC slot. `lowPowerSensorWaitUs()` uses a 4 ms
Light-sleep threshold, handles `ESP_ERR_SLEEP_REJECT` with bounded retries and
avoids multi-millisecond active busy-waiting. On hardware, `AdcReader` performs
at most one bounded re-measurement when a burst shows excessive pin spread
(> 120 mV) or an implausible cell voltage (> 4,350 mV or out of range) without
smoothing genuine readings.

The update functionality does add bounded overhead: a version/offer exchange
at an existing successful reporting contact, and a read of OTA state. It does
not add periodic wakeups solely to poll for updates. The extra five-second
telemetry reply window and 60-second boot guard apply only to an unconfirmed
OTA trial boot. The ten-minute session allowance applies to an actual transfer,
not every wake. Identical battery life to a build without OTA is therefore not
claimed.

BME680 maintenance wakes do not silently increase radio frequency, including
after failed reports. Measurement work has a six-second budget, fetch retries
are bounded, I2C has a timeout, and logical time includes awake and sleep time.
Conversion and ADC settling waits use GPIO-preserving light sleep where safe.
V4's 100 ms divider settling now precedes sensor initialization, including
maintenance wakes, so undervoltage cannot power the sensor first. Live V4
operation checks the battery every ten seconds. V3 retains its overlapping
report-time ADC path. Channel recovery is bounded and is disabled in the
daily battery-protection path.

Existing reporting settings are retained. Selecting one-second reports increases
wake/radio frequency. Dashboard refresh alone does not change a node's saved
report interval. Continuous LSM6DSOX acquisition is intentionally more demanding
than environmental deep sleep, even with a long reporting interval. This
continuous profile applies to SW2 recordings; normal IMU measurements use
independent windows with the rail off between them. One-second normal
motion intervals are supported; manual sessions currently
report every 50 ms for five minutes and every 100 ms thereafter. See
[LSM6DSOX](LSM6DSOX.md) for FIFO limits and history semantics.

## Verification and limits

[Host checks](tests/README.md) cover report scheduling, failed-report cadence,
logical time, measurement budgets, ADC calculations, radio retry bounds and OTA
trial-boot behavior. All three normal targets must build. These tests establish
software behavior; they do not measure current on a physical board.

For a comparable battery test, measure integrated charge per reporting cycle
and deep-sleep current on both revisions with identical battery, sensor,
interval, RF conditions and calibration. Include a no-update contact, offline
station recovery, BME680 maintenance-only wake and an actual OTA separately.
Use the [hardware test plan](HARDWARE_TESTPLAN.md). No measured battery-life
regression or improvement is claimed without those measurements.

## Station behavior

Normal history uses bounded CRC-checked flash pages with shared storage quotas.
Subminute reports are batched in bounded RAM buffers before persistence;
intervals of at least 60 seconds flush immediately. Restart can lose the latest
uncommitted batch, while durable pages remain. The separate one-minute live
ring is volatile, and manual recording archives retain their durable storage
acknowledgements. Radio callbacks hand off persistence to a bounded queue.
ThingSpeak scheduling retains per-channel limits, fair service, bounded retries
and queue expiry. See [storage behavior](RECORDINGS.md) and
[regression checks](tests/README.md); the station is not the battery-powered sensor.


## Bounded startup recovery

A changed measurement configuration is applied at the next node contact and
reprobed after one second. A failed startup permits at most three attempts,
with five-second deep sleep between attempts and early status reports. Each
initialization can power-cycle and reprobe once. Exhaustion restores the normal
schedule; success renews the allowance for a later fault. Successful BME startup
keeps its existing 12 ms path and does not add power-cycle delays. PCB V4 battery
protection takes precedence, keeping the rail off for daily deep-sleep reports.
