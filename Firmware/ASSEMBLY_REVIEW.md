# Firmware assembly and storage review · 2026-12-13

The comparison starts from the local 4.4.11 worktree at the beginning of
this review, including the pending power, driver and dashboard changes.
The released binaries are a different baseline. Both builds used PlatformIO
Espressif 32 55.3.311, Arduino 3.3.11 and Espressif GCC 14.2.0 (20260121).
The projects retain their existing CPU frequencies, C++ settings, partition
layouts, wire protocol V5 and storage formats.

## Build results

| Target | PlatformIO flash before | Flash after | Change | Static RAM in both builds | Application file before → after |
|---|---:|---:|---:|---:|---:|
| ESP32-S3 station | 1,687,586 | 1,686,418 | −1,168 | 78,788 | 1,717,440 → 1,716,304 |
| ESP32-C3 V3 | 1,101,847 | 1,101,691 | −156 | 45,116 | 1,135,648 → 1,135,552 |
| ESP32-C3 V4 | 1,102,715 | 1,102,559 | −156 | 45,116 | 1,136,592 → 1,136,496 |

All sizes are bytes. PlatformIO reports section usage. The application file
includes image metadata and alignment. Static RAM excludes dynamic allocations
and stack usage during execution.

## Linked code

The source inventory covers every line in the three maintained runtime
`src` and `include` trees, including embedded page text. The baseline contains
21,371 lines across 95 files. The revised tree contains 21,331 lines across
96 files, with 827 C++ definitions including lambdas and 593 embedded
JavaScript definitions. JavaScript runs in the browser. The scan associates
9,670 revised source lines with instructions on at least one target. Other
lines include declarations, comments, data, conditional code and expressions
with no individual debug location. Compiler optimization can merge, inline or
discard functions and assign multiple statements to one location.

| Target | Distinct project code addresses before → after | Static instructions before → after |
|---|---:|---:|
| Station | 380 → 381 | 53,065 → 52,552 |
| V3 | 234 → 235 | 19,574 → 19,556 |
| V4 | 236 → 237 | 19,852 → 19,834 |

These are static listings from final ELF files. Match GNU `nm -S -C -l`
text and weak symbols to maintained source paths, collapse aliases by start
address, then count decoded `objdump -d -l -C` instructions inside each
symbol's byte range, excluding data directives. The existing
[inventory](tools/firmware_inventory.py) and [ELF tool](tools/elf_metrics.py)
provide source definitions and raw symbol data. Raw label counts can include
aliases, directives and padding. No library source, closed Bosch algorithm
or SDK routine was rewritten. The automatic scan covers more code than the
manual review, which focused on the following paths.

| Function | Static instructions before → after | Local stack reservation before → after, bytes |
|---|---:|---:|
| S3 RecordingArchive::read | 591 → 383 | 1,104 → 512 |
| S3 RecordingArchive::append | 717 → 684 | 560 → 432 |
| S3 PagedHistory::read | 571 → 365 | 960 → 928 |
| S3 PagedHistory::flushNode | 624 → 468 | 1,024 → 992 |
| S3 PagedHistory::flushDue | 84 → 62 | 48 → 48 |
| S3 appendScaledFloat | 330 → 217 | 64 → 64 |
| S3 validatePacket | 64 → 44 | 48 → 48 |
| C3 validatePacket | 68 → 58 | 32 → 48 |
| C3 Lsm6dsoxDriver::poll | 408 → 373 | 240 → 240 |
| C3 Lsm6dsoxDriver::read | 216 → 236 | 64 → 64 |
| C3 correlateInt25 | 153 → 145 | 96 → 96 |
| C3 Journal::begin, main body | 372 → 384 | 832 → 848 |
| C3 Journal::append | 167 → 181 | 192 → 192 |

The stack column comes from the function entry instruction and excludes
callees. For example, the station archive reader changes from
`entry a1, 0x450` to `entry a1, 0x200`. The history reader delegates row
acceptance to a new 38-instruction helper with a 32-byte frame. Archive
validation also shares a helper. Static reductions cannot predict total
call-chain stack use, instruction executions, clock cycles or energy.

## Changes and tradeoffs

- **Recording recovery and writes on V3/V4.** A 512-byte buffer now holds
  16 temperature, eight motion or four optical records. Two full pages
  require 18 flash reads for each type, previously 66, 34 and 18. Empty
  slots skip record construction. A record must match the page width before
  its CRC can qualify it for recovery. The journal remembers the last
  successful append page and checks its width, space and usability before
  bypassing the page search. Reopening resets the hint. The extra checks
  increase static code size. Commit and ACK bitmap readbacks remain in place.
- **Station recording archive.** Read at most 4,096 packed bytes into the
  unused end of the caller's output batch and expand forward. This removes
  the separate 4,096-byte allocation and 512-byte fallback array. The
  returned count defines the valid prefix. For 100 motion rows, the old
  successful heap path needed four data reads and the new path needs two,
  plus the header and tail in both cases. An older replay uses the already
  validated binary-search match. The read path rejects a different session.
- **Station normal history.** New and existing pages share one write,
  durable flush and verified readback path. A 512-byte streaming buffer
  handles 11 environmental, 12 extended, 16 temperature or eight motion
  rows. Full-page and PSRAM reads retain separate storage and share the same
  acceptance checks. One 80-row environmental fallback read dropped from
  ten to eight file reads. The station keeps running after a detected
  directory or page I/O error during startup, with normal history unavailable
  until a successful reinitialization. It avoids publishing an incomplete
  index. A genuine torn tail still permits recovery of a verified prefix.
  Appending refuses to extend a file shorter than the committed position.
- **Motion.** Accumulation and the integer norm share one axis loop. Clear
  gyro peak candidates stay in raw form until readout. Near ties retain
  the original float ordering. The extra work in readout replaces repeated
  scaling of successive clear winners. The unused motion snapshot is gone.
  Both the target and host now exercise 18-word FIFO bursts. Only the test
  burst size changed. Explicit and automatic IMU discovery share a bounded
  probe. Tests compare 130,566 signed gyro vectors in 1,024 windows and
  include separate near ties, overrun and short-burst cases.
- **Optical sampling.** One clock sample dates the FIFO metadata snapshot.
  The correlation denominator reuses the full integer energy and subtracts
  edge squares. This takes 102 additional squares per accepted window instead
  of 340, with the same cross products. All 883,200 lag values across
  19,200 windows matched an independent full integer calculation. Older
  floating-point comparison routines now live in the tests.
- **Radio and battery.** Validate lengths before copying a potentially
  unaligned header once into aligned local storage. CRC chaining and packet
  bytes are unchanged. The portable ADC high-word product emits the same
  RV32 `mulhu` as the earlier inline assembly on both boards. The trimmed sum
  fits 20 bits. Both host and device now use one expression. The 2,800 mV
  cutoff, invalid-ADC behavior and 2,950 mV recovery remain unchanged.
- **Station JSON, identity and migration.** Live integer fields use the
  32-bit formatter, literal keys carry their lengths, and fractional digits
  are written in pairs. Rounding just the fractional part prevents changing
  integral odd scaled values such as −16.765625 at six decimals. Only the
  serialized output changes for those cases. The new tests exercise 57,351
  value/precision combinations. MAC addresses and OTA build prefixes use
  fixed hex digits, eliminating eight formatted writes per build prefix.
  History migration uses the bucket quotient directly. Some callers grew,
  including the live JSON handler (1,524 → 1,543 instructions).

## Verification and limits

All three production builds succeeded. All 38 host suites passed normally
and with undefined-behavior and float-cast sanitizers. The new history cache
suite exercises the ESP-specific branch using heap and filesystem substitutes.
The protocol suite checked 940 packets and 125,020 single-byte corruptions.
All eight Python checks and 16 browser suites passed. Browser tests use
mock API responses. The embedded dashboard itself was unchanged in this pass.

The tests also cover the Bosch forced and ULP paths, CCS811, distance and
spectral drivers, precision windows, SW2 sessions, deep sleep, provisioning,
radio retries, OTA resume, station settings, cloud scheduling, history
pagination and CSV snapshots. Unchanged paths have no claimed speedup.
The reference hardware guidance is Espressif's
[ESP32-C3](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/api-guides/performance/speed.html)
and [ESP32-S3](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-guides/performance/speed.html)
performance documentation.

No board was flashed. Follow the [hardware plan](HARDWARE_TESTPLAN.md) for
radio timing, current, rail behavior, sensor accuracy and power-cut recovery.
Measure task stack high-water marks during journal recovery, simultaneous
RF and history traffic and low-memory exports. Compare repeated cycle counts
on the same core and hardware before drawing timing or battery-life conclusions.

## ESP-NOW follow-up · local 4.4.12 / 40412

This second comparison starts at the **after** column above. It includes
the version change. No device was updated.

| Target | Flash before → after | Static RAM | Final application bytes |
|---|---:|---:|---:|
| ESP32-S3 station | 1,686,418 → 1,686,398 | 78,788 | 1,716,320 |
| ESP32-C3 V3 | 1,101,691 → 1,101,739 | 45,116 | 1,135,600 |
| ESP32-C3 V4 | 1,102,559 → 1,102,607 | 45,116 | 1,136,544 |

The automated source inventory covers 21,327 lines across 96 files, 828 C++
definitions including lambdas, and 593 dashboard JavaScript definitions.
Debug locations map 9,666 distinct lines to instructions on at least one
target. Inline functions can share locations. Browser code has no MCU
instruction sequence of its own. Comparing ordered mnemonics gives 222
unchanged and 13 changed sequences on V3, 224 and 13 on V4, and 320 and
61 plus one new symbol on S3. Equal mnemonics can have different operands.
Link layout and alignment also affect disassembly. Manual review was selective.

| Linked function | Static instructions before → after | Effect |
|---|---:|---|
| C3 begin | 61 → 60 | Skip the broadcast peer on paired wakeups. Discovery still creates it on demand. |
| C3 receiveCallback | 235 → 233 | Reject nonpositive lengths. Write all response fields without clearing the entire slot first. Config CRC remains in the consumer. |
| C3 sendFrame | 45 → 54 | Retry one rejected enqueue after 5 ms. Keep both release fences. |
| C3 tryChannel | 331 → 340 | Check for late replies before reconfiguring. Use the existing live failure count for the next new sample. |
| C3 otaExchange | 280 → 274 | Wait for send completion before retuning. Late replies during jitter do not raise the stored power. |
| C3 otaExchangeLarge | 217 → 217 | Same ordering guarantee before retuning. |
| S3 ensurePeer | 169 → 98 | Fast path stack frame drops from 336 to 80 bytes. |
| S3 pruneObsoletePeers | new → 72 | Only on a full table. Adds 304 stack bytes to the caller on that path, 384 combined versus 336 previously, excluding callees. |
| S3 updateTxPowerLocked | 140 → 133 | Only look up levels on transitions. Ignore interrupted signal streaks. |

After a live MAC failure the next sample requests 1 Mbps and a 3 dBm
increase per consecutive failure, capped by the existing driver limit.
Successful delivery or an application reply resets the streak. A missing
application reply alone after MAC delivery does not escalate. The station
retains its 1 Mbps reply rate. Lower rates and higher power can increase
airtime and energy per frame. Measure successful samples per joule, packet
loss, response latency and received signal at fixed distances before
claiming a net improvement. No simulated time is a physical RF measurement.

Both host configurations passed all 38 suites, including simulated driver
memory pressure, delayed ACKs, live power steps, peer eviction and interrupted
RSSI streaks. Eight Python and 16 browser suites passed. Both previous
4.4.11 packages matched the tagged files and verified against the installation
public key. The 4.4.12 signed payloads match the final builds byte for byte.

## Callback and serialization follow-up · local 4.4.13 / 40413

Baseline is the local signed 4.4.12 build. The V5 protocol, partition layout,
sensor timings, V4 battery gates and radio retry windows are unchanged.

| Target | PlatformIO flash before → after | Static RAM | Final image bytes |
|---|---:|---:|---:|
| ESP32-C3 V3 | 1,101,739 → 1,101,839 | 45,116 | 1,135,680 |
| ESP32-C3 V4 | 1,102,607 → 1,102,707 | 45,116 | 1,136,624 |
| ESP32-S3 | 1,686,398 → 1,685,914 | 78,788 | 1,715,840 |

The baseline inventory has 854 linked project symbols. The review used
per-symbol instruction profiles, condensed branch and call sequences,
and selected full disassemblies. For 226 V4 symbols the ordered mnemonics
match their V3 counterparts. The same mnemonics can have different operands,
especially GPIO levels and addresses. This is not a complete manual audit of
all operands or inlined code. Browser JavaScript runs on the client.
The final inventory has 853 linked project symbols and 21,317 source lines.

| Function | Static instructions before → after | Local stack frame in bytes |
|---|---:|---:|
| C3 sendCallback | 132 → 91 | 320 → 16 |
| C3 waitForAuxiliarySend | 57 → 49 | 32 → 32 |
| C3 waitForTelemetrySend | 53 → 48 | 48 → 48 |
| C3 tryChannel | 340 → 337 | 128 → 128 |
| C3 recordingExchange | 217 → 214 | 128 → 128 |
| S3 appendRecordingPointJson | 972 → 936 | 288 → 288 |
| S3 appendScaledFloatLarge | 208 → 142 | 112 → 64 |
| S3 appendUnsigned | 71 → removed | 80 → removed |

The C3 disassembly now loads immutable completion markers from flash.
FreeRTOS still copies each full queue item. All six callback fences remain.
Four variable wait conversions no longer emit DIVU at 1 kHz. The discovery
channel remainder remains intentional. Other tick rates use the RTOS macro.

The S3 now orders the operands before subtracting ages. A 32-bit timestamp
and a 16-bit age have a difference in the range −65,535 through 4,294,967,295.
The serializer writes the sign separately. Tests compare all 65,536 ages at
five timestamps with signed 64-bit reference output and reject short buffers.
Large float export keeps the original double rounding and uses the existing
clamp to bound the integer part. Tests cover both signs at and beyond the
clamp for zero through six fractional digits.

Both signed sensor payloads matched the final application binaries. The
installation public key verified the 4.4.11 and 4.4.12 predecessors. No
hardware upload or RF, current or task high-water measurement was performed.

## Shared I2C transactions and station API · local 4.4.14 / 40414

The baseline is the local signed 4.4.13 build. Flash is the PlatformIO
section total. The image column includes application metadata and padding.

| Target | Flash before → after | Static RAM | Final image bytes |
|---|---:|---:|---:|
| ESP32-C3 V3 | 1,101,839 → 1,101,567 | 45,116 | 1,135,360 |
| ESP32-C3 V4 | 1,102,707 → 1,102,435 | 45,116 | 1,136,304 |
| ESP32-S3 | 1,685,914 → 1,679,922 | 78,788 | 1,709,136 |

The first C3 experiment inlined the checked transactions, adding 104 bytes
per board. A shared implementation with a runtime bus reference saved 196
bytes but introduced virtual calls. Binding Wire at compile time saved 272
bytes per board relative to 4.4.13. The final C3 register-select helpers use
direct calls for beginTransmission, write, endTransmission and requestFrom.
The common byte reader still uses an indirect read. The IMU read wrapper
loads the address at offset 0 and jumps to the shared implementation. The
precision driver uses offset 1. Wrapper size alone excludes the shared code.

Failure to queue a register byte ends the transaction with STOP and skips
requestFrom. A failed value write returns failure even when endTransmission
succeeds. The normal read still uses a repeated start. Host tests inject
both write failures and then confirm subsequent transactions work.
Board-specific sensor power remains active-high on V3 and active-low on V4.
The V4 comparison operands retain 0xaf0 and 0xb86 (2800 and 2950 mV).

The station route table uses static storage and one callback type. The loop
captures a pointer to a table entry, preserving its lifetime. WebPortal::begin
decreased from 7,070 to 2,700 bytes. Each routed call now dispatches through
a member pointer. A separate local C++ harness compiled the old and new
registration code against a mock server. All 26 path/method bindings and
104 authentication and CSRF combinations matched. This does not measure
real HTTP latency. Enrollment and multipart OTA remain separate.

### Disassembly scope and correction

Generic Xtensa objdump decoded the S3 instruction word 622280 as EXCW.
The ESP32-S3 tool decodes SALTU a2, a2, a8. Both S3 listings for this
comparison were regenerated with xtensa-esp32s3-elf-objdump. Older Xtensa
instruction counts above are historical estimates. ELF sizes are unaffected.
Linear disassembly can decode padding as instructions. A secondary S3 pass
restarted decoding at direct branch destinations missed by the linear listing.
Indirect jumps and external SDK routines are outside that pass.

| Target | Linear listing rows before → after | Final symbols | Operand review recorded | Remaining or partial |
|---|---:|---:|---:|---:|
| V3 | 19,516 → 19,423 | 236 | 92 | 144 |
| V4 | 19,794 → 19,701 | 238 | 93 | 145 |
| Station | 52,386 → 50,741 | 381 | 127 | 254 |

The operand comparison covers maintained project symbol ranges with aliases
collapsed. Manual inspection covered short listings through 26 rows and
selected power and I2C functions. The 312 reviewed symbols are a subset.
The 543 remaining symbols need further manual inspection. The automated
comparison cannot establish semantic equivalence, runtime speed or energy use.

All 38 host suites passed normally and with sanitizers. The eight Python
checks, 16 browser suites and three production builds passed. Both signed
payloads matched their final binaries. The installation key also verified
the preceding 4.4.11, 4.4.12 and 4.4.13 packages. No hardware was flashed.

## Local build 4.4.15

This comparison uses local 4.4.14 as its baseline. All 543 previously open
symbols have individual manual instruction and operand review notes. These
cover 18,248 RISC-V rows on V3, 18,489 on V4 and 45,967 Xtensa rows on the
station. The additional 3,986 station rows unique to linear decoding were
reviewed separately because padding can decode as apparent instructions.
The local ledger retains the original target, symbol, starting address,
listing digest and decision. The earlier 312 reviews remain separate.

| Target | Flash bytes | Static RAM bytes | Application bytes | Project instruction rows |
|---|---:|---:|---:|---:|
| Station S3 | 1,679,922 → 1,653,814 | 78,788 → 77,820 | 1,709,136 → 1,683,088 | 47,666 → 40,857 |
| Sensor V3 | 1,101,567 → 1,097,503 | 45,116 → 45,116 | 1,135,360 → 1,131,648 | 19,423 → 18,253 |
| Sensor V4 | 1,102,435 → 1,098,423 | 45,116 → 45,116 | 1,136,304 → 1,132,688 | 19,701 → 18,536 |

The final automated comparison checks instruction bytes against both ELF
images per target, direct intra-function branch destinations and listing
differences, including new symbols. There are 421, 247 and 250 distinct
final project addresses respectively. S3 decoding restarted at 285 direct
targets missed by linear decoding. Indirect jumps, SDK internals and data
embedded in code require separate analysis. Selected final paths received
additional manual inspection. The full manual pass applies to the original
543 entries. The counts use symbol ranges attributed to project files and
exclude code inlined into other libraries. Maintained runtime source and
header files went from 21,286 to 21,017 lines.

### Effects and trade-offs

- The packet builder now uses five aligned word stores at offsets 28 through
  44 and copies the 171-byte V5 suffix once. It emits 107 / 108 instructions
  versus 219 / 220 for the old V3 / V4 builder. Caller setup work can change.
  Only the packed base packet reaches the transport. Retry, age and exact
  wire tests include all three lengths and 169 discovery combinations.
- The station power controller now uses the current runtime directly.
  Its symbol shrank from 345 to 239 bytes. The retry logic checks for a
  late reply during backoff before increasing power. The V4 low battery
  and recovery thresholds still compile to 0xaf0 and 0xb86.
- Station frame reservations fell from 1,168 to 816 bytes for telemetry
  reception, 480 to 224 for paged append and 288 to 112 for recording
  point JSON. Sensor journal startup dropped from 848 to 704 bytes.
  The two status functions occupy 6,798 bytes together versus 7,546.
  Their nested frames reserve 304 + 256 bytes versus 400 in the old
  function. This trades more stack on that path for smaller code.
  The unrolled pulse correlation function grew from 386 to 530 bytes per
  sensor to reduce loop overhead.
- History and recording pages use bounded chunk writers with an internal
  fallback. Binary live batches reuse the snapshot buffer. Tests cover
  short writes, page boundaries and truncated buffers. The status fixture
  compared 5,632 combinations with the prior serializer.
- Latest telemetry restoration uses one bounded file read. Two legacy
  layouts both occupy 200 bytes. A valid timed CRC takes precedence.
  Otherwise the older raw feedback layout remains eligible. These formats
  cannot reliably distinguish every corrupted timed record from raw data.

All 38 production host suites passed normally and with sanitizers, along
with eight Python checks, 16 browser suites and three PlatformIO builds.
The local route harness checked 27 bindings and 108 authorization decisions.
Static counts do not measure execution time or maximum stack depth. RF
range, current draw, airtime, physical sensor accuracy and power-cut behavior
require hardware tests. No device was flashed.

## Release 4.4.16 / 40416

This release builds on local 4.4.15 with full ELF-guided optimization, dead-code
removal and zero-DOM status streaming across all three targets.

| Target | PlatformIO flash (4.4.15 → 4.4.16) | Static RAM | Application image | Div/Rem sites | Soft-arith sites |
|---|---:|---:|---:|---:|---:|
| Station S3 | 1,653,814 → 1,640,058 (−13,756) | 77,820 | 1,669,264 | 32 → 15 (−17) | 0 → 0 |
| Sensor V3 | 1,097,503 → 1,097,907 (+404) | 45,356 | 1,132,416 | 17 → 13 (−4) | 144 → 116 (−28) |
| Sensor V4 | 1,098,423 → 1,098,787 (+364) | 45,356 | 1,133,408 | 17 → 13 (−4) | 144 → 116 (−28) |

### Key verified assembly improvements

- **Zero-DOM `/api/status` streaming (`station_s3`):** `appendSensorStatus`
  shrank from 4,426 to 2,732 bytes (−1,694 B) and `sendJsonStatus` from 2,371
  to 1,530 bytes (−841 B), eliminating per-second PSRAM ArduinoJson DOM
  allocations and double traversal (`measureJson` + `serializeJson`).
- **Dead-code & template cleanup (`station_s3`):** Removing unreachable legacy
  HTTP/runtime history paths, the unused `bin-v1` route, dead `saveHistory`,
  small-array `std::sort` templates, and 91 temporary `String` allocations in
  `sendJsonResult` reduced linked project code from 115,278 to 105,685 bytes
  (−9,593 B / −3,541 instructions).
- **Stack frames:** `EspNowGateway::handleTelemetry` dropped from 816 to 464 B
  (`entry a1, 0x1d0`), `filesystemPartitionErased` fallback from 1,024 to 256 B,
  C3 `setup()` from 656 to 384 B, `reportBatteryAndSleep()` from 512 to 304 B,
  `checkOta()` from 576 to 288 B, `clearForReset()` from 560 to 176 B, and
  `LiveAcquisition::loop()` from 672 to 448 B.
- **RV32IMC arithmetic & concurrency:** Exact IEEE-754 integer-order helpers
  (`float_bits.h`) eliminated 27 soft-FP comparison sites and `usToMs(usToMs())`
  removed the sole 64-bit `__udivdi3`. Total RV32 `fence` sites on V4 dropped
  from 99 to 60 (−39%).

All 38 sanitized host C++ suites, all 8 Python suites, all 3 PlatformIO
production builds, signed OTA verification (4.4.16 and prior 4.4.11 packages),
byte-for-byte payload checks and `check_publication.py` (0 findings) passed.
No board was flashed; physical RF, power, accuracy and soak checks follow
[HARDWARE_TESTPLAN.md](HARDWARE_TESTPLAN.md).
