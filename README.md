# CSC12 autonomous robotic car

Firmware for the CSC12 robotic car (INF2004): a Raspberry Pi Pico W on a Robo Pico
board, running micro T-Kernel 3 on the professor's `INF2004_ProjectTemplate`. The car
follows a line, reads Code 39 barcodes to choose turns, detects and goes round
obstacles, measures humps with an IMU, and reports telemetry over Wi-Fi/MQTT to a
PC dashboard.

## Repository layout

| Location | What it is |
|---|---|
| `app_program/subsystem1/` | Buddy 1: Wi-Fi/MQTT client, binary telemetry codec and ring, telemetry task |
| `app_program/subsystem2/` | Buddy 2: motor PWM, quadrature encoders, motion control task (sole motor owner) |
| `app_program/subsystem3/` | Buddy 3: IR line following, 2 kHz barcode sampler, Code 39 decoder, line task |
| `app_program/subsystem4/` | Buddy 4: LSM303DLHC driver, heading, hump and lift/inversion detection |
| `app_program/subsystem5/` | Buddy 5: ultrasonic and servo driver, obstacle profiling, obstacle task |
| `app_program/mission_*` | Mission controller: state machine (`mission_fsm.c`), task and lifecycle |
| `app_program/car_*.h`, `car_status.c`, `drv_gpio.*`, `barcode_*.h` | Shared packed types and status words, configuration, pin map, GPIO interrupt dispatcher |
| `app_program/app_*` | Start-up: initialises every subsystem, then starts their tasks together |
| `build_make/`, `config/`, `kernel/`, `device/`, `include/`, `lib/`, `etc/` | Professor's template (build system, kernel, drivers), with the car-specific changes listed under [Changes to the template](#changes-to-the-template) |
| `testing/` | Host tests (`testing/host`), start-up harness and test logs per subsystem; see [testing/README.md](testing/README.md) |
| `testing/cr1/`, `testing/barrc/` | Measurement and checking scripts for Change Requirement 1 and BARR-C |
| `tools/` | PC dashboard, telemetry decoder, network echo helpers |
| `docs/` | CR1 and BARR-C reports, barcode and encoder tuning notes |

Each subsystem's `subsystemN_init()` runs before any `subsystemN_start()`. Each
receiving task creates its own queue, and every task waits at a start gate until
all of them have started. The mission controller sends requests to Buddy 2 and
never drives the motors itself. Ownership, pins and interfaces are in [TEAM.md](TEAM.md).

## Build

You need GNU Make, `arm-none-eabi-gcc` and Pico SDK 2.2.0 with its TinyUSB and
CYW43 submodules (WSL Ubuntu on Windows, as in the professor's setup).

```sh
cd build_make
make NET=lwip MQTT=1 PICO_SDK_PATH=<path-to-pico-sdk> -j8          # the car
make TEST=1 NET=lwip MQTT=1 PICO_SDK_PATH=<path-to-pico-sdk> -j8   # on-target test image
```

The car image is `build_make/mtk3pico_smp0_usb_cdc_wifi_lwip_mqtt.uf2`; the test
image has `_test` added. Without `NET=lwip MQTT=1` the image has no networking
(`mtk3pico_smp0_usb_cdc_wifi.uf2`).

Before building with MQTT, copy `config/wifi_secrets.example.h` to
`config/wifi_secrets.h` and set your SSID, password, broker address, port and
client ID. That file is ignored by git: never commit it, and do not share a built
`.uf2`, which contains the password.

Differences from the template's defaults, all deliberate:

- **SMP=0 (single core).** The packed shared words and the GPIO interrupt dispatcher
  assume one core; `SMP=1` is rejected at compile time.
- **1 ms kernel tick**, because line sampling runs every 5 ms.
- **USB console only.** UART and crash-report builds would take encoder pins GP0/GP1
  and are rejected by the pin checks.

`TEST=1` creates the queues and runs every subsystem's checks at power-up, printing
one `[TEST] <ID> PASS|FAIL` line each. It does not start the car's hardware or tasks.

## Changes to the template

Everything else under `build_make/`, `config/`, `kernel/`, `device/`, `include/`,
`lib/` and `etc/` is exactly as the professor supplied it.

| File | Change | Why |
|---|---|---|
| `build_make/makefile` | Adds the `app_program` folders to the include path | Subsystem headers are found by name |
| `build_make/pico_rp2040.mk` | `SMP ?= 0`; `SMP=1` stops the build | See the single-core note above |
| `config/config.h` | `CNF_TIMER_PERIOD` 10 -> 1 ms | 5 ms line sampling needs a finer tick |
| `config/config_device.h` | I2C driver enabled | The LSM303 IMU is on I2C |
| `device/i2c/sysdepend/rp2040/i2c_cnf_sysdep.h`, `i2c_rp2040.c` | I2C0 on GP16/GP17; I2C1 unused | Wiring; I2C1's default pins are the encoder and echo pins |
| `include/sys/inittask.h` | Initial task stack 1 KB -> 4 KB | Start-up and bench code |
| `lib/liblwip/sysdepend/pico_rp2040/lwipopts.h` | MQTT send buffer 256 -> 1024 B | A Wi-Fi stall over about 0.4 s made publishes fail |
| `lib/libwifi/sysdepend/pico_rp2040/cyw43_utk.c`, `cyw43_utk_kernel.c` | The radio service polls the car's MQTT client (`car_net_poll`) instead of the template's demo client | The car's client owns reconnect timing and the topics above |

## Running with the dashboard

Start an MQTT broker on the PC, then:

```sh
python tools/dashboard.py --broker <broker-ip>
```

and open `http://localhost:8080`. MQTT topics (all binary):

| Topic | Direction | Payload |
|---|---|---|
| `robot/telemetry` | car to PC, 10 Hz | 21-byte frame: states, speeds, encoders, sensors, faults |
| `robot/status` | car to PC, 1 Hz | 9-byte heartbeat |
| `robot/cmd` | PC to car | 3-byte command |
| `robot/barcode/map`, `robot/barcode/map/status` | both | 3-byte barcode mapping (below) |

`python tools/telem_decode.py` decodes saved frames. Byte layouts are in
[docs/CR1_DATA_REPRESENTATION.md](docs/CR1_DATA_REPRESENTATION.md).

### Barcode mapping from the PC

The Code 39 decoder supports every uppercase letter **A-Z**, including forward
and reverse scans. The four character-to-movement assignments are configured at
runtime through MQTT; no movement characters are assigned at boot.
Print single-character samples using the supplied [TEC-IT Code 39 generator](https://barcode.tec-it.com/en/Code39).

1. Run `python tools/dashboard.py --broker <broker-ip>` and open `http://localhost:8080`.
2. Enter the instructor's four distinct uppercase letters in **Left**, **Right**,
   **Straight**, and **U-turn**, then click **Apply mapping via MQTT**.
3. Wait for **Car confirmed** to show the requested mapping, then start the run.

| Topic | Payload | Behavior |
|---|---|---|
| `robot/barcode/map` | Exactly three bytes: four 5-bit letter codes (A=1 … Z=26) for left, right, straight, U-turn, MSB first, then 4 zero bits (e.g. QHMX = `8A 1B 80`) | Applies the complete mapping atomically; rejects duplicates, codes outside A-Z, nonzero padding, and incorrect lengths |
| `robot/barcode/map/status` | The applied mapping in the same 3-byte format, or three zero bytes when unconfigured | Car confirmation, published after a valid update and on MQTT connection |

For example, `QHMX` means Q=left, H=right, M=straight, X=U-turn. This is only an
example, not a firmware default. Mapping messages and confirmations use QoS 1;
the dashboard publishes without retention. Mapping lasts until replaced or the
car reboots; configure it again after reboot. Direct publishers must also avoid
retention to prevent an old mapping from being reapplied on reconnection.

Physical scans use the runtime lookup. Valid unassigned
letters are still decoded and reported, but cause no movement instruction.
Existing junction timing, motion control, obstacle handling, pause and emergency
stop logic are unchanged. An instruction already pending at a junction keeps its
original movement if the mapping changes; subsequent decodes use the new mapping.
The dashboard's Barcode/Last nav command telemetry reports the physical scanner;
**Last sent** shows remote command publications, not execution acknowledgements.
The car and the dashboard must both come from this repository: the 3-byte map
replaced an older 4-letter text format, which the car now rejects. Normal
`NET=none MQTT=0` builds cannot receive a mapping.

## Tests

Host tests run on a PC (WSL or Linux) with no hardware:

```sh
make -C testing/host run                   # everything
make -C testing/host test_s3               # one buddy's tests (test_s1 .. test_s5)
make -C testing/host test_mission          # mission controller
python3 testing/integration/verify_startup.py --cc gcc --output /tmp/startup
python3 tools/telem_decode.py --selftest
python3 testing/host/test_dashboard_barcode.py   # needs: pip install paho-mqtt
```

The Makefile uses AddressSanitizer and UndefinedBehaviorSanitizer by default. On a
compiler without them (for example MinGW on Windows) add `SANITIZERS=`.

Current results on `main`:

| Test | Result |
|---|---|
| Codec and status words (`test_foundation`) | 48 passed |
| Logic of every subsystem and the mission controller (`test_car_logic`) | 5 027 passed |
| Barcode capture, MQTT mapping, network recovery | all pass; 37 recovery checks |
| On-target checks run on the PC (`test_on_target`) | 28 passed |
| Start-up scenarios (`verify_startup.py`) | 27 passed |
| Firmware build, normal and `TEST=1` | both build |

Host tests check logic only. They cannot check wiring, motor accuracy, stop
latency or real timing; those need test runs on the car, recorded under
`testing/` as described in [testing/README.md](testing/README.md).

## Change Requirement 1: minimum-bit data

Every state, fault, queue message, shared status word and MQTT payload is stored
in the fewest bits that hold its range:

- states in 2-3 bits;
- 13 faults as one bit each;
- every queue message in one 32-bit word;
- MQTT telemetry, heartbeat, command and barcode map in 21, 9, 3 and 3 bytes.

`_Static_assert` checks in the code stop the build if a field outgrows its width.
Compared with one `int` per field and JSON payloads, the covered data uses 2 834 B
instead of 12 736 B (-78 %), and a telemetry frame is 21 B instead of 239 B.

Full data table, RAM and timing measurements, and the reasoning for what is
deliberately not packed: [docs/CR1_DATA_REPRESENTATION.md](docs/CR1_DATA_REPRESENTATION.md).
Re-run the measurements with `testing/cr1/measure_cr1.sh <firmware.elf>`.

## BARR-C:2018 coding standard

`app_program/` follows BARR-C:2018 except for the items below. The professor's
template code is not changed to follow it. Check with:

```sh
python3 testing/barrc/barrc_check.py . build_make/build.log
```

where `build.log` is the output of a firmware build, so that the checker uses the
real compile flags.

**Fixed (0 findings):**

- layout: line length, braces, one statement per line, tabs, line endings, end-of-file comments;
- names: length, case, `g_`/`p_`/`b_` prefixes;
- constant on the left of `==`, final `else`, one declaration per line;
- a header for every `.c` file;
- a `/* Cast: ... */` comment justifying every cast;
- no signed/unsigned conversion warnings with `-Wconversion -Wsign-conversion`.

The layout and naming fixes leave the firmware byte-identical.

**Still open, and why:**

| Rule | Count | Why it is left |
|---|---|---|
| 6.2.a functions over 100 lines | 28 (worst: `mission_step` 745 lines) | These are the state machines tuned on the track. Splitting them changes code structure, so it needs care and a test run on the car. It is planned one subsystem at a time, each split checked against the host tests. |
| 8.2.b `if` nested over two levels | 43 (31 in `mission_fsm.c`) | Inside the same long functions; fixed together with 6.2.a. |

**Deliberate deviations** (most are only "preferred practice" in BARR-C):

| Rule | Count | Reason |
|---|---|---|
| 1.1.a C99 | - | Built as gnu11: `_Static_assert` (C11) enforces the CR1 field widths |
| 1.7.d `continue` | 21 | Each skips one invalid sample at the top of a loop |
| 4.2.c `extern` in headers | 14 | The CR1 shared status words, declared once in `car_status.h` / `car_ipc.h` |
| 6.2.c several `return`s | 72 | Guard clauses at function entry |
| 6.3.a function-like macros | 6 | Needed in `_Static_assert`/array sizes, or for `__FILE__`/`__LINE__` in test macros |
| 5.2.c `char` | 7 | Holds a decoded barcode letter, which is text (checker false positive) |
| 1.3.b brace | 1 | A designated initialiser's closing brace, as formatted by clang-format |

Details with file and line: [docs/BARR_C_COMPLIANCE.md](docs/BARR_C_COMPLIANCE.md)
and `testing/barrc/logs/2026-11-24_barrc_check.txt`.

## Not yet verified on the car

- A full course run with this firmware: barcode turns using a mapping sent from the
  dashboard, an obstacle bypass, a hump, and telemetry on the dashboard.
- Motor, encoder and line-sensor calibration on the floor.

## Windows: compiler temporary directory

If a build reports `Cannot create temporary file` under `C:/WINDOWS`, set a
writable temporary directory in the build terminal first:

```sh
mkdir -p /c/Users/<you>/pico/build-tmp
export TMPDIR="C:/Users/<you>/pico/build-tmp"
export TMP="$TMPDIR" TEMP="$TMPDIR"
```
