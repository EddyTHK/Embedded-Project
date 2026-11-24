# CSC12 autonomous robotic car

Recovered application reorganised onto the professor-provided
`INF2004_ProjectTemplate-main` GNU Make / micro T-Kernel foundation.
Recovery baseline: `26e13d5` on `twy`. The migration is an uncommitted working-tree
change; the supplied recovery UF2 does not represent this source tree.

## Structure and ownership

| Location | Owner / purpose |
|---|---|
| `app_program/app_main.c`, `app.h` | Shared entry and declarations |
| `app_program/subsystem1/` | Buddy 1: binary telemetry, MQTT and connection recovery |
| `app_program/subsystem2/` | Buddy 2: sole motor owner, encoders, control and motion diagnostics |
| `app_program/subsystem3/` | Buddy 3: IR, line following and Code 39 decoding |
| `app_program/subsystem4/` | Buddy 4: LSM303DLHC driver and terrain processing |
| `app_program/subsystem5/` | Buddy 5: ultrasonic/servo driver, scanning and profiles |
| `app_program/mission_*.c` | Shared mission controller and lifecycle |
| `app_program/car_*.h`, `car_status.c`, `drv_gpio.*` | Shared types/configuration, status and GPIO IRQ dispatcher |
| `build_make/`, `config/`, `kernel/`, `device/`, `lib/` | Professor foundation with documented application adaptations |
| `testing/`, `videos/` | Current tests, results and hardware-evidence index |
| `docs/recovered/`, `tests/` | Historical recovered documents, IDE metadata and former port tests |

All `subsystemN_init()` functions run before any `subsystemN_start()` call.
Each receiver creates its queue. Task wrappers wait at a startup gate until all
starts succeed. Mission control sends requests to Buddy 2; it never writes motor
PWM. See [TEAM.md](TEAM.md) for ownership and [migration review](docs/TEMPLATE_MIGRATION.md)
for preserved behaviour, deviations and known gaps.

## Build

Use GNU Make and an Arm bare-metal compiler. The professor documents WSL Ubuntu
on Windows. Pico SDK 2.2.0 (or the professor-tested 2.3.0) and its TinyUSB/CYW43
submodules are needed for the normal profile. Do not use Eclipse's archived
managed build as a second integrated firmware build.

```sh
cd build_make
make -j8
make TEST=1 -j8
```

Application defaults are `SMP=0 CONSOLE=usb_cdc WIFI=cyw43 NET=none MQTT=0
TEST=0 CRASH_REPORT=0`. Normal output is
`build_make/mtk3pico_smp0_usb_cdc_wifi.uf2`; the test image has `_test` appended.
Unlike the professor's default, this recovered application requires **SMP=0**;
its shared words and GPIO IRQ dispatcher have not been ported to multicore.
`SMP=1` is rejected explicitly. The kernel tick remains the recovered **1 ms**
because line sampling requests 5 ms. These are explicit configuration deviations,
not claims of measured timing. UART or crash-report builds conflict with encoder
GP0/GP1 and are rejected by the application pin guards.

`TEST=1` creates application queues and runs five pure checks in the initial
task. It skips application hardware initialisation, bench modes and autonomous
tasks; it does not run the robot. The template's platform services still start.

### Wi-Fi / MQTT

Copy `config/wifi_secrets.example.h` to ignored `config/wifi_secrets.h` and set
your SSID, password, broker IPv4 address, port and client ID locally. No credentials
are supplied by this migration. With SDK lwIP dependencies already available:

```sh
make NET=lwip MQTT=1 -j8
```

This uses the professor's `NET`/`MQTT` switches, not the recovered port's
`WIFI_JOIN`/`WIFI_NETIF`/`WIFI_MQTT` switches. The radio service is the only
CYW43/lwIP/MQTT owner. Buddy 1's producer task feeds a bounded frame ring; the
client polls inside the radio service. Binary topics remain `robot/telemetry`
(21 bytes), `robot/status` (9 bytes) and `robot/cmd` (3 bytes).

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
Both updated MQTT-enabled firmware and dashboard are required; existing UF2 files
do not include runtime mapping. Normal `NET=none MQTT=0` builds cannot receive it.

### Verification status

The recovered 218 host checks pass before and after migration; see
[integration results](testing/integration/TEST_LOG.md). Application-only Arm
compilation covers normal and test profiles. The normal integrated firmware now
links and produces `mtk3pico_smp0_usb_cdc_wifi.uf2` using SDK 2.2.0.
The earlier SDK 1.5.1 blocker is resolved. Hardware behaviour remains unvalidated.
Machine-specific build transcripts and hash inventories are kept locally,
not submitted as robot acceptance-test evidence.

## Tests

```sh
make -C testing/host
python testing/integration/verify_startup.py --cc gcc --output /tmp/csc12-startup
python tools/telem_decode.py --selftest
python testing/host/test_dashboard_barcode.py
```

The host Makefile defaults to ASan/UBSan on systems providing those runtimes.
For the installed Windows MinGW compiler without them, use
`make -C testing/host SANITIZERS=`. Host simulations do not validate wiring,
motor accuracy, electrical compatibility, stop latency or on-target timing.
Hardware operation requires separate authorisation.

The professor's original setup instructions are preserved verbatim in
[docs/PROFESSOR_TEMPLATE_README.md](docs/PROFESSOR_TEMPLATE_README.md); apply the
application-specific restrictions above when building the car.

### Windows compiler temporary directory

If the host converter reports `Cannot create temporary file` under C:/WINDOWS,
set a writable temporary directory in the build terminal:

```sh
mkdir -p /c/Users/Hp/pico/build-tmp
export TMPDIR="C:/Users/Hp/pico/build-tmp"
export TMP="$TMPDIR" TEMP="$TMPDIR"
make -C build_make PICO_SDK_PATH=C:/Users/Hp/pico/pico-sdk-2.2.0 -j8
```

Run the command above from the repository root. Normal firmware still requires
physical motor/encoder/line calibration.
