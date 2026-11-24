# CSC12 team ownership and integration

This records the reorganised recovered implementation. Student names/IDs and
final team approval of interfaces, priorities and calibration remain to be filled
in by their owners. Folder migration is authorised by the user's refactor request;
it does not establish physical verification or new mission requirements.

## 1. Subsystems

| Buddy | Responsibility | Code | Test records |
|---|---|---|---|
| 1 | Wi-Fi/MQTT application, commands, telemetry, heartbeat, recovery | `app_program/subsystem1` | `testing/subsystem1` |
| 2 | Motor PWM/direction, encoder ISR, motion control and bench diagnostics | `app_program/subsystem2` | `testing/subsystem2` |
| 3 | IR calibration/line logic, barcode capture/decoding, navigation events | `app_program/subsystem3` | `testing/subsystem3` |
| 4 | I2C0/LSM303DLHC, terrain/hump/heading and lift sensing | `app_program/subsystem4` | `testing/subsystem4` |
| 5 | Servo/ultrasonic acquisition, profiles and scan coordination | `app_program/subsystem5` | `testing/subsystem5` |
| Shared | Mission arbitration and lifecycle, types, GPIO dispatcher | `app_program/*.c`, `app.h` | `testing/integration`, `testing/system` |

Buddy 2 exclusively owns motor actuation. Other owners send copied motion
requests through the agreed recovered message format. Subsystem public lifecycle
headers are `subsystemN.h`; functional transport types are shared in
`car_types.h`, `car_status.h` and `car_ipc.h`. These existing formats are preserved
for this refactor, not newly approved as the team's final interfaces.

The professor's final clarification replaces IMU collision detection with a
stop when the robot is lifted AND inverted, regardless of pickup speed.
During OPERATIONAL, Buddy 4 compares its separately filtered raw acceleration
vector with the calibrated upright gravity direction. A cosine <= -0.5
(at least 120 degrees from upright) for three consecutive valid samples
triggers the stop. Raw and filtered magnitudes must be 0.7-1.3 g; invalid
samples reset confirmation and large jolts are not fed into this filter.
Normal upright hump tilt, wheel acceleration and level pickup speed are not
stop conditions. Hump measurement and encoder compensation remain separate.

The shared FAULT_LIFT bit and TERRAIN_EVT_LIFT message retain their existing
format. Mission enters FAULT, and Buddy 2 independently checks the same bit
in its 10 ms motor loop, latching an emergency stop even if queues are full.
GP20 deliberate fault clear releases the latch. Handling before START does
not pre-latch the stop; starting while inverted is detected after filtering.
The filter and confirmation add latency: 60 ms is the nominal confirmation
window, not a total physical stop-time guarantee. Calibrate flat and still
at boot/start. Physical course and inversion checks remain required; an
accelerometer alone cannot verify wheel contact or detect a slow level lift.

## 2. GPIO assignments carried over from recovered source

These are software assignments, not confirmation of current physical wiring.

| Pins | Owner | Function / caveat |
|---|---|---|
| 23,24,25,29 | Platform radio | Reserved by Pico W |
| 8,9 and 10,11 | S2 | Physical motor channels, PWM4/PWM5; recovered `CAR_SWAP_MOTORS=1` |
| 7,28 | S2 | Left encoder; GP28 VBAT-sense jumper must be checked |
| 0,1 | S2 | Right encoder; USB-only console, no UART mirror/crash report |
| 4 left, 2 right | S3 | Line IR DOUT, HIGH=black, straddle; mapping corrected from reported placement order, pending post-flash confirmation |
| 27 | S3 | Barcode IR DOUT |
| 16,17 | S4 | I2C0 SDA/SCL; I2C1 pin claiming disabled |
| 26,6 | S5 | TRIG (GPIO only), ECHO; GP26 PWM would alias a motor slice |
| 12 | S5 | Recovered servo selection; physical port still unverified |
| 20,21 | Shared controller | Start/pause/clear and emergency-stop buttons; boot diagnostics differ |
| 3 | Reserved application assignment | Recovered LED assignment retained in pin table; professor boot does not drive it |
| 18,22 | Reserved application assignments | NeoPixel/buzzer not driven by this migration |

GP12 servo conflicts with an earlier GP15 claim in old-repository documents.
This refactor preserves GP12 and records the discrepancy rather than changing
wiring assumptions. The recovered 65 mm wheel/120 mm track/1400 counts-per-rev
values remain unvalidated; do not treat them as calibration.

## 3. Peripheral ownership

| Resource | Runtime owner | Requests / sharing |
|---|---|---|
| Motor PWM4/5 | S2 motion task through `drv_motion` | Other tasks never call motor outputs |
| Encoder edges | S2 callbacks in shared GPIO dispatcher | Aligned count snapshots; single-core only |
| GPIO IRQ13 dispatcher | Shared `drv_gpio` | S2 encoders, S3 barcode and S5 echo register per-pin callbacks |
| I2C0 | S4 IMU task through `drv_lsm303` | Initial task may probe before tasks; sensor bench runs with owner tasks stopped |
| Servo PWM6 and ultrasonic GPIO | S5 obstacle task through `drv_obstacle` | Initialization before tasks; sensor bench alone may ping |
| CYW43 + lwIP + MQTT | Professor radio service task | S1 telemetry producer uses bounded frame ring and callbacks; no independent network task |
| USB CDC | Professor service task | Application uses `tm_printf` |

Application drivers remain in owning subsystem folders. The genuinely shared
register-level GPIO/PWM/timer adapter is at the application root, not `device/`.
Only S2 uses it for DC drive motors. No new application driver is added to the
professor device tree.

## 4. Tasks and provisional timing

Lower numeric priority is higher. Initial task priority 1 and USB service
priority 3 are supplied by the template. Application priorities are moved out of
the template service bands while retaining recovered control ordering.

| Task | Priority | Requested period / behaviour | Stack budget |
|---|---|---|---|
| S2 motion | 10 | 10 ms | 3072 B |
| S3 line/barcode | 11 | 5 ms | 3072 B |
| S5 monitor/scanner | 12 | 60 ms monitor; blocking scan/settle sequence | 3072 B |
| Mission | 13 | Existing event/state loop | 3072 B |
| S4 IMU | 14 | 20 ms | 3072 B |
| Radio platform service | 18 | Template 2 ms poll, lwIP timers and MQTT | Template 6/8 KiB |
| S1 telemetry | 20 | 100 ms telemetry, 1 s heartbeat | 3072 B |

Kernel tick is 1 ms, preserving the recovered timing assumptions. Application
configuration reserves priority 15 for the original obstacle-handler role, but
there is no separate handler task: one S5 task owns scanning and monitoring.
No target WCET, jitter, stack high-water or emergency-stop deadline is verified.
The shared-data implementation explicitly rejects SMP; this is not an SMP port.

## 5. Queues and shared data

| ID | Owner creates in init | Sender -> receiver | Payload / overflow |
|---|---|---|---|
| IF-01 `g_motion_q` | S2 | Mission -> motion | 4 B copied request, depth 16; nonblocking drop counted |
| IF-02 `g_scan_q` | S5 | Mission -> scanner | 4 B copied scan request, depth 4; nonblocking drop counted |
| IF-03 `g_mission_q` | Mission | S1/S2/S3/S4/S5 -> mission | 4 B tagged copied event, depth 32; nonblocking drop counted |
| IF-04 telemetry ring | S1 static storage | S1 producer -> radio service | Fixed bounded frames; overwrite oldest |
| IF-05 shared words | Declared in `car_status` | Owner writers -> snapshots | Packed word updates use recovered single-core DI/EI helpers |
| IF-06 scan profile | S5 | S5 -> mission | Shared profile written before event; lifetime/race design still requires review |

There are no pointer mailboxes or template demonstration producer/consumer
objects in the migrated application. Their removal is coordinated by replacing
all five demonstration subsystems together.

## 6. Startup, diagnostics and tests

`usermain`: shared HAL/buttons -> select diagnostic mode -> all S1..S5 init ->
mission init -> all S1..S5 start -> mission start -> release startup gate.
Hardware/queue/task-start failures keep the gate closed and invoke S2's zero-duty
stop API. Missing IMU retains the recovered retry policy. This is startup
containment, not a new runtime emergency-stop implementation.

Recovered boot diagnostics remain: GP21 sensor-only; GP20 lifted-wheel motor
test at 35 percent duty; both buttons 500 mm closed-loop diagnostic. Motor mode
does not start the normal mission task and therefore does not establish the
normal GP21 stop path. Hardware tests need their own reviewed stop procedure.

`TEST=1` creates queues, skips application hardware initialization and starts no
application tasks. Pure on-target checks are provided for S1..S5; none has been
executed on hardware. Host tests and startup fault injection are documented in
`testing/integration/TEST_LOG.md`.
