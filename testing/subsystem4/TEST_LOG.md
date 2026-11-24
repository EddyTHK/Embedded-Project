# Buddy 4 test record

## Requirement and implementation

The professor's final clarification specifies lifting AND inversion at the end
of the demonstration, with no assumption about lifting speed. IMU collision
detection is removed. On `hopium2`, upward-speed integration is replaced with
an inversion stop: filtered gravity direction at least 120 degrees from the
calibrated upright reference, confirmed by three consecutive valid samples.
Raw and filtered acceleration must be 0.7-1.3 g. Raw out-of-window samples
reset confirmation and are excluded from the inversion filter. Wheel-derived
pitch correction does not affect inversion detection. Stop remains latched
until deliberate fault clear, and is armed only during OPERATIONAL.

The 20 ms sample period gives a nominal 60 ms confirmation window, plus
filter, I2C/scheduling and motor-loop latency. It is not a measured physical
stop time. Slow level lifting is intentionally not a stop condition; the
specified demonstration includes turning the car upside down. Calibrate
upright, flat and still at boot and before START.

## Test cases

| ID | Check | Expected |
|---|---|---|
| S4-U01 | Pure subsystem check in subsystem4_test.c | PASS without actuation |
| S4-H01 | `test_lift` L1: 1476 tilt/direction cases, 0-80 degrees, 25 mg noise and changing encoder motion | No inversion stop |
| S4-H02 | `test_lift` L2: 96 inversions, 0.1/0.4/5/30 s, eight tilt directions, three sensor mounting axes | Exactly one event per inversion, including a held upside-down pose |
| S4-H03 | `test_lift` L3-L5: upright fast/slow pickups, 240 modelled hump landings, 5 min vibration, 90/115-degree tilt, free fall and positive/negative shocks | No stop; 125-degree tilt confirms a stop; invalid readings reset confirmation |
| S4-H04 | `test_lift` L6-L7: latch, repeated handling off-run, re-arm while inverted, disabled configuration | One event until re-armed; off-run handling cannot pre-latch; inverted start is detectable |
| S4-H05 | `test_lift_latch`, `test_mission`: queued commands after stop, terrain event or shared fault bit, CLEAR_FAULT | Zero motor duty/targets until deliberate clear; full event queue cannot discard shared stop bit |
| S4-H06 | `test_terrain`, `test_v20_rock`, `test_relevel`: normal humps, steering rocking, inversion during hump processing | Hump estimates retained, no upright false stop, inversion still stops during hump processing |
| S4-P01 | Physical robot: slow and fast lift plus inversion, pitch/roll/both directions | Both drive motors brake and remain stopped until deliberate clear |
| S4-P02 | Physical robot: repeated full-course humps, including one-wheel hump and landing | No inversion log or lift fault; normal hump reporting continues |
| S4-P03 | Physical robot: handling before START, then upright start; fault clear and restart while inverted | No pre-start latch; inverted active run stops again |

## Results

2026-11-23: user physically tested the previous `hopium` speed detector and
confirmed it only stopped on a sufficiently fast pickup. This does not validate
the new inversion detector. The `hopium2` host car-logic suite passed 5005 checks; all five host
executables passed with AddressSanitizer and UndefinedBehaviorSanitizer enabled.
This includes the 1476 upright slope cases, 96 inversions and existing
hump, mission and motor-latch regressions. A pre-existing macOS Clang
`-Wshorten-64-to-32` warning in unrelated bit-packing code required a host-only
`-Wno-shorten-64-to-32` override; no production source was changed for it.

A forced full RP2040 build passed with Pico SDK 2.2.0 and
`SMP=0 CONSOLE=usb_cdc WIFI=cyw43 NET=lwip MQTT=1 TEST=0 CRASH_REPORT=0`.
It produced the normal autonomous firmware, with no compiler warnings.
The UF2 block headers, RP2040 family, numbering and flash addresses were
verified before delivery. Physical S4-P01 through S4-P03 have NOT been performed for
this implementation. Synthetic noise and shocks are models, not car recordings.
