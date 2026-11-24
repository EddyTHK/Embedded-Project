# Buddy 3 test record

## Test cases

| ID | Check | Expected |
|---|---|---|
| S3-U01 | Pure subsystem check in subsystem3_test.c | PASS without actuation |

## Results

No on-target run has been performed for this migration. Historical recovered
host tests are in `testing/host`; migration results are in the integration record.


## Digital polarity check - 2026-10-29

S3-U02: with the two line tips over white and the tape between them, the
normalised line telemetry must read `00`; placing black under left/right
individually must produce `10`/`01` once stable. Barcode is the third digit.

Observed before the fix: user-confirmed white/white produced stable `ir=111`
(first two digits 11), so the old LOW=black interpretation failed. The flashed
image revision was not captured on the device. Both A0 wires are now disconnected;
user reports stable D0 sensing after hardware adjustment.

Source correction: independent line HIGH=black and retained barcode LOW=black
settings. Expected centred reading after reflashing: `ir=00x`, with x left
unconstrained. Physical verification of the corrected build remains PENDING.
The existing straddle four-second ambiguity guard is unchanged; this change
is not a solution for distinguishing an all-white lost line from centred tape.

Software verification on `abadb6b` plus the uncommitted polarity change:
`make -C testing/host SANITIZERS= CC=gcc` passed 48 foundation + 170 logic checks.
`make -C build_make PICO_SDK_PATH=C:/Users/Hp/pico/pico-sdk-2.2.0 SMP=0
CONSOLE=usb_cdc WIFI=cyw43 TEST=0 CRASH_REPORT=0 -j8` linked the integrated ELF
and produced the normal UF2. Existing host tests do not validate the physical
D0 polarity; the post-flash S3-U02 check above remains pending.


Follow-up: the user supplied six consecutive `READY/LINE` samples at `ir=001`,
zero reported speed and no reported faults/drops after the polarity update.
The centred white/white phase now matches expected normalisation; independent
black-left/black-right verification is not claimed from those samples.

S3-U03: parked straddle timing. Expected: zero-active-time samples do not spend
the ambiguity budget; existing four-second active-time expiry still raises
line loss. The caller now supplies zero elapsed time while the mission is not
OPERATIONAL. This avoids a false loss merely from waiting in READY and does not
solve the underlying centred-versus-off-line ambiguity. Target validation pending.

S3-U03 software verification on `abadb6b` plus the uncommitted line updates:
existing host suite now passes 48 foundation + 171 logic checks, including the
parked-budget regression and retained active-time expiry. The same normal Make
command recorded above linked and produced the updated UF2. No car was operated
by the assistant, and the powered wheel/stop check remains pending with the user.


## Early-turn feedback and steering growth - 2026-10-29

User reports three further floor runs: steering is visible, but turns occur too
early and the car misses the onward line. Supplied telemetry includes
OPERATIONAL ir=011 with reported wheel speeds 351/146, followed by ir=001 and
243/236. This supports a rightward correction reaching the wheels, not successful
track following. Exact flashed revision and physical speed were not recorded.

S3-U04: parked one-black samples must output zero steering and leave growth at
zero; the first active sample starts at base plus one growth step. After a
saturated correction, switching sides must restart at that initial magnitude.
The four-second active all-white ambiguity guard and crossing behaviour remain.

Reproduction on 213c8a2 with only the new host assertions: all three parked/start/
side-switch assertions failed. Correction resets straddle growth while parked
and on a side change, with bounded growth arithmetic. Existing sensor polarity,
thresholds, sampling period and gains are unchanged. Host check now passes; floor
tracking remains PENDING. This changes Buddy 3 line logic, consumed through the
existing steering word by Buddy 2; public interfaces and motor ownership remain.


## Logical line-sensor mapping correction - 2026-10-29

S3-U05 (manual, normal integrated firmware): after startup identifies
`profile=IRMAP2 left=GP4 right=GP2 steer-max=55 parked=0`, both white must read
00x, physical left black alone 10x, and physical right black alone 01x. Steering
remains zero in READY; during FOLLOW_LINE a left/right detection must request a
left/right correction respectively. Physical result PENDING until user flashes.

User states the supplied stationary sequence was both white, left black, then
right black. Sustained states in that transcript are 001, 011, then 101, with
several intervening transitions. This supports a reversed logical assignment;
the transcript does not independently label every placement or verify wiring.
Swap LINE_1/LINE_2 in the central pin table to left GP4 / right GP2. Sensor
polarity, GPIO ownership, motor mapping and stop protections are retained.

The supplied transcript also contains steer=85 and diagnostic strings absent
from the UF2 inspected at the user's stated path. Its flashed provenance remains
unresolved. Rebuild the current integrated source and embed a readable startup
profile so the next run can be identified without relying on the UF2 filename.
This is firmware traceability, not evidence that the car follows the track.


S3-U05 software verification: baseline 213c8a2 plus the existing uncommitted
S2/S3 steering changes, central IR pin correction, line startup identifier and
updated ownership/test notes. `make -B -C testing/host SANITIZERS= CC=gcc` passed
48 foundation + 185 logic checks (233 total); these pure checks do not validate
physical GPIO wiring. `make -B -C build_make
PICO_SDK_PATH=C:/Users/Hp/pico/pico-sdk-2.2.0 SMP=0 CONSOLE=usb_cdc WIFI=cyw43
TEST=0 CRASH_REPORT=0 -j8` passed a forced rebuild of the normal integrated image,
without compiler warnings. Sanitizer runtimes are unavailable in this MinGW
installation. UF2 structure and startup marker were checked, and all 295436
flash-load bytes matched the linked ELF. The generated image is 591360 bytes.
Machine-specific build transcripts remain outside the repository. No flash or
hardware operation was performed by the assistant; S3-U05 remains physically
PENDING. Collision/impact sensing and the original barcode path remain enabled.


## Bend exit after successful straight tracking - 2026-10-29

User reports successful straight tracking and correct initial right bend, then
an abrupt straight departure while the rounded bend continued. The supplied
run remained operational until the user's stop; phase changed to barcode but
that phase preserves FOLLOW_LINE. Source 8f11a56 resets steering to zero on every
white/white sample, which can explain the reported symptom but is not proof of
the exact sensor sequence at departure (telemetry is slower than sampling).

S3-U06: following a one-black bend detection, brief white/white samples must
retain same-sign, monotonically decaying steering, then reach zero at the release
deadline. No turn memory at initial straight startup, while parked, after a
crossing, or after line loss. Opposite-side detection takes priority. Test with
a provisional 120 ms release, matching the existing short line-loss interval;
this is a development default, not a calibrated curve duration. Keep the 4 s
straddle ambiguity guard independent. Physical curve completion remains PENDING.


S3-U06 reproduction: with the new configuration field and host scenarios but
the original algorithm, the right-curve continuity and left-curve decay checks
both failed (48 foundation passed; logic 198 passed / 2 failed). Production
straddle logic now snapshots the most recent active correction and linearly
decays it during white/white for at most steer_release_ms. Zero elapsed active
time and both-black crossings clear memory. Fresh one-black samples replace
memory immediately. Lost status overrides release, and missing-time arithmetic
saturates rather than wrapping. The internal S3 configuration/state structures
were extended; no cross-subsystem queue or telemetry wire format changed.

Verification on 8f11a56 plus uncommitted car_config.h, line_logic.c/.h,
line_task.c and testing/host/test_car_logic.c changes:
`make -C testing/host SANITIZERS= CC=gcc`: PASS, 48 foundation + 200 logic checks
(248 total). Sanitizers unavailable in the installed MinGW toolchain.
`make -C build_make PICO_SDK_PATH=C:/Users/Hp/pico/pico-sdk-2.2.0 SMP=0
CONSOLE=usb_cdc WIFI=cyw43 TEST=0 CRASH_REPORT=0 -j8`: PASS, no compiler warnings.
The normal UF2 identifies profile CURVE1; its structure and all 295548 flash-load
bytes were checked against the linked ELF. The assistant did not flash or run
the robot. Speed calibration, curve completion and target timing remain unproven.
Full build/reproduction transcripts remain local, outside the repository.
The user should repeat the same straight-plus-rounded-bend run on CURVE1.
