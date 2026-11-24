# Buddy 2 test record

## Test cases

| ID | Check | Expected |
|---|---|---|
| S2-U01 | Pure subsystem check in subsystem2_test.c | PASS without actuation |

## Results

No on-target run has been performed for this migration. Historical recovered
host tests are in `testing/host`; migration results are in the integration record.


## First powered wheel check - 2026-10-29

S2-U02: normal integrated START with wheels lifted. Expected: both physical
wheels turn forward for a forward line-following request; hand-forward encoder
signs remain positive. Repeat after a polarity correction before floor driving.

User-reported pre-fix result: FAIL. Left wheel immediately reversed, right wheel
moved forward. Serial showed `OPERATIONAL / LINE_FOLLOWING`, then motion FAULT;
counts moved from approximately -18/-1 to -2054/494 and fault mask became 0x0004.
This is the left encoder/motion fault bit, also used by wrong-direction detection.
The exact flashed image was not captured on-device. Earlier manual wheel checks
established positive forward counts on the correct physical sides.

Correction proposed in the production configuration: CAR_MOTOR_L_INVERT=1;
right motor inversion, channel swap, encoder signs and PID gains unchanged.
Powered confirmation remains PENDING; this is not calibrated motion evidence.

GP21 produced SAFE_STOP after the motion fault. This demonstrates command/state
handling only: the motors had already faulted, so emergency-stop latency under
active drive has NOT been established. READY after clear still displayed fault
0x0004; fault-status clearing remains a separate review item. Reflash/reboot for
the next run rather than repeatedly starting the pre-fix build.

Software verification: baseline `abadb6b` plus the existing line updates and
left-drive correction. `make -C testing/host SANITIZERS= CC=gcc` passed 48
foundation + 171 logic checks. `make -C build_make
PICO_SDK_PATH=C:/Users/Hp/pico/pico-sdk-2.2.0 SMP=0 CONSOLE=usb_cdc WIFI=cyw43
TEST=0 CRASH_REPORT=0 -j8` linked the normal firmware and produced its UF2.
Host simulation does not establish the physical motor mapping; powered retest
with the corrected build is still pending. Build transcripts remain local.


## Powered forward/stop feedback and arithmetic checks - 2026-10-29

User confirms both wheels now move forward. During LINE_FOLLOWING, positive
counts progressed to 7314/7282 with fault mask 0x0000. GP21 changed the running
mission to SAFE_STOP; the next reported speeds were 9/2 versus about 253/246
before the command. Physical stop latency and final zero speed were not measured.
Motor forward orientation is supported by this run; speed and distance accuracy
are not calibrated by spinning lifted wheels.

S2-U03: persistent sub-100 mm/s speed errors at 10 ms must accumulate an integral
correction, in both forward and reverse control; arithmetic-only host check.
S2-U04: the distance estimate must be mean absolute wheel travel for equal,
one-wheel and reverse synthetic encoder increments. This definition includes
wheel travel during turns; it is not localisation of the chassis centre.

Observed speed estimates of 250-300 mm/s exceeded the configured 90 mm/s request.
Inspection found per-step integral truncation and a summed-wheel distance display.
Host reproductions and corrections are recorded below; no gain or geometry change
is inferred or authorised as calibration from these estimates.

S2-U03/S2-U04 reproduction: all six new assertions failed against the pre-fix
controller (171 previous logic checks still passed). Small-error duty stayed
unchanged at 5184, 5522 and -5184; equal-wheel distance was 408.40 versus expected
204.20 mm, and one-wheel distance 204.20 versus expected 102.10 mm.

Correction: integral state retains speed-error milliseconds and converts to
physical units only in the output term, with 64-bit bounded intermediates and
unchanged gains. Odometer storage is mean absolute wheel travel in Q9 (the sum
of the wheel Q8 increments); publication divides by 512 instead of 256. State
storage size is unchanged. Encoder scale, geometry and binary wire fields are
unchanged. Mean wheel travel includes turning arcs, not chassis localisation.

Host result: PASS, 48 foundation + 177 logic checks (225 total), including all
six reproduced cases and existing wrong-direction, stall and E-stop checks.
Normal integrated Make build with SDK 2.2.0 and the profile recorded above: PASS.
Validation is baseline `abadb6b` plus the uncommitted line/motor/arithmetic changes;
no post-fix speed, distance, PI tuning or on-target timing result is claimed.
Machine-specific transcripts remain local rather than in project test logs.


## Line-following wheel target limits - 2026-10-29

S2-U05: for left and right FOLLOW_LINE requests, neither wheel target may exceed
cruise; the inner target respects the configured creep floor capped at cruise.
A zero cruise request must produce zero wheel targets. Pure controller/plant
checks; these bounds concern requests, not guaranteed measured physical speed.

On 213c8a2 with the new assertions, four target-limit checks failed: the old mixer
boosted the outer target above cruise and requested creep even at zero cruise.
The mixer now slows the inner wheel and caps the outer target at cruise. This
reduces steering authority compared with the previous mixer and needs physical
validation on curves; forward creep and all other motion modes are retained.
No PI gains, wheel geometry or encoder scale were changed.

Software verification: 213c8a2 plus the uncommitted motion_ctrl.c, line_logic.c,
line_logic.h and testing/host/test_car_logic.c changes. Command
`make -C testing/host SANITIZERS= CC=gcc`: PASS, 48 foundation + 185 logic checks
(233 total), including the seven previously failing assertions. Sanitizers are
not available in this MinGW toolchain. Command
`make -C build_make PICO_SDK_PATH=C:/Users/Hp/pico/pico-sdk-2.2.0 SMP=0
CONSOLE=usb_cdc WIFI=cyw43 TEST=0 CRASH_REPORT=0 -j8`: PASS, normal integrated UF2
produced. Full compiler and reproduction transcripts remain outside the repo.
No firmware was flashed or hardware operated by the assistant. Actual speed
estimates in the user's run remain above nominal cruise; speed calibration and
track completion are not established by these changes.


## Curve-speed ceiling and encoder overspeed response - 2026-10-29

User reports CURVE1 followed about three quarters of the rounded bend before
leaving straight, and explicitly requests slower motion while turning. Latest
telemetry starts near 250 mm/s against the 90 mm/s request, settling much later.
Wheel encoder ISR decoding, speed estimation, PI feedback and PWM drive already
exist; the log does not establish which electrical concept the friend meant.

S2-U06: a steering request reduces BOTH wheel targets proportionally, preserving
their commanded ratio and capping the outer target at 60 mm/s. Keep this cap for
300 ms of zero steering before returning to cruise through the existing ramp.
Never raise a lower requested cruise. Left/right behaviour must be symmetric;
E-stop still zeros output immediately. Values are provisional, not calibrated.
S2-U07: in continuous forward FOLLOW_LINE, encoder speed at or above the ramped
target must not receive forward PWM; no reverse drive is requested for this
speed limit. Exercise a faster synthetic plant and preserve motion fault checks.
Cytron Robo Pico datasheet Table 3 specifies both motor inputs LOW as brake;
the existing zero-duty driver path already selects this state. Physical stop
latency, drive ripple and speed/geometry calibration still require hardware.


S2-U06/U07 reproduction on 8f11a56 plus the existing CURVE1 working tree and
new test/configuration fields: eight new checks failed. The synthetic faster
plant had peak 215.2 and mean 189.6 mm/s against a 90 mm/s request. The old
feed-forward still produced positive PWM with synthetic encoder speed above
200 mm/s. These are host reproductions, not measurements of the actual motors.

Correction: FOLLOW_LINE scales both mixed wheel targets by the bend cap, including
the inner creep floor, so slowing the outer wheel does not flatten the requested
turn ratio. A nonzero steering request resets the 300 ms slow-speed hold. Zero
steering spends that interval, then the existing acceleration ramp returns to
cruise. Current defaults remain 90 mm/s straight and 60 mm/s outer bend target.
During forward FOLLOW_LINE only, the controller selects zero PWM/brake when
filtered encoder speed reaches/exceeds the ramped wheel target, and never asks
for reverse PWM to correct overspeed. Other manoeuvre modes, gain values, motor
mapping and encoder scale are retained. Internal S2 configuration/state grows;
queue and telemetry wire formats are unchanged. The existing small-error integral
regression now checks integral state directly, because the overspeed output gate
legitimately keeps motor duty zero while the integral continues to change.

Verification on 8f11a56 plus uncommitted CURVE1 and S2 speed-control changes:
`make -C testing/host SANITIZERS= CC=gcc`: PASS, 48 foundation + 214 logic checks
(262 total). MinGW sanitizer runtimes unavailable. Existing wrong-direction,
stall and E-stop checks remain passing. The faster synthetic plant now reports
straight mean 95.2 / peak 127.0 mm/s; this demonstrates improvement but also
overshoot/ripple, not an exact physical speed ceiling. A subsequent bend slowed
both simulated wheels without a motion fault. Hardware speed/turn accuracy and
braking ripple require the user's next run; actual geometry is uncalibrated.

`make -C build_make PICO_SDK_PATH=C:/Users/Hp/pico/pico-sdk-2.2.0 SMP=0
CONSOLE=usb_cdc WIFI=cyw43 TEST=0 CRASH_REPORT=0 -j8`: PASS, no compiler warnings.
The normal UF2 contains motion profile BEND1 alongside line profile CURVE1;
its structure and all 295896 flash-load bytes matched the linked ELF. No flash
or hardware operation was performed by the assistant. Full compiler and host
reproduction transcripts remain outside the repository. Repeat the same bend;
physical course completion remains PENDING.


## BEND1 physical regression and smooth-control recovery - 2026-10-29

User reports the BEND1 run started slowly, vibrated left/right and failed the
sharp U bend. Telemetry shows large alternating wheel-speed estimates, including
46/97 and 29/78 while both line sensors reported white, and sustained 101 during
the bend. This is a physical FAIL of the attempted improvement; the earlier host
PASS remains historical evidence, not proof of smooth operation. S2-U07's hard
overspeed gate is retired from production: switching to brake whenever filtered
speed crosses target is consistent with drive ripple and must not remain solely
because its synthetic average-speed test passed. Exact PWM waveform was not
captured. Physical straight speed remains uncalibrated.

S2-U08: restore continuous PI output around the target-speed boundary, avoiding
the discontinuous forward-drive-to-zero transition for a small encoder change.
S2-U09: full FOLLOW_LINE steering must be able to stop either inner wheel while
requesting nonnegative targets and retaining the outer bend-speed cap. Synthetic
wheel-path geometry should then permit a radius near half the configured track.
This is turning capability, not a guarantee of tracking a real U bend. Update
S2-U05/U06 expectations to allow the inner target to reach zero; retain their
outer cap, symmetry, zero-speed and E-stop checks. Preserve all old results.


BEND2 correction on b28c1fa plus the uncommitted smooth-control changes:
remove the speed-threshold brake gate, restoring the previous continuous
feed-forward + PI output without changing its gains. Keep the 60 mm/s bend
ceiling, proportional wheel scaling, 300 ms speed-release hold and acceleration
ramp. Remove the FOLLOW_LINE-only minimum creep floor so full steering can request
zero inner-wheel speed; retain that minimum for other motion profiles. Raise S3's
maximum steering request from 55 to the current cruise value (90), retaining its
initial correction, growth and bounded 120 ms white/white release. Targets remain
nonnegative during line tracking. Ordinary PI may still generate signed braking
output as in the earlier smooth controller; stop/fault protection remains intact.

Reproduction: 13 assertions under the revised smooth/tight-turn contract failed
against BEND1. The synthetic full-steer inner/outer arcs were 53.3/118.5 mm,
corresponding to a broad 158.1 mm radius for the test's assumed 120 mm track;
near-target output crossed abruptly to zero. With BEND2, the synthetic pivot and
continuity checks pass. No radius is claimed for the real car without geometry,
sensor placement and wheel-slip measurements. The retired gate-specific mean/
peak-speed assertions were removed, not reported as passing under this policy.

`make -C testing/host SANITIZERS= CC=gcc`: PASS, 48 foundation + 215 logic checks
(263 total), including retained wrong-direction, stall, zero-command and E-stop
coverage. Sanitizer runtimes unavailable in this MinGW toolchain.
`make -C build_make PICO_SDK_PATH=C:/Users/Hp/pico/pico-sdk-2.2.0 SMP=0
CONSOLE=usb_cdc WIFI=cyw43 TEST=0 CRASH_REPORT=0 -j8`: PASS, no compiler warnings.
The normal integrated UF2 identifies motion BEND2 and line CURVE2; structure and
all 295808 flash-load bytes match the linked ELF. Full build/host transcripts
remain outside the repository. The assistant did not flash or operate the car.
Physical smoothness, actual speed and completion of the U bend remain PENDING.
