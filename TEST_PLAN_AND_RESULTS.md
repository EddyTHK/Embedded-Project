# Test Plan and Results

The 26 November 2026 audit compares the reviewed source with Git baseline `dc4d81ae75d0af890f204ecb3b5d5e068dfcad45`. The [traceability matrix](REQUIREMENTS_TRACEABILITY.md) defines the requirement numbering. The [execution record](testing/integration/logs/2026-11-26_audit_verification.txt) captures the commands, results and firmware hashes. Historical test records remain in the [testing directory](testing/README.md). The [video index](<videos/Functional Requirement Video Links.md>) records the team’s demonstration separately.

## Host tests executed

The C host runs used GCC 15.2.0 and the repository's Make suite with `SANITIZERS=`. This Windows toolchain lacks the sanitizer runtimes. Simulated plant/sensor inputs and mocked Pico, RTOS and MQTT dependencies are specified per case.

| ID and test | Requirement | Preconditions and procedure | Expected result | Actual and status | Evidence |
|---|---|---|---|---|---|
| QA-H01 Codec and IPC representation | FR17/FR20, NFR10/NFR13/NFR14, CR1 | Host GCC. Encode known payloads, decode boundaries and invalid lengths/types, wrap encoder fields, round-trip packed messages and status masks. | Byte-exact golden frames, bounded values and 4-byte queue contracts. Invalid input rejected. | **PASS.** 48 assertions passed. | [`test_foundation.c`](testing/host/test_foundation.c) and execution record |
| QA-H02 Motion and encoders | FR5/FR6, NFR3 | Use deterministic two-wheel plant, asymmetric gain, illegal quadrature transitions, blocked wheels and reversed count polarity. Exercise straight and turn targets, inner-wheel limit and integrator. | Direction/count correct. Simulated distance and turns fit test tolerances. Faulted motion brakes and requires clear. | **PASS.** All motion cases passed in the 5,033-assertion suite. | [`test_quad`, `test_motion`, bend tests](testing/host/test_car_logic.c) |
| QA-H03 Line, barcode and junctions | FR1–FR4, FR14, NFR2/NFR4 | Feed both IR layouts, white/white gaps, intermittent and sustained crossings, raw/sampled Code 39 widths, chatter, truncated/conflicting frames, captures in both directions, repeated junctions and full barcode FIFO. | Bounded corrections, no duplicate turn, invalid frames rejected, four navigation choices mapped and captured across all A–Z. | **PASS.** Both logic and capture executables passed. The capture run reported 208 A–Z role/direction cases, 48 small A/F/W/Z cases and 28 navigation flows. | [Logic tests](testing/host/test_car_logic.c), [capture tests](testing/host/test_barcode_capture.c) |
| QA-H04 Terrain and inversion | FR7–FR9, NFR5 | Simulated accelerometer, magnetometer and encoders at the normal sample periods. Exercise calibration, turning, level and sloped motion, hump height and peak selection, inverted pose, invalid magnitudes and clear/re-arm. | Expected height/classification for the test model. Single latched inversion stop when armed and no false stop for valid upright cases. | **PASS.** All terrain/lift assertions passed in the logic suite. Model measurements remain model results. | [`test_terrain`, `test_heading`, `test_lift`, `test_relevel`](testing/host/test_car_logic.c), [Buddy 4 case definitions](testing/subsystem4/TEST_LOG.md) |
| QA-H05 Obstacle echo interpretation and profile | FR10–FR13, NFR6 | Provide valid ranges, isolated near readings, consecutive close samples, no-echo, clear/blocked sides and off-centre simulated objects. Pack/unpack edge and clearance data. | Correct threshold confirmation, no-echo handling, bounded geometry and bypass/stop choice. | **PASS.** All obstacle logic and packed-result cases passed. | [`test_obstacle`, `test_obs_result_pack`](testing/host/test_car_logic.c) |
| QA-H06 Mission interactions and recovery | FR1, FR3/FR4, FR8/FR9, FR13/FR14, FR18/FR21, NFR1/NFR15 | Simulate ordered/stale motion completions, multiple barcode events, pause/resume, e-stop and clear, obstacle scan/bypass, unexpected line loss and network loss. | Motion stays owned by Buddy 2. State transitions issue expected commands, preserve or clear FIFO as specified, and recover or fault within simulated paths. | **PASS.** The mission and bypass tests passed within the logic suite. | [`test_mission`, `test_fast_bypass`, `test_requirements`](testing/host/test_car_logic.c), QA-H03 |
| QA-H07 MQTT receive and dispatch | FR4/FR18, NFR7/NFR13 | Compile the real MQTT callbacks with lwIP doubles. Send valid contiguous commands, malformed maps, fragmented maps, updates during navigation and reconnects. | Existing commands forwarded. Four distinct mapped letters applied atomically and confirmed. Invalid data rejected. | **PASS.** Both MQTT executables passed. Their valid command test uses one data callback and does not cover fragmented command delivery. | [Bridge test](testing/host/test_mqtt_barcode.c), [transport test](testing/host/test_mqtt_mapping_transport.c) |
| QA-H08 Link recovery and MQTT send flow | FR15/FR16/FR19/FR20, NFR8/NFR9 | Fake clock, broker, link and join function. With gate closed, attempt poll. Open gate, simulate refusal, broker/AP loss, handshake timeout, failed publish and ring overflow. | Retry at 1/2/4/8 s, cap at 8 s, reset after success. Preserve pending frame on send failure and count overwrite. | **PASS.** Backoff measured as 1000, 2000, 4000, 8000 and 8000 simulated ms. 73 total assertions with QA-H11. | [`test_net_recovery.c`](testing/host/test_net_recovery.c) |
| QA-H09 Target-style checks on PC | FR1/FR3–FR12, FR17/FR20, NFR13 | Build `APP_TEST=1` with RTOS/monitor stubs and run the same checks that the target diagnostic image calls. | All 28 check IDs report PASS. | **PASS.** S1/S2/S3 each 6, S4/S5 each 5. See exact check IDs below. | [`test_on_target.c`](testing/host/test_on_target.c) and execution record |
| QA-H10 Startup fault injection | FR21, NFR13/NFR15 | Use actual lifecycle functions with substituted hardware and µT-Kernel creation/start hooks. Inject hardware, queue, task-create and task-start failures and exercise the three diagnostic selections. | All objects created before start. Failure leaves gate closed. Test profile starts no application tasks or hardware. | **PASS.** 27 scenarios. | [`verify_startup.py`](testing/integration/verify_startup.py) and execution record |
| QA-H11 Stale telemetry ticket after overwrite | FR19, NFR8/NFR13 | Drain the real ring. Fill all 32 slots with distinct markers, peek oldest, insert a status frame, then drop the superseded ticket and drain. | Exactly one overwrite. Ticket cannot remove a replacement. All 32 surviving frames retain order, length and topic. Final peek is empty. | **PASS.** 36 additional assertions. Sequential test models the hazardous ordering. | [`test_stale_ring_ticket`](testing/host/test_net_recovery.c) |
| QA-H12 Finite motion timeout boundary | FR5/FR6/FR21, NFR13 | Start a 100 mm motion command at 100 mm/s, set the test-only stall percentage to 100, and advance a zero-encoder plant in 10 ms steps. | Stays active at the exact deadline. On the next step goes to fault with both stall flags and both duties zero, without reporting completion. | **PASS.** Six additional assertions. | [Timeout case in `test_motion`](testing/host/test_car_logic.c) |
| QA-H13 Dashboard and decoder | FR4/FR17/FR18/FR20, NFR10/NFR13 | Run Python decoder against the C golden vector. Use dashboard handlers and mocked publisher to submit valid and invalid maps and command requests. | Codec agrees. Dashboard distinguishes applied confirmation from a request, rejects wrong input and preserves command routes. | **PASS.** Both Python commands exited zero. | [`telem_decode.py`](tools/telem_decode.py), [dashboard test](testing/host/test_dashboard_barcode.py) |

### Individual diagnostic checks run through QA-H09

All rows use the host kernel and monitor stubs and deterministic inputs. All passed in that environment.

| Test ID | Requirement | Input or procedure and expected result | Actual |
|---|---|---|---|
| S1-U01 | FR18 | Encode and decode a valid binary command and recover its command and sequence. | PASS |
| S1-U02 | FR17/CR1 | Round-trip a representative 21-byte telemetry frame. | PASS |
| S1-U03 | FR17/CR1 | Encode out-of-range telemetry and observe saturation. | PASS |
| S1-U04 | FR20 | Round-trip a 9-byte heartbeat. | PASS |
| S1-U05 | FR18 | Feed invalid binary command frames and require rejection. | PASS |
| S1-U06 | CR1 | Overflow a bit-packing operation and verify signed field readback and overflow flag. | PASS |
| S2-U01 | FR5 | Inject an illegal encoder transition and require an error count. | PASS |
| S2-U10 | FR5/FR6 | Step through forward and reverse quadrature and require +4/−4. | PASS |
| S2-U11 | FR5 | Initialise controller and check idle with stop latch clear. | PASS |
| S2-U12 | FR5/FR6 | Issue forward request and observe ramp on both wheels. | PASS |
| S2-U13 | FR5/FR21 | Hold both wheels still under load demand and observe stall fault. | PASS |
| S2-U14 | FR18/FR21 | E-stop, issue motion, then clear. Latch holds until deliberate clear. | PASS |
| S3-U01 | FR3/FR4 | Check accepted and invalid Code 39 characters. | PASS |
| S3-U07 | FR4 | Round-trip Code 39 indices for A–Z and digits 0–9. | PASS |
| S3-U08 | FR3/FR4 | Decode a known A in forward and reverse directions. | PASS |
| S3-U09 | FR1/FR2 | Apply tape under each line sensor and check steering sign. | PASS |
| S3-U10 | FR3 | Compare a sustained junction with a short blip. Count valid crossing once. | PASS |
| S3-U11 | FR3 | Feed noisy edges and retain the real transition. | PASS |
| S4-U01 | FR7 | Evaluate level-terrain angle arithmetic. | PASS |
| S4-U02 | FR7 | Evaluate a 45° slope and sine at 90°. | PASS |
| S4-U03 | FR7 | Calibrate with upright rest data and observe no stop. | PASS |
| S4-U04 | FR9 clarification | Feed inversion and require exactly one stop event. | PASS |
| S4-U05 | FR9 clarification | Disarm and supply upright input. Verify stop clears. | PASS |
| S5-U01 | FR10 | Feed three close readings and require confirmation. | PASS |
| S5-U02 | FR10 | Feed no-echo values after detection and observe eventual clear. | PASS |
| S5-U03 | FR12/FR13 | Profile known obstacle and select the available side. | PASS |
| S5-U04 | FR11/FR12 | Supply an empty scan and return a clear/continue profile. | PASS |
| S5-U05 | FR12 | Exercise scan geometry helpers and check known output. | PASS |

## Build and static verification executed

| ID | Requirement | Preconditions and procedure | Expected result | Actual and status |
|---|---|---|---|---|
| QA-B01 Normal MQTT firmware | FR15–FR21, NFR11/NFR14 | Build fresh baseline and candidate trees with Pico SDK 2.2.0, ARM GCC 14.3.1, sample settings and `NET=lwip MQTT=1 TEST=0`. Compare UF2 payload and hashes. | Both link and produce the same image. | **PASS.** Byte-for-byte match. The production-settings file and an operational broker were outside this build check. |
| QA-B02 Diagnostic MQTT firmware | NFR11/NFR13 | Repeat with `TEST=1`. Compare baseline and candidate diagnostic images. | Both link and produce the same image. | **PASS.** Byte-for-byte match. |
| QA-B03 Offline UF2 | NFR11 | Build reviewed source with `WIFI=none` in a temporary tree and compare the existing local UF2. | Generated image matches the local offline artifact. | **PASS.** Byte-for-byte match. |
| QA-S01 BARR-C static review | NFR12 | Use real compiler flags for both MQTT profiles and the offline profile, and include source/header lexical checks. Read the BARR-C:2018 edition supplied with the project. | All 39 translation units parse per profile. Every reported candidate has a disposition. | **PASS for analysis execution.** Compliance remains **PARTIAL**. See [quality audit](CODE_QUALITY_AUDIT.md) and [detailed findings](testing/barrc/logs/2026-11-26_audit_findings.txt). |
| QA-S02 Additional ARM diagnostics and stack usage | NFR9/NFR12/NFR14 | Recompile application sources in both profiles with extra GCC warnings, GCC analyzer and stack-usage output. Compare baseline/candidate diagnostics. | Application builds. Resolve new findings or record exact limits, tool source and remaining warnings. | **PASS for analysis execution.** Analyzer complexity limits remain. Stack numbers are individual compiler-estimated frames. See [quality audit](CODE_QUALITY_AUDIT.md) and [execution record](testing/integration/logs/2026-11-26_audit_verification.txt). |

## Reproduction

```sh
make -C testing/host run
python3 testing/integration/verify_startup.py --cc gcc --output /tmp/csc12-startup
python3 tools/telem_decode.py --selftest
python3 testing/host/test_dashboard_barcode.py
```

Use `SANITIZERS=` only where the host compiler lacks the runtimes. Install `paho-mqtt` for the Python dashboard test and `libclang` for the static checker. Build firmware profiles in disposable copies as the current make profile guard reuses one object tree. Save each clean build log and run the checker once per profile as described in the [quality audit](CODE_QUALITY_AUDIT.md).
