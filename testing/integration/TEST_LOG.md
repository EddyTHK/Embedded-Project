# Integration â€” test log

Tests that two or more subsystems work together. There is one test (or more) for every interface listed in TEAM.md section 5. Both owners agree on the test and sign off the result.

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| INT-01 | samples flow from S2 to S3 (â‰¥ 5 in 2 s) | IF-01, IF-02 | auto | `subsystem3_test.c` | `[TEST] INT-01 PASS` |
| INT-02 | summary lines flow from S3 to S4 (â‰¥ 2 in 3.5 s) | IF-03 | auto | `subsystem4_test.c` | `[TEST] INT-02 PASS` |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone appâ€¦).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| YYYY-MM-DD | INT-01 | `abc1234` | | PASS / FAIL | `logs/YYYY-MM-DD_â€¦.txt` | |


## Professor-template migration - 2026-10-29

The INT-01/INT-02 rows above are professor-provided demonstration examples,
retired with the sample application. Their placeholder result row is not a run.

### Test cases

| ID | Method / check | Expected |
|---|---|---|
| INT-101 | Recovered foundation and logic host suites before/after relocation | Same 48 + 170 passing checks and simulation outputs |
| INT-102 | Host fault injection into real lifecycle/startup, with RTOS/HAL doubles | 25 scenarios; init before starts, failure gate closed, test-mode isolation |
| INT-103 | Arm compile all 39 app translation units with real kernel headers; APP_TEST=0 and 1 | No warnings/errors with -Wall -Wextra -Werror |
| INT-104 | Professor GNU Make application object targets, normal and TEST=1 | All shallow-discovered application sources compile |
| INT-105 | Full default and TEST=1 Make builds | Linked ELF/UF2; dependencies must match template |
| INT-106 | MQTT-enabled S1 source with installed lwIP headers, compile only | No warnings/errors; no connectivity claim |
| INT-107 | Python decoder golden vector | Matches C binary codec |
| INT-108 | Static layout/provenance/source checks | 13 checks pass, including 237 professor kernel files and unchanged pure algorithms |

### Results

All runs identify baseline `26e13d5` plus this uncommitted migration. Staged
application/build inputs are identified exactly by the saved
`logs/2026-10-29_template_migration/tested-source-sha256.json`; the final repository
copy is verified against those hashes. No commit was created to run the tests.
Compiler/runtime identities: MinGW GCC 14.2.0, Arm GCC 10.3.1, installed Pico SDK
1.5.1. WSL Ubuntu is unavailable; GNU Make was run from existing MSYS tools.

| Date | ID | Result | Evidence under logs/2026-10-29_template_migration | Limits |
|---|---|---|---|---|
| 2026-10-29 | INT-101 | PASS | before/test_foundation.log, before/test_car_logic.log, work/test_foundation.log, work/test_car_logic.log, host-make.log | 218 host checks per tree; no sanitizer runtime installed |
| 2026-10-29 | INT-102 | PASS | startup/results.json and compile-test0/1.log | 25 scenarios; mocked RTOS/HAL, not target timing |
| 2026-10-29 | INT-103 | PASS | arm-results.json, arm-test0/1/*.log | 39 sources per profile, application compilation only |
| 2026-10-29 | INT-104 | PASS | make-results.json, make-application-normal.log, make-application-test.log | WIFI=none, USB defines, object targets only |
| 2026-10-29 | INT-105 | BLOCKED | make-default.log, make-test.log, firmware-normal.log | SDK 1.5.1 lacks pico.h at expected 2.x include layout; no complete link/UF2 |
| 2026-10-29 | INT-106 | PASS | network/compile.log | Real installed lwIP headers, public example settings; no service/link/broker test |
| 2026-10-29 | INT-107 | PASS | decoder.log | Python --selftest only |
| 2026-10-29 | INT-108 | PASS | layout.log, docs/template-source-sha256.json, docs/recovered-behaviour-sha256.json | Static structure and byte hashes only |

### Commands

```sh
make -C testing/host SANITIZERS= CC=gcc
python testing/integration/verify_startup.py --cc gcc --output <log-output-directory>
python testing/integration/verify_layout.py
python tools/telem_decode.py --selftest
cd build_make
make PICO_SDK_PATH=<existing-sdk-junction> -j8
make TEST=1 PICO_SDK_PATH=<existing-sdk-junction> -j8
```

Exact expanded compiler commands and source/object target lists are preserved
in the logs/JSON rather than abbreviated here. Application-only Make runs used
`SMP=0 CONSOLE=usb_cdc WIFI=none`, with TEST=0 or TEST=1 and all 39 explicit object
targets. Complete Make runs used the default `SMP=0 CONSOLE=usb_cdc WIFI=cyw43
NET=none MQTT=0` profile, with TEST=0 or 1. They both remain blocked.

Earlier verification setup failures and the corrected harness warning are
recorded in attempt-notes.log; they are not hidden as passing firmware tests.
No flashing, serial/hardware access, calibrated measurements or physical tests
were performed. None of the new on-target subsystem checks has been run.


## Startup regression follow-up - 2026-10-29

INT-102: PASS, 25 host scenarios using baseline `3ac04e0` plus the uncommitted
lifecycle-name fix. The harness now links the real mission algorithm, so it
also detects duplicate startup/algorithm symbols. The pure algorithm interface
is unchanged. This is software integration verification, not a physical car test.
Raw compiler transcripts and machine-specific build receipts are retained locally
outside the repository. Reproduce with `verify_startup.py` and an installed C
compiler; direct its `--output` to a local directory outside the repository.


## Verification of main - 2026-11-24

The 2026-10-29 results above were run in the recovery repository. Their evidence
files (`logs/2026-10-29_template_migration/`, the hash inventories in `docs/`) and
`verify_layout.py` were not carried into this repository, so INT-108 cannot be
re-run here. The rows above are kept unchanged as history.

This run is on `main` at `cd6d3c6` (all five buddies' Round 2 merged), plus the
template line-ending restore. Host: Ubuntu, GCC 13 with ASan/UBSan. Firmware:
Arm GCC 13.2, Pico SDK 2.2.0, `NET=lwip MQTT=1`.

| Date | ID | Result | Evidence | Limits |
|---|---|---|---|---|
| 2026-11-24 | INT-101 | PASS | `make -C testing/host run`: test_foundation 48, test_car_logic 5 027, test_net_recovery 37, test_on_target 28 passed; barcode capture and both MQTT mapping tests PASS | Host simulation only |
| 2026-11-24 | INT-102 | PASS | `verify_startup.py`: 27 start-up scenarios | Kernel/HAL test doubles, not target timing |
| 2026-11-24 | INT-105 | PASS | Normal and `TEST=1` firmware link; normal `.uf2` sha256 starts `690d74d096d6a1d1`, identical to the reviewed `hopium2-barrc-cr1` build | No flashing or car run |
| 2026-11-24 | INT-107 | PASS | `telem_decode.py --selftest` and `test_dashboard_barcode.py` | PC side only |

No flashing, hardware access or car run was performed for these results.
