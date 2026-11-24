# Dashboard MQTT barcode addition

| ID | Check | Expected result |
|---|---|---|
| INT-MBC-01 | Host C bridge and mission integration | A/F/W/Z produce the existing navigation event; invalid symbols rejected; scanner status unchanged; pending choice and stopped mission guards preserved |
| INT-MBC-02 | Dashboard HTTP with mocked MQTT client | Four exact one-byte non-retained publications; invalid requests rejected; publish failure reported; existing remote commands unchanged |
| INT-MBC-03 | Existing host regressions | Foundation, mission/obstacle/motion logic and physical barcode capture pass |

These checks do not operate hardware. Results and saved output follow below.

2026-11-11: tested the uncommitted dashboard MQTT barcode addition in the current
`yanting-barcode-merge` working tree based on `92006a1`. These are local engineering checks, not a
committed firmware qualification or hardware acceptance result.

| ID | Result | Evidence |
|---|---|---|
| INT-MBC-01 | PASS | `mqtt_barcode_host.log`: production bridge mapping, validation, pending-choice protection, and six inactive mission states |
| INT-MBC-02 | PASS | `mqtt_barcode_dashboard.log`: direct HTTP handler tests with mocked publisher; no live sockets or broker |
| INT-MBC-03 | PASS | `mqtt_barcode_host.log`: 48 foundation checks, 3222 car logic checks, physical barcode capture and 28 navigation integration flows |
| INT-MBC-04 | PASS | `mqtt_barcode_arm.log`: changed `car_net.c` and `telemetry_task.c` compile with Arm GNU 14.2, Cortex-M0+, `-Wall -Wextra -Werror`; receiver uses SDK 2.2.0 lwIP and example settings |

The saved host log includes initial Windows harness link failures followed by the
corrected passing run. Python codec golden-vector selftest also passed.
The initial MSYS sandbox launch and local HTTP socket attempt were blocked by the
environment; MSYS tests subsequently ran outside the sandbox and HTTP handlers
were tested directly. Temporary compile settings and object files were removed after verification.
No new UF2 was linked or flashed: local `config/wifi_secrets.h` is absent.
No broker-to-car or physical motion test has been performed.
