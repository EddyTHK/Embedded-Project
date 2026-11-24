# Runtime barcode mapping requirement

Base: `92006a1` plus uncommitted changes on `yanting-barcode-merge`.
The previous fixed-map dashboard test record describes the earlier implementation;
this record covers its replacement with instructor-configurable mapping.

| ID | Check | Expected |
|---|---|---|
| INT-RMAP-01 | Physical A-Z captures in each movement role, forward/reverse | All 208 capture-to-event cases use the received mapping |
| INT-RMAP-02 | Production bridge and lookup | Unconfigured boot, every A-Z letter in every role, invalid maps preserve old map, mission guards remain |
| INT-RMAP-03 | Production MQTT callbacks with host lwIP doubles | Fragmented maps reassemble atomically; invalid/truncated/oversized maps rejected; applied-map confirmation and reconnect subscriptions work |
| INT-RMAP-04 | Dashboard handlers and mocked MQTT | Four distinct letters sent in correct order; publish is not confirmation; invalid input rejected; car reset clears confirmed map; existing commands pass |
| INT-RMAP-05 | Existing regressions | Foundation, motion, obstacle, navigation and physical scan behavior pass |
| INT-RMAP-06 | Pico compilation | Modified firmware sources compile against production headers |

2026-11-11 results (uncommitted working tree):

| IDs | Result | Evidence |
|---|---|---|
| INT-RMAP-01/02/03/05 | PASS | `mqtt_runtime_mapping_host.log`: 208 A-Z physical capture simulations, all 104 letter/role bridge combinations, transport fragments and acknowledgement, 48 foundation checks, 3222 existing car-logic checks, physical scanner and navigation regressions |
| INT-RMAP-04 | PASS | `mqtt_runtime_mapping_dashboard.log`: handler tests with mocked MQTT; browser JavaScript also passes Node syntax check |
| INT-RMAP-06 | PASS | `mqtt_runtime_mapping_arm.log`: all four modified C sources compile for Cortex-M0+ with production kernel/lwIP headers and `-Wall -Wextra -Werror` |

Python codec golden-vector selftest passed. The host log preserves an initial
missing `<stdbool.h>` compile failure followed by the corrected passing runs.
An additional existing startup fault-injection harness could not link because
its doubles omit `barcode_sampler_task` used by the unchanged `subsystem3.c`;
see `mqtt_runtime_mapping_startup.log`. That harness was left unchanged.

These host checks do not qualify physical sensor behavior or demonstrate a live
PC/broker/car connection. No UF2 was linked or flashed; local Wi-Fi configuration
is absent. Arm compilation used dummy connection constants from the host fixtures,
with real firmware/lwIP headers. Mapping is RAM-only and must be sent after boot.
