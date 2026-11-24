# Change Requirement 1 - Minimum-bit data representation

- **Code:** this repository's `app_program/`. The work was done and measured in the
  team's earlier repository (`EddyTHK/Embedded-Systems-Project`) on branch
  `hopium2-barrc-cr1`, whose files are identical to this repository's.
  `f133c87` below is the commit before the CR1 fixes there (`hopium2-tests`).
- **Firmware:** Pico W, `SMP=0`, `NET=lwip MQTT=1`.
- **Tests:** `make -C testing/host run` (all pass, section 6).

Most of CR1 was already met on `hopium2`. The previous review found five
places where shared data or an MQTT payload was wider than needed
(D1-D5). All five are fixed. Section 4 describes each fix, and
section 7 lists what is still deliberately unpacked.

## 1. Compliance summary

| CR1 clause | Status | Where |
|---|---|---|
| Each state machine stored in the minimum bits | Met for every shared copy (3/3/2/3/3 bits); task-private working copies are a recorded design decision (section 7) | `car_types.h`, `SYS_*` fields |
| Faults as individual bits in one shared bitmask | Met: 13 faults, one bit each | `car_fault_t`, `SYS_FAULT` |
| Motion control and encoder data | Met | `motion_cmd_msg_t`, `motion_status_msg_t`, `g_motion_word` |
| Line and barcode sensing | Met, **including the ISR edge ring and the raw-pulse ring (D2, fixed)** | `nav_event_msg_t`, `g_line_word`, `line_task.c` |
| Obstacle detection | Met, **including the shared scan result (D1, fixed)** | `obstacle_event_msg_t`, `avoidance_req_msg_t`, `obs_result_t` |
| Hump estimation | Met | `terrain_event_msg_t`, `g_terrain_word` |
| Data shared between tasks / ISR and task | Met: packed words; a seqlock for the one multi-word structure | `car_status.h`, `obstacle_task.c` |
| Inter-task queue messages | Met: each message is one 32-bit word, size checked at compile time | `car_types.h` |
| MQTT telemetry and command payloads in compact binary | Met: 21 / 9 / 3-byte frames, **and the barcode map is now a 3-byte binary frame (D3, fixed)** | `telem_codec.h`, `barcode_frame.h` |
| Data representation table | Section 2 | |
| RAM and message-size comparison | Section 5 | |
| Correctness and performance | Sections 5.4 and 6 | |

## 2. Data representation table

The widths of all message fields and status-word fields are enforced by
`_Static_assert`. A width change that breaks a field fails the build.

### 2.1 States and commands

| Field | Valid range | Bits | Representation |
|---|---|---|---|
| Mission state | 8 states (INITIALISING ... STOPPED) | 3 | `SYS_MISSION` field of `g_sys_status`; telemetry, heartbeat |
| Navigation state | 8 states (LINE_FOLLOWING ... OBSTACLE_BYPASS) | 3 | `SYS_NAV` field; telemetry |
| Terrain state | 4 states | 2 | `SYS_TERRAIN` field; telemetry |
| Communication state | 5 states | 3 | `SYS_COMMS` field; heartbeat |
| Motion state | 8 states | 3 | `SYS_MOTION` field, `MW_STATE` field, `motion_status_msg_t.state` |
| Navigation command | NONE, L, R, STRAIGHT, U-TURN | 3 | `nav_event_msg_t.cmd`, `LW_CMD` field, telemetry |
| Remote command | NONE + 5 commands | 3 | `command_event_msg_t.cmd`, MQTT command frame |
| Motion operation | 8 ops | 3 | `motion_cmd_msg_t.op` |
| Navigation / terrain / avoid event type | up to 8 each | 3 | `.evt` / `.action` fields |
| Mission event source tag | 7 sources | 3 | top 3 bits of every mission-queue word (`EVT_SRC_SHIFT` 29) |
| Barcode queue full, barcode reversing | flags | 1 each | bits 27, 28 of `g_sys_status` |

### 2.2 Faults (one shared bitmask)

| Bit | Fault | Bit | Fault |
|---|---|---|---|
| 0 | motor stall left | 7 | servo |
| 1 | motor stall right | 8 | no bypass route |
| 2 | encoder left | 9 | line recovery time-out |
| 3 | encoder right | 10 | IR sensor |
| 4 | IMU | 11 | Wi-Fi loss |
| 5 | lift / inversion | 12 | MQTT loss |
| 6 | ultrasonic no echo | | |

13 bits: `car_fault_t`, `SYS_FAULT` field (bits 14-26 of `g_sys_status`),
telemetry and heartbeat. `motion_status_msg_t.faults` carries only the 4 motion
bits.

### 2.3 Physical quantities

| Field | Valid range | Bits | Representation |
|---|---|---|---|
| Target wheel speed (motion request) | 0-1023 mm/s, direction in `op` | 10 | `motion_cmd_msg_t.speed` |
| Measured wheel speed L / R | -1024 ... +1023 mm/s | 11 + 11 | two's complement fields of `g_motion_word`; telemetry |
| Move distance / turn angle | 0-4095 mm / 0-359 deg | 12 | `motion_cmd_msg_t.arg` (angle needs 9 of the 12) |
| Steering correction | -2047 ... +2047 mm/s | 12 | `g_steer_word`, biased by 2048 (no signed bit-fields) |
| Command / completion sequence | 0-15 | 4 | `motion_cmd_msg_t.seq`, `motion_status_msg_t.done_seq` |
| Encoder count L / R | full run: about 6.9 counts/mm, more than 65 535 counts on a 10 m run | 32 | `g_enc_l/r`, written only by the encoder ISR (single atomic store) |
| Encoder count in telemetry | modulo 2^16, unwrapped by the PC | 16 + 16 | telemetry (receiver takes the signed 16-bit difference) |
| Distance travelled | 0-131 071 mm | 17 in telemetry | `g_distance_mm` word; 17-bit telemetry field |
| IR raw states | 3 sensors | 3 | `nav_event_msg_t.ir_raw`, `LW_IR` field, telemetry |
| Line position | 4 values | 2 | `LW_POS` field |
| Barcode symbol | Code 39 index 0-42, 63 = none | 6 | `nav_event_msg_t.symbol`, `LW_SYMBOL` field, telemetry |
| Ultrasonic distance | 0-510 cm, 511 = no echo | 9 | `obstacle_event_msg_t.distance_cm`, `OW_DIST` field, telemetry |
| Obstacle confirmations | 0-7 | 3 | `obstacle_event_msg_t.valid_count` |
| Servo angle | 0-180 deg | 8 | `OW_SERVO` field, `scan_req_msg_t.aim_deg` |
| Ping sequence | 0-255, wrapping | 8 | `OW_SEQ` field (lets the mission count new pings) |
| Obstacle width, left/right clearance | 0-255 cm, 255 = open | 8 each | `avoidance_req_msg_t` |
| Scan request flags | retry, look, aim | 1 each | `scan_req_msg_t` |
| Hump peak height | 0-254 mm, 255 = invalid | 8 | `terrain_event_msg_t.height_mm`, `TW_PEAK` field, telemetry |
| Pitch | -51.2 ... +51.1 deg in 0.1 deg | 10 | signed field of `g_terrain_word` |
| Heading | 0-359 deg | 9 | `terrain_event_msg_t.heading_deg`, `TW_HEADING` field |
| IMU ok, peak valid, valid, provisional | flags | 1 each | `g_terrain_word`, `terrain_event_msg_t` |
| Line visible | flag | 1 | `g_steer_word` bit 12 |

### 2.4 Shared words (`car_status.h`)

| Word | Writer | Layout (bit 0 first) | Used bits |
|---|---|---|---|
| `g_sys_status` | several tasks, via `car_atomic.h` | mission 3, nav 3, terrain 2, comms 3, motion 3, faults 13, queue-full 1, reversing 1 | 29 |
| `g_motion_word` | motion task | speed L 11, speed R 11, state 3 | 25 |
| `g_line_word` | line task | IR 3, position 2, symbol 6, command 3 | 14 |
| `g_terrain_word` | IMU task | peak 8, pitch 10, heading 9, IMU ok 1, peak valid 1 | 29 |
| `g_obstacle_word` | obstacle task | distance 9, detected 1, servo 8, (6 spare), ping seq 8 | 26 |
| `g_steer_word` | line task | steer 12 (biased), line visible 1 | 13 |
| `g_enc_l`, `g_enc_r` | encoder ISR | signed count | 32 each |
| `g_distance_mm` | motion task | mm | 32 (17 used by telemetry) |
| `g_barcode_map` | radio service (MQTT) / line task (USB) | 4 × 5-bit letter codes, A=1 … Z=26, 0 = unset: left, right, straight, U-turn | 20 |

Ten 32-bit words, 40 bytes in total.

### 2.5 Inter-task queue messages (one 32-bit word each)

| Message | Queue | Fields (bits) | Used |
|---|---|---|---|
| `motion_cmd_msg_t` | motion (16) | op 3, speed 10, arg 12, seq 4 | 29 |
| `motion_status_msg_t` | mission (32) | state 3, done_seq 4, complete 1, faults 4, speed 10 | 22 |
| `nav_event_msg_t` | mission | evt 3, cmd 3, symbol 6, ir_raw 3 | 15 |
| `terrain_event_msg_t` | mission | evt 3, height 8, valid 1, provisional 1, heading 9 | 22 |
| `obstacle_event_msg_t` | mission | detected 1, distance 9, valid_count 3 | 13 |
| `avoidance_req_msg_t` | mission | action 3, width 8, clear L 8, clear R 8 | 27 |
| `command_event_msg_t` | mission | cmd 3, seq 8 | 11 |
| `scan_req_msg_t` | scan (4) | retry 1, look 1, aim 1, aim_deg 8 | 11 |

Every payload uses at most 29 bits, so the mission queue adds a 3-bit source
tag in the same word (`car_evt_pack`). All three queues are µT-Kernel message
buffers of 4-byte messages; the kernel copies each message.

### 2.6 MQTT payloads (`telem_codec.h`, MSB-first bit stream)

| Frame | Fields (bits) | Bits | Bytes |
|---|---|---|---|
| Telemetry, `robot/telemetry`, 10 Hz | version 3, type 5, seq 8, time 24, mission 3, nav 3, terrain 2, speed L 11, speed R 11, enc L 16, enc R 16, IR 3, symbol 6, nav cmd 3, hump 8, obstacle 9, distance 17, faults 13 | 161 | 21 |
| Heartbeat, `robot/status`, 1 Hz | version 3, type 5, seq 8, uptime 32, comms 3, mission 3, faults 13 | 67 | 9 |
| Command, `robot/cmd` | version 3, type 5, seq 8, command 3 | 19 | 3 |
| Barcode map, `robot/barcode/map` (+ `/status` echo) | left 5, right 5, straight 5, U-turn 5, padding 4 (zero) | 24 | 3 |

No CRC: MQTT runs over TCP, which already guarantees integrity and order.
Out-of-range values saturate at the field limit instead of overflowing into
the next field (tested, section 6).

## 3. Safe access to packed shared data

- **Single-writer words** (`g_motion_word`, `g_line_word`, `g_terrain_word`,
  `g_obstacle_word`, `g_steer_word`, `g_distance_mm`, `g_enc_l/r`): exactly
  one task or ISR writes each word, always as one whole-word store. A 32-bit
  aligned load or store is a single instruction on the Cortex-M0+, so a reader
  always sees a complete, consistent word. `g_obstacle_word` is updated by
  read-modify-write, but only inside the obstacle task, its only writer.
- **Multi-writer word** `g_sys_status`: every change goes through
  `car_atomic_set_bits`, `car_atomic_clear_bits` or `car_atomic_write_field`
  (13 call sites), which run the read-modify-write with interrupts masked
  (`DI`/`EI`). Measured length of the masked section: at most 17 cycles
  (0.14 µs) per update (section 5.4).
- **Queues**: messages are copied by the kernel, so sender and receiver never
  share storage.
- **Barcode edge ring (ISR to task)**: single-producer / single-consumer; the
  sampler callback writes only the head index (and the slot, including its
  level bit, before advancing it), the line task only the tail (D2).
- **Obstacle scan result (task to task)**: three packed words published with a
  sequence counter; the reader retries until it has one complete scan (D1).
- `car_atomic.h` refuses to compile with `SMP=1`: the DI/EI scheme is only
  valid on one core, which is the build used.
- Host test: field writes cannot spill into neighbours (`test_foundation`,
  status-word section, including a deliberately too-wide value).

## 4. Fixes made for CR1 (D1-D5)

### D1: obstacle scan result (obstacle task → mission task)

- **Before:**
  - `g_last_profile` was a 32-byte struct of `int16`/`uint8`/`bool`.
  - It was global, and the mission task read it field by field.
  - A read during a rescan could therefore mix two scans.
- **After:**
  - `g_last_profile` is `static`, private to the obstacle task.
  - The fields the mission task uses are packed into
    `g_scan_words[3]` (`obs_result_pack`, `obstacle_logic.c`):

    | Field | Range | Bits |
    |---|---|---|
    | closest obstacle | 0-510 cm | 9 |
    | width | 0-255 cm | 8 |
    | face yaw | -128 ... +127 deg | 8 (two's complement) |
    | lateral shift | ±2047 mm | 12 (two's complement) |
    | nav clearance left / right | ±2047 mm | 12 + 12 |
    | estimated width | 0-4095 mm | 12 |

    That is 73 bits in three words, 12 B instead of 32 B.
  - Out-of-range values saturate at the field limit.
- **Concurrency:**
  - The obstacle task is the only writer. It publishes with a sequence
    counter (`g_scan_seq`): odd while writing, even when done.
  - `obstacle_scan_result()` retries until it reads the same even counter
    before and after copying. The mission task therefore always sees one
    complete scan, never half of two.
  - Both tasks run on the one core and a copy takes a few cycles, so a
    retry is rare.
- **Mission side:** `build_ctx()` and `report()` in `mission_task.c` now
  call `obstacle_scan_result(&scan)`.

### D2: barcode edge ring (sampler ISR → line task) and raw-pulse ring

- **Before:**
  - `g_bc[128]` stored `{int32 pos; uint32 t_us; uint32 level}`, which is
    12 B per edge. The 1-bit level took a whole word.
  - `g_raw_pulses[128]` stored `{uint32 us; uint32 level}`.
- **After:**
  - The edge ring is split into `g_bc_pos[128]`, `g_bc_t_us[128]` and a
    128-bit level bitmap `g_bc_level[4]`. That is 1 040 B instead of
    1 536 B.
  - The raw-pulse ring is one `uint32_t` per pulse: the width in bits 0-30
    (saturated) and the level in bit 31. That is 512 B instead of 1 024 B.
  - Access goes through `bc_ring_put()` / `bc_ring_get()`.
- **Concurrency:** this is still single-producer / single-consumer. The ISR
  writes slot `head` (including its bitmap bit) before it advances `head`.
  The task reads only slots below `head`. The bitmap bit's read-modify-write
  is done only by the ISR, which is the only writer.

### D3: barcode letter mapping (MQTT and `g_barcode_map`)

- **Before:**
  - Four ASCII letters were stored in 32 bits.
  - MQTT sent 4 text bytes.
- **After:**
  - Each role holds a 5-bit letter code (A=1 … Z=26, 0 = unset), 20 bits
    in all.
  - MQTT sends one **3-byte binary frame**, MSB first: left 5 | right 5 |
    straight 5 | U-turn 5 | 4 zero bits. For example, `QHMX` is
    `8A 1B 80`.
  - The status echo uses the same format. `00 00 00` means unconfigured.
- **Validation:** the car rejects:
  - any length other than 3;
  - a code that is 0 or above 26;
  - nonzero padding;
  - duplicate letters.

  The previous mapping stays in force after a rejected frame.
- **Code:**
  - `barcode_frame.h` holds pure pack/unpack functions with no kernel or
    lwIP dependency, used by `car_net.c`.
  - `barcode_map.h` keeps its API (`barcode_map_apply(letters)`,
    `barcode_map_lookup(symbol)`), so the USB build and the line task are
    unchanged.
  - The dashboard (`tools/dashboard.py`) has matching `pack_mapping()` /
    `unpack_mapping()` functions.
  - The README topic table is updated.
- **Compatibility:**
  - The car firmware and the dashboard in this repository must be used together.
  - An old dashboard's 4-byte text map is rejected, safely.

### D4: mission barcode FIFO

- **Before:** each entry was a `uint8_t` command plus a `char` symbol.
- **After:** `mission_barcode_t { uint16_t cmd:3; uint16_t symbol:7; }`.
  The struct size is still 2 B because of alignment, but it now uses
  10 bits instead of 16.

### D5: telemetry ring slot header

- **Before:** `topic` and `len` each took one byte.
- **After:** both share one byte: `topic:1`, `len:5`. The ring is 800 B
  instead of 832 B.

## 5. RAM, message size and timing (Week 13 comparison)

All figures are from `testing/cr1/measure_cr1.sh` on this firmware
(`arm-none-eabi-gcc 13.2`, `-mcpu=cortex-m0plus -O2`). The full output is in
`testing/cr1/logs/2026-11-24_cr1_measurements.txt`.

### 5.1 CR1 data, before vs after

`testing/cr1/footprint_after.c` declares the data with the firmware's real
types and sizes. `testing/cr1/footprint_before.c` declares the same data with
one `int`/`float` per field, one `int` per state and per fault flag, and JSON
text in the telemetry ring (the "before" representation defined in
`testing/host/test_foundation.c`). Queue depths and ring sizes are the same
in both. Both files are compiled for the RP2040 and their symbols measured.

| Data | Before (B) | After (B) | Saved |
|---|---|---|---|
| Shared status, faults and sensor words | 168 | 40 | 128 |
| Mission event queue (32 messages) | 1 152 | 256 | 896 |
| Motion request queue (16) | 384 | 128 | 256 |
| Scan request queue (4) | 80 | 32 | 48 |
| Telemetry frame ring (32 slots) | 8 320 | 800 | 7 520 |
| Obstacle scan result, D1 (+ sequence counter) | 32 | 16 | 16 |
| Barcode edge ring, D2 | 1 536 | 1 040 | 496 |
| Raw-pulse ring, D2 | 1 024 | 512 | 512 |
| Mission barcode FIFO, D4 | 40 | 10 | 30 |
| **Total** | **12 736** | **2 834** | **9 902 (78 %)** |

The obstacle task still keeps its full working profile `g_last_profile`
(32 B) privately. Only the packed result is shared, which is what CR1 asks
for (section 7).

### 5.2 Whole firmware

| Build | text | data | bss | Static RAM |
|---|---|---|---|---|
| `f133c87` (`hopium2-tests`, before the fixes) | 393 392 | 128 | 84 600 | 84 728 B |
| this repository | 393 908 | 128 | 83 576 | 83 704 B (-1 024) |

The CR1 fixes save 1 024 B of RAM and add 516 B of flash
(seqlock, packing and frame code). Symbol by symbol:

| Symbol | `f133c87` (B) | this repository (B) |
|---|---|---|
| `g_bc` → `g_bc_pos` + `g_bc_t_us` + `g_bc_level` | 1 536 | 1 040 |
| `g_raw_pulses` | 1 024 | 512 |
| telemetry ring `g_slots` | 832 | 800 |
| `g_last_profile` (now private) + `g_scan_words` + `g_scan_seq` | 32 | 32 + 16 |
| `g_map_data` (MQTT receive buffer) | 4 | 3 |
| `g_fsm` (mission state, includes the barcode FIFO) | 508 | 512 (alignment of the 16-bit entries) |

There is no pre-CR1 firmware to build, because the packed format was in the
first commit. Now: 83 704 B static RAM plus 416 B of kernel message buffers,
84 120 B in all (31.1 % of the RP2040's 264 KB). The pre-CR1 estimate is that
plus the 9 902 B saved in 5.1: 94 022 B (34.8 %).
Most of the remaining RAM is lwIP buffers (about 53 KB), the kernel tables and
the USB stack.

### 5.3 Message sizes

From `testing/host/test_foundation`. Struct sizes are the same on the RP2040,
where `int` is 4 bytes as on the PC.

| Message | Before (B) | After (B) |
|---|---|---|
| motion request | 20 | 4 |
| motion status | 32 | 4 |
| navigation event | 24 | 4 |
| terrain event | 20 | 4 |
| obstacle event | 12 | 4 |
| avoidance request | 16 | 4 |
| command event | 16 | 4 |
| All 7 queue messages | 140 | 28 |
| Shared status + faults | 72 | 4 |
| Telemetry payload (MQTT) | 239 (JSON) | 21 |
| Heartbeat payload (MQTT) | 41 (JSON) | 9 |
| Command payload (MQTT) | 14 (text) | 3 |
| Barcode map (MQTT), D3 | 4 (text) | 3 |
| Barcode map status (MQTT), D3 | 4 (text) | 3 |
| Telemetry traffic at 10 Hz | 2 390 B/s | 210 B/s |

### 5.4 Timing

`testing/cr1/cycle_count.py` executes the real firmware functions instruction
by instruction in a Cortex-M0+ emulator, counting ARMv6-M cycles at 125 MHz.
It assumes the code is already in the XIP cache, so a cold first call from
flash is slower.

| Operation | Instructions | Cycles | Time |
|---|---|---|---|
| Telemetry frame, packed (best ... worst bit pattern) | 2 280 ... 3 966 | 3 218 ... 5 362 | 25.7 ... 42.9 µs |
| Telemetry frame, JSON with `snprintf` (before) | 20 519 | 29 816 | 238.5 µs |
| Heartbeat frame, packed (worst) | 1 619 | 2 201 | 17.6 µs |
| Command frame decode | 470 | 632 | 5.1 µs |
| Barcode map validate + apply (5-bit codes) | 132 | 164 | 1.3 µs |
| Obstacle scan result pack, D1 (every field saturated) | 69 | 99 | 0.8 µs |
| Obstacle scan result unpack, D1 | 35 | 54 | 0.4 µs |
| Obstacle scan result read with the sequence check, D1 | 58 | 101 | 0.8 µs |

The packed telemetry encoder is 5.6 to 9.3 times faster than formatting the
same data as JSON, and sends 11 times fewer bytes. At 10 Hz it uses 0.04 % of
the CPU, against 0.24 % for JSON.

Critical sections (interrupts masked):

| Operation | Masked cycles | Longest masked section |
|---|---|---|
| Status-word update (`car_net_bridge_state`: field write + clear + set) | 40 | 17 cycles = 0.14 µs |
| Telemetry ring push (21-byte frame) | 225 | 1.8 µs |

Both are far shorter than the fastest periodic deadline (the 2 kHz barcode
sampler, 500 µs) and the 1 ms kernel tick. Masking therefore cannot delay a
control task or the sampler by a measurable amount. The D1 seqlock masks no
interrupts.

## 6. Correctness

| Evidence | Result |
|---|---|
| 50 compile-time checks that every field holds its range and every message is one word (`_Static_assert`) | hold: the RP2040 firmware builds |
| `test_foundation` (codec, saturation, field isolation) | 48 passed |
| `test_car_logic`, including the new `test_obs_result_pack`: every field at its limits, saturation of out-of-range values and sign handling | 5 027 passed |
| `test_barcode_capture`: edge ring and bitmap round trip, raw-pulse packing and saturation | pass |
| `test_mqtt_mapping_transport`: 3-byte frame against a hand-computed value (`QHMX` = `8A 1B 80`), every fragmentation split, rejection of duplicate letters, code 0, code 31, nonzero padding and wrong lengths, the echo frame | pass |
| `test_mqtt_barcode`: all A-Z letters in all four roles, unconfigured boot | pass |
| `test_net_recovery` | 37 passed |
| `test_on_target` (on-target checks run on the PC) | 28 passed |
| `test_dashboard_barcode.py`: dashboard packs `8A 1B 80`, rejects malformed status frames, `00 00 00` = unconfigured | pass |
| `telem_decode.py --selftest`, `verify_startup` | pass, 27 scenarios |
| Compiler, `-Wconversion -Wsign-conversion -Wsign-compare` | 0 warnings in `app_program/` |
| On the car | **to be done:** barcode turns with a mapping sent from the dashboard, an obstacle bypass, and telemetry on the dashboard |

The firmware image changed with these fixes, which is expected because the
data layout changed. A car run is needed before merging.

## 7. Deliberate design decisions

State these in the report as design decisions, not as gaps.


| Data | Why it is not packed |
|---|---|
| Task-private working state: `mission_fsm_t` 512 B, `terrain_t` 388 B, `motion_ctrl_t` 180 B | Not shared, so CR1's sharing and message clauses do not apply. Kept at native width because every access in the control loops would otherwise need a mask and shift. The shared copies of these states are packed (section 2.1). |
| The clean-edge ring in `line_task.c`, which only the task uses | Task-private, as above. |
| The 32-bit encoder counts `g_enc_l/r` | A 10 m run needs more than 16 bits. Telemetry sends the counts modulo 2^16. |

## 8. Reproduce

```sh
make -C testing/host run                              # correctness (all host tests)
python3 tools/telem_decode.py --selftest              # PC decoder = C encoder
cd build_make && make NET=lwip MQTT=1 PICO_SDK_PATH=<sdk> -j8 && cd ..
pip install unicorn capstone pyelftools
testing/cr1/measure_cr1.sh build_make/mtk3pico_smp0_usb_cdc_wifi_lwip_mqtt.elf
```

/*** end of file ***/
