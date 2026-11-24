#!/usr/bin/env bash
# CR1 evidence: RAM footprint, message sizes and timing, before vs after.
#
#   testing/cr1/measure_cr1.sh <firmware.elf>
#
# Needs: arm-none-eabi-gcc (the firmware toolchain), gcc (host tests),
#        python3 with unicorn, capstone and pyelftools
#        (pip install unicorn capstone pyelftools).
# Build the firmware first (build_make: make NET=lwip MQTT=1 ...) and pass
# its .elf.  Nothing here touches the car or changes the firmware.
set -euo pipefail
ELF=${1:?usage: measure_cr1.sh <firmware.elf>}
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
APP=$ROOT/app_program
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
CF="-mcpu=cortex-m0plus -mthumb -O2 -fno-common -ffreestanding -std=gnu11"

echo "# CR1 measurements - $(date +%F)"
echo "# commit: $(git -C "$ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)"
echo "# firmware: $(basename "$ELF")"
echo "# toolchain: $(arm-none-eabi-gcc --version | head -1)"
echo

echo "## 1. Whole-firmware memory (arm-none-eabi-size, after CR1)"
arm-none-eabi-size "$ELF"
echo

echo "## 2. Application globals in the firmware (bytes, from the ELF symbol table)"
arm-none-eabi-nm -S -t d --size-sort "$ELF" | awk '$3 ~ /^[bBdD]$/' |
  grep -E " (g_sys_status|g_barcode_map|g_motion_word|g_enc_l|g_enc_r|g_distance_mm|g_line_word|g_terrain_word|g_obstacle_word|g_steer_word|g_slots|g_bc_pos|g_bc_t_us|g_bc_level|g_raw_pulses|g_scan_words|g_scan_seq|g_map_data|g_ring|g_fsm|g_terrain|g_ctrl|g_last_profile|g_quad_l|g_quad_r)$" |
  awk '{printf "  %-16s %6d\n", $4, $2}'
echo

echo "## 3. RAM for the CR1-affected data, compiled for the RP2040 (before vs after)"
arm-none-eabi-gcc $CF -I"$APP" -I"$APP/subsystem1" -I"$APP/subsystem5" -I"$ROOT/include" -I"$ROOT/config" \
    -c "$HERE/footprint_after.c" -o "$TMP/after.o"
arm-none-eabi-gcc $CF -c "$HERE/footprint_before.c" -o "$TMP/before.o"
for o in before after; do
  echo "### $o"
  arm-none-eabi-nm -S -t d --size-sort "$TMP/$o.o" | awk '{printf "  %-16s %6d\n", $4, $2; s+=$2} END {printf "  %-16s %6d\n", "TOTAL", s}'
done
echo

echo "## 4. Message sizes (host test, same struct widths as the RP2040: int = 4 B)"
gcc -std=c11 -O1 -DCAR_HOST_TEST -I"$APP" -I"$APP/subsystem1" -o "$TMP/test_foundation" \
    "$ROOT/testing/host/test_foundation.c" "$APP/subsystem1/bitpack.c" "$APP/subsystem1/telem_codec.c"
"$TMP/test_foundation" | sed -n '/CR1 size comparison/,/airtime/p'
echo

echo "## 5. Timing: firmware functions run instruction by instruction (Cortex-M0+ model)"
python3 "$HERE/cycle_count.py" "$ELF" telem_encode_best telem_encode_worst \
    heartbeat_encode_worst command_decode atomic_status_update barcode_map_apply telem_ring_push \
    obs_result_pack obs_result_unpack obstacle_scan_result
echo
echo "### before: JSON telemetry with newlib-nano snprintf (same toolchain, same model)"
arm-none-eabi-gcc $CF --specs=nano.specs --specs=nosys.specs -u _printf_float -nostartfiles \
    -T "$HERE/harness.ld" -o "$TMP/legacy_json.elf" "$HERE/legacy_json.c" 2>/dev/null
python3 "$HERE/cycle_count.py" "$TMP/legacy_json.elf" legacy_json_encode
