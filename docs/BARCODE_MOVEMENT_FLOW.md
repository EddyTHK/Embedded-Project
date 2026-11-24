# Verified A/F/W/Z navigation flow

Current user mapping in car_config.h:

| Decoded character | Action at the next confirmed junction |
| --- | --- |
| A | stop, align axle, turn left 90 degrees |
| F | stop, align axle, turn right 90 degrees |
| W | stop, align axle, move forward to clear the crossing |
| Z | stop, align axle, turn left 180 degrees, continue in the opposite direction |

All four characters use the same production capture and mission pipeline:

1. Require a complete Code 39 start/data/stop frame. Try both scan directions.
2. Store the mapped character and movement. Restore normal following after a
   successful scan, with the first pending instruction retained until consumed.
3. After decoding, require both line sensors white for the configured rearm
   interval (100 ms), then wait for a fresh confirmed junction event. JUNC2
   discards crossings seen before decoding; elapsed distance alone cannot
   trigger a movement.
4. Issue STOP and wait for its matching motion completion. Dwell 500 ms, then
   align using the configured 130 mm sensor-to-axle offset (provisional geometry).
5. Issue the requested 90/180-degree pivot, or the 40 mm straight crossing-clear
   movement. Clear the pending flag so the instruction is used once.
6. After a turn, require fresh tape contact during the bounded search, then slow
   follow confirmation before cruise. Straight retains its heading and resumes
   existing line following after clearing the crossing.

Other recognised characters have NAV_CMD_NONE and do not queue a navigation
movement. Recognition is broader than the four configured commands. An offline
best guess from distorted widths is never substituted for a valid frame.

## Integration evidence

test_barcode_capture.c now links the production mission_fsm.c and exercises
professor-sample A/F/W/Z widths through the actual capture-to-event code, packed
event transfer, pending storage, junction handling, stop/dwell/alignment, exact
motion operation/angle, recovery and prevention of instruction reuse.

Each combination is checked in both directions and with both time/distance
widths: 4 characters x 2 directions x 2 units = 16 scenarios. Each orientation
and unit combination runs A, F, W and Z consecutively through the same mission
instance, checking reset between commands. Expected mappings are explicitly
asserted independently of line_symbol_to_cmd. Old B/C/D and unassigned X are
checked as unmapped.

All 16 cases pass alongside 566 car-logic checks, 48 foundation checks and the
existing 32 real-sample capture cases. These checks verify software requests and
state transitions, not physical motor accuracy, sensor reliability or correct
branch acquisition. The user has reported a successful A turn and line following;
F/W/Z still need their own physical runs/logs.

This verification changes host tests, not the working controller. The normal
integrated image remains `build_make/mtk3pico_smp0_usb_cdc_wifi.uf2`, BC4 + ENC1 +
PACE1. Its startup must say `map A=left F=right W=straight Z=U-turn`; an old map
in serial indicates a different flashed image. No separate test firmware is used.
