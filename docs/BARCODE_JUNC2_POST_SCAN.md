# JUNC2: wait for a fresh junction after decoding

The 8d1b09f7-2b92-4dd8-a82e-7679985e77a1 log contains two accepted forward F
frames. Both immediately enter navigation with `junction already reached -
stopping to turn`. The user reports these turns occurred after the barcode
and before the actual intersection. The file contains 63 junction reports
across the attempts, many while traversing barcode strips. This identifies
the old remembered-crossing path as a premature-turn trigger; the decoded
letter is correct in both completed captures.

JUNC2 removes navigation execution from barcode completion. A valid mapped
letter is stored and waits for a new junction event. Pre-decode crossings
cannot later consume it, including during SCAN1 fragment retries. An actual
intersection reached before decoding finishes is intentionally not reused:
the course must provide the complete barcode before the intended junction.

The line task additionally rearms its detector after every complete frame.
Both line sensors must remain white for CAR_JUNCTION_REARM_SAMPLES (20) at
CAR_PERIOD_LINE_MS (5 ms), or 100 ms. Black on either sensor restarts this
interval. Once clear, the next both-black episode must satisfy the existing
eight-sample confirmation and approach condition. This prevents an already
active crossing or immediately adjacent tail stripe from triggering the
stored command. The gate uses optical readings, not physical knowledge of
track location; sufficient clear line between barcode and junction is needed.

Scanning corrections are capped while the mission is processing an unfinished
barcode, including failed fragments. The cap is min(scan_speed/3,
scan_speed-min_move), floored at zero: production +/-5 mm/s. At a 22 mm/s
scan target the desired wheel speeds remain 17--22 mm/s instead of stopping
one wheel with the previous full +/-50 mm/s correction. Steering still follows
the indicated side; this is not blind straight driving. Full ordinary
steering returns after a complete frame or when the mission leaves scan mode.
Only desired speeds are bounded; actual low-speed motor response can still
vary and needs physical confirmation.

Unchanged: A/F/W/Z map, 22 mm/s scan target, SCAN1 hold/timeout, BC8 decoding,
RAW1 observation, sampling/filter/electrical settings, 500 ms junction dwell,
130 mm axle alignment, left/right/180-degree turn operations, and RIGHT1
handoff/search. Historical late-decode compensation in earlier notes is
superseded by this strict post-decode junction policy.

Startup reports `gate=JUNC2`. Tests cover repeated pre-decode false junctions,
black/one-black/interrupted-white clearance, one fresh confirmed crossing,
all 28 capture-to-movement flows, scan target correction bounds, unchanged
ordinary steering, all 48 small captures and recorded Z/F data. The normal
integrated TEST=0 firmware is produced; no separate hardware test image.
