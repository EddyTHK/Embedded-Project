# BC4: preserve slow scans and require post-turn tape evidence

This change updates the normal integrated TEST=0 firmware in place. ENC1's
2500 counts/revolution and PACE1's 50/22/45 mm/s cruise/scan/turn speeds remain.
The Code 39 patterns, full-frame acceptance rules, 2 kHz sampler and 3 ms filter
are unchanged. There is no standalone barcode test firmware.

## Evidence

The latest supplied PACE1 run enters LINE_RECOVERY at approximately 193 mm while
the first barcode capture is still in progress. It changes from scan speed to
recovery movement and then cruise before the final transitions arrive. The
capture ends with 35 distorted widths, followed by a junction with no pending
command. No complete A was decoded in that run.

The first twenty measured widths are consistent with a reversed start marker,
the A payload and intervening gaps. They are insufficient without the stop
marker; the decoder correctly rejected the damaged tail. Host coverage uses
that observed prefix with an explicitly synthetic clean stop marker to check
framing. It does not claim the failed physical capture was decoded.

The line logic has a four-second white/white ambiguity guard for straddling
sensors. A long centred scan can exceed that interval, because white/white also
means the tape is between the sensors. Starting a recovery manoeuvre mid-scan
can therefore disturb the final bars. A second issue is that post-turn recovery
previously accepted `line_visible`, which can mean only not-yet-declared-lost.

## Changes

- While OPERATIONAL/BARCODE_PROCESSING has a live capture receiving edges within
  the last two seconds, cap only the white/white loss age. Leave line steering
  and its release/growth logic active. Black sensor readings retain their normal
  steering meaning. This evidence guard ends if edges go stale, the capture
  ends, mission/navigation mode changes, or capture age reaches 30 seconds.
  It does not manufacture a barcode or accept a missing stop marker.
- Increase mission scan timeout from 10 to 30 seconds to match the existing
  bounded capture lifetime; large paper prints at 22 mm/s can take over 10 s.
- On a valid mapped decode, retain the pending letter but restore cruise to
  reach the junction. Further scans cannot replace the pending instruction or
  slow the approach again. A junction encountered during the scan retains the
  existing bounded late-decode handling.
- After a barcode left/right/U-turn completes, enter mandatory fresh-tape
  recovery rather than trusting white/white visibility. Pivot about the nominal
  completed heading, first toward the commanded turn. Relative sweep offsets
  are 10,20,30,40,-10,-20,-30,-40,0 degrees, mirrored for right turns. No blind
  forward search leg is issued. Encoder geometry/accuracy still determine the
  physical angles.
- A one-black/one-white reading must persist for at least 60 ms across mission
  ticks (normally about 100 ms at 50 ms tick spacing). Both-white, both-black,
  and old LINE_FOUND events cannot finish this search. On confirmation, cancel
  the pivot using a new motion sequence and follow slowly. Require at least
  10 mm travel and 300 ms before returning to cruise, with line-visible state
  and without a both-black crossing reading at promotion.
- The existing eight-second recovery deadline stops with a fault if recovery
  fails. Pause, E-stop, obstacle handling and faults cancel the new recovery
  state. Straight navigation has no heading-changing turn and retains its
  existing crossing-clearance behaviour.

## Verification

Host suite: 566 car logic checks, 48 foundation checks, existing 640/640 noisy
sampler trials and 32 real-sample capture direction/unit cases pass. Regression
checks cover an eleven-second white/white scan with fresh edges, expiry of scan
protection and continued normal loss detection, all turn directions, rejection
of stale visibility/LINE_FOUND/crossing readings, slow-follow confirmation,
stale pivot completion, bounded right-turn sweep, and recovery timeout stopping.
These checks do not prove physical optical contrast, turn alignment or branch
selection with only two digital line sensors.

The normal SMP=0 USB CDC WiFi TEST=0 firmware is built and checked against its
UF2 payload. Existing startup fault injection is also run. Logs and verification
are saved under this chat's external scratch folder `barcode-bc1/bc4-*`.

## Physical check

Flash the usual `build_make/mtk3pico_smp0_usb_cdc_wifi.uf2`; confirm BC4, ENC1 and
PACE1 in serial. Keep sensor placement/sensitivity unchanged for the comparison.
Repeat A before the crossing and save the whole serial log/video. Expect:

```text
[line] barcode scan guard: retaining line follow while edges arrive
[line] barcode *A* ...
[barcode] stored=A action=left; waiting for junction
[barcode] stored=A consumed at junction
[mission] ... post-turn search - waiting for fresh tape
[mission] ... post-turn tape confirmed - slow line follow
[mission] ... post-turn line reacquired - cruise
```

A small extra corrective pivot after the nominal turn is intentional. If the
new search cannot find tape, inspect physical axle alignment/sensor geometry
from the video rather than weakening the evidence requirement. Optical missed
edges remain possible; the scan guard fixes an observed software interruption,
not every possible cause of the reported one-in-three recognition rate.
