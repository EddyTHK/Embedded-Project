# SMOOTH2: reduce scan steering overshoot

Supersedes SMOOTH1 scan steering. Forward targets, wheel PI gains, barcode
capture, junction gates and all navigation turns are unchanged.

SMOOTH1 used the same slow slew when building and removing correction. A
strong left correction could therefore remain positive after the right
sensor detected tape. White/white also fed the tracker's 120 ms remembered
correction through this slow slew. Those delays can contribute to weaving;
the logs alone do not establish that they are its only physical cause.

During operational barcode processing, SMOOTH2:

- Builds correction by 1 mm/s per 5 ms update, retaining full eventual strength.
- Cancels a stale opposite correction to zero on a sensor-side change, then
  builds toward the newly detected side on subsequent updates.
- Ignores the normal tracker's remembered white/white correction and unwinds
  toward zero by 4 mm/s per update (at most 65 ms from maximum correction).
- Holds straight immediately on both-black input, without changing junction
  acceptance or consuming any navigation command.

Normal line follow and turn recovery retain their existing tracker behavior.
Line loss bypasses shaping. Two straddling digital sensors cannot measure
continuous lateral error, so physically straight travel still needs checking;
white/white can also mean off-track and the existing loss guard remains.

Host regressions exercise the real tracker's centred release through the
shaper, direct left/right reversal, alternating contacts, sustained drift,
both-black straightening, and bypass outside scanning. The regular integrated
TEST=0 firmware is the flash artifact; no separate hardware test build.
