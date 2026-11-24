# RIGHT1: smoother F/right turn handoff

Scope: the user reports A/left and Z/U-turn are satisfactory. Improve only
F/right turn acquisition; retain the BC7 barcode pipeline and movement map.

Evidence: the supplied 32-second clip shows a right pivot followed by extra
rotation and correction before following tape. The matching F log (attachment
19927135-6bad-4df1-81b8-d39bf70aea72) confirms correct reverse F decoding,
junction consumption, repeated post-turn search steps, then successful tape
confirmation and cruise. The old main pivot ignored tape and always waited
for encoder completion; its fallback then searched 40 degrees farther right
before reversing. The logs do not establish an exact physical turn angle.

Changes are limited to mission control:

- Right 90-degree pivots use the lower of turn speed and search speed
  (production 34 instead of 45 mm/s). Left 90 and left 180 retain 45 mm/s.
- During the main right pivot, tape can end the pivot early, provided the
  sensors have first reported white/white and mean wheel travel since pivot
  start exceeds the calculated arc for about 60 degrees (59 mm at 114 mm
  track). This excludes incoming tape and very early contact; encoder travel
  is only an approximate angle gate, not a physical heading measurement.
- Single-sensor black must persist across observations for at least 20 ms.
  The mission tick is 50 ms, so tick-only confirmation normally needs two
  observations 50 ms apart. Both-black and white/white do not confirm tape.
- On confirmation, a new sequence cancels the remaining pivot and follows
  slowly at 22 mm/s. The existing 300 ms / 10 mm follow verification then
  permits cruise. Completion messages from the interrupted pivot are stale.
- If the main turn finishes without confirmed tape, right fallback searches
  left first (10, 20, 30, 40 degrees), then the opposite side, within the same
  +/-40-degree bound and recovery deadline. Right fallback contact uses the
  same 20 ms confirmation. Left/U-turn search and 60 ms confirmation remain
  unchanged.

The barcode profile stays BC7. Startup adds `[nav] profile=RIGHT1`.
No sensor, motor polarity, geometry, barcode classification or sampling
settings change. No IMU heading is used for steering.

Validation: 1515 car-logic checks pass, including explicit guarded right
capture, short-pulse rejection, stale completion rejection, cruise handoff,
and left/U-turn non-interference. All 28 capture-to-navigation flows, 32
sample capture cases and recorded Z/F checks continue to pass. The normal
TEST=0 integrated firmware builds without warnings. Physical improvement
must be confirmed on the car; no separate hardware test image is created.
