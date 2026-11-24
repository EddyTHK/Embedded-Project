# SCAN1: keep the low target through incomplete barcode fragments

The user observed forward bursts while traversing a barcode and requested
slow, steady scanning until the barcode ends. Earlier logs show invalid
fragments switching BARCODE_PROCESSING to LINE_FOLLOWING and measured wheel
speeds returning near cruise before a later fragment restarts scanning.

Previously an invalid capture commanded 50 mm/s cruise; the next capture
commanded 22 mm/s. A distance-gap rejection did not establish that the car
had physically left the barcode, especially when input transitions were
missing. Those alternating commands could accelerate through remaining bars.

SCAN1 retains the existing 22 mm/s FOLLOW_LINE command and barcode state
through invalid fragments. New fragment starts do not resend speed commands,
reset the scan episode's deadline, or erase a junction already observed
during that episode. A complete valid frame retains normal behavior: store
the mapped command and resume cruise until the junction, or resume normal
following for an unmapped character. Late complete-frame decoding still
compensates for distance travelled past the junction.

The original 30-second scan timeout is retained, measured from the first
fragment. It deliberately releases to cruise with `barcode scan expired -
resume cruise`; retries cannot extend it indefinitely. Line recovery,
obstacles, pause, emergency stop and faults retain their existing priority.
False starts can therefore keep the car slow until a valid frame, override,
or timeout. This is an explicit tradeoff to avoid speed bursts during an
unreadable code. It is not a guarantee of identical measured wheel speeds:
line steering and the existing feedback controller remain active.

Startup reports `pace=SCAN1` alongside BC8, RAW1 and RIGHT1. No sampling,
filtering, classifier, motor tuning, geometry or turn-sequence settings change.
No missing strips are inferred and no movement is executed without a valid
mapped character. This removes command-level acceleration after invalid
fragments; it does not establish why the smallest code has missing transitions.

Validation: 2794 car-logic checks pass. Dedicated cases cover repeated invalid
fragments/retries without cruise commands, a fixed episode deadline, valid
mapped/unmapped release, late-junction compensation and E-stop. All 28
capture-to-navigation flows also inject an invalid fragment/retry before
decoding; 48 small captures, 640 noisy sampler cases, BC7 framing, RAW1 and
right-handoff checks remain passing. Normal integrated TEST=0 firmware
builds without warnings. Physical scan smoothness requires the next run.
