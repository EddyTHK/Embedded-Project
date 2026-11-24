# SMOOTH1: gradual steering during barcode capture

The manual scan decoded A with BC8/JUNC3, while driving remained unreliable.
That does not establish a motion-only cause, but abrupt line corrections are
a concrete source of movement variation: the normal tracker requests an
initial +/-15 mm/s correction in a single 5 ms update at a 22 mm/s scan target.

During operational barcode capture only, the published correction now moves
toward the normal tracker request by at most 1 mm/s per line update (5 ms).
It starts from the last published correction, eases out when centred, and
retains the full +/-50 mm/s request on sustained drift. This is a rate limit,
not the magnitude cap removed in JUNC3. A brief alternating left/right input
therefore cannot immediately reverse a strong steering command.

The existing SCAN1 mission logic retains the 22 mm/s forward target across
incomplete fragments. Actual wheel speeds still change for steering, and
strong sustained corrections can still stop the inner wheel. This change
does not guarantee constant physical speed or fix unresolved sensor gaps.
The response delay is a tradeoff: maximum correction takes 250 ms from zero.

Outside barcode processing, and immediately on line loss, steering bypasses
this rate limit. Decode rules, GPIO sampling/filtering, pending commands,
fresh-junction gating, turn operations, motor PI gains and scan speed stay
unchanged. No separate hardware test firmware is introduced.

Host checks cover alternating contacts, sustained corrections both ways,
centred release, scan entry and loss/cruise bypass, alongside the existing
capture and complete navigation regression suite. Physical scan repeatability
and tracking response still need confirmation on the car.
