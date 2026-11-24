# BC8: scale-aware chatter recovery

Work is on the user-created branch `twy-barcode-smaller-` (the actual branch
name includes the trailing hyphen). The user can read the first two printed
A sizes and requested a software improvement for smaller sizes without
changing speed.

The 1 mm value was a fallback merge threshold, not a hard minimum bar size:
the clean-frame path already ran first in the capture task. However, once
fallback repair ran, it could merge genuine narrow strips below 1 mm.

`code39_decode_scan` now caps its merge threshold using captured scale:

- Check an exact clean 29-width frame before modifying its input.
- Estimate scale from complete forward/reverse marker-shaped windows. A
  reference window must also have consistent narrow widths within each
  colour and no excessively large wide elements. These reference checks
  qualify the size estimate only; existing character confidence rules stay
  unchanged.
- Use the lower median of a reference marker's six narrow widths. Prefer
  the strongest/largest qualified estimate over accidental tiny noise
  windows. If markers are obscured, use the capture median as a fallback.
- Limit merging to half the resulting narrow-width estimate, with the
  original physical 1 mm threshold as an upper cap. Very small integer
  widths can disable repair rather than inventing missing resolution.
- Zero-width or oversized input disables adaptive merging. Scratch space is
  bounded to 63 elements. Input is still decoded only with both complete
  markers, a valid character and the existing confidence checks.

Initial lower-quartile/one-third estimation reduced legacy noisy-capture
recovery and was replaced before delivery. The final estimate retains all
640/640 existing sampler/noise cases. No fixed-size fallback retry was added
that could reintroduce merging of real narrow strips.

Validation: 2766 car-logic checks pass. New decoder cases cover eight course
artwork samples at six encoder scales, both directions, with chatter at five
locations (480 cases), clean-input preservation and large leading noise.
Forty-eight production capture-to-command cases cover small A/F/W/Z scans,
both directions, clean/noisy widths and unchanged scan speed. Existing 28
navigation flows and 32 sample captures pass. Normal integrated TEST=0
firmware builds without warnings and reports BC8 plus the existing RIGHT1.

Numerical speed/sampling/filter settings, electrical configuration, width
confidence ratios, framing, line following and movement handling do not
change. No separate hardware test image is produced. Time-only captures
still have merging disabled, and the existing 20 mm span rule for selecting
distance widths is unchanged. This patch does not establish the printed
third size's physical resolution or guarantee optical detection of its bars.
