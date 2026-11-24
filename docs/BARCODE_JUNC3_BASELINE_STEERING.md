# JUNC3: restore successful scan steering, retain fresh-junction gating

The user correctly pointed out that the smallest F had decoded in the
8d1b09f7-2b92-4dd8-a82e-7679985e77a1 log; its problem was turning before the
physical intersection. The following JUNC2 log lost input transitions again.
JUNC2 had changed both junction acceptance and scan steering, making it
inappropriate to attribute the new failures solely to sensor resolution.
The logs do not establish whether its steering cap caused that regression.

JUNC3 removes only that scan-steering cap and restores direct publication of
the original line correction. Source comparison confirms that the steering
publication and the line-tracking functions match `twy+barcode`, and all
configuration macro values match that branch. Scanning again uses the same
line correction behavior as the previously successful runs. This can include
inner-wheel stops; JUNC3 does not claim to eliminate all physical jitter.

The JUNC2 navigation correction is retained:

- Finish decoding and store the letter, without executing a remembered
  crossing from the barcode area.
- Require both front line sensors white for 20 consecutive 5 ms samples.
- Act only on a subsequent confirmed both-black junction episode.

BC8 classification/recovery, RAW1 diagnostics, SCAN1's 22 mm/s target hold,
and RIGHT1 turn/recovery settings remain. Startup reports `gate=JUNC3` and
`steering=baseline`. There is no change to turn angles, axle alignment,
sensor settings, filtering, sample period or motor gains.

Verification: all 2890 car-logic checks, the 28 complete navigation flows,
48 small capture-to-command cases, existing noisy/sample checks and RAW1
checks pass. The normal TEST=0 integrated firmware builds without warnings.
The prior claim of smaller-code capability is based on actual successful
decodes, not a guarantee that every physical pass succeeds. The next run
must confirm repeatable capture and correct physical junction timing with
the restored steering behavior.
