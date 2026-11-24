# BC3 integrated barcode capture correction

BC3 updates the normal TEST=0 car firmware in place. There is no separate
barcode-only firmware. Sampling stays at the measured BC2 setting: a requested
500 us timer interval, 3 ms filter span, GP27 input. Movement mappings remain
A=left, B=right, C=straight, D=U-turn pending course confirmation.

## Evidence and scope

The latest supplied run has approximately 1999-2000 samples/s, 468-532 us
sample intervals, zero reported capture drops, and equal cumulative raw/clean
transition counts. It reports invalid captures containing 2-6 elements and a
detected junction with no pending barcode. It does not contain a decoded A.
The counts rise to 40 over the whole run; that is not a complete barcode frame.

Inspection found two software mechanisms that can cause fragmentation:

- The old 400 ms idle cutoff applied even when the encoders showed continued
  travel within one bar/space. At a low speed a legitimate wide element can
  outlast that cutoff.
- Early decoding only ran at exactly 29 widths, so leading tape/noise could
  misalign the buffer until the final gap-based decode. Its trim allowance was
  only two elements.

These mechanisms do not prove that all hardware transitions are present. Optical
contrast, sensor footprint, height, path and printer scaling remain relevant.

## Changes

- Search for a complete single-character Code 39 frame on each new edge after
  29 widths are available. Search within the bounded captured buffer, including
  leading noise. Preserve start/stop and narrow/wide separation validation;
  an incomplete frame cannot issue navigation.
- Apply the same frame search after the existing final chatter merge, so leading
  noise plus an internal tiny pulse can be recovered together.
- Keep moving captures until 40 mm of travel without another edge. Time alone
  does not terminate them at 400 ms. Release stationary captures after 2 s with
  no edge and no significant encoder motion; motion reference updates after
  approximately 2 mm of travel. A 30 s capture lifetime and existing bounded
  buffers prevent indefinite retention. Dropped/overflowed captures still fail.
- Log capture end reason, captured edge count, idle time and encoder travel.
  Log resynchronisation offsets when a frame follows leading elements.
- An isolated wide barcode pulse is invalid barcode input, rather than a
  junction event. The two line sensors remain responsible for junctions.

## Verification

Host suite: 48 foundation and 499 car logic checks, including 640/640 simulated
noisy scans across the legacy and BC2 sampling profiles. Capture tests include
32 real-sample direction/unit cases, partial-frame rejection, forward/reverse
frames after five junk elements, leading junk with merged internal chatter,
moving 600 ms and 2.5 s elements, stationary timeout boundaries, hard lifetime
limit, and rejection of an isolated pulse as a navigation command. The timer
callback's short-pulse filtering/timing tests remain. Existing startup fault
injection passes 27 scenarios. These are software checks, not physical results.

The normal SMP=0 USB CDC WiFi image builds with Arm GCC 10.3.1 and Pico SDK 2.2.0.
The standard output is `build_make/mtk3pico_smp0_usb_cdc_wifi.uf2`; confirm
`profile=BC3` in serial. Build/test logs and UF2 verification are in this chat's
external scratch directory under `barcode-bc1/bc3-*`.

## Next physical run

Use the normal integrated image. First slide the full A barcode past the sensor
in READY at its mounted height, starting/ending on white space. Wait at least
2.5 s between passes. Look for `barcode *A* forward/reversed`; READY does not
queue motor actions. Then test A before a crossing during an operational run.
Save the full log, including capture end reasons and sample counts.

If a full frame still cannot be found, use the recorded end reason and widths
to distinguish capture boundaries from missing optical edges. Do not increase
the sampling rate or relax pattern checks simply to obtain an apparent success.
The existing straddle line-loss guard and obstacle stops can interrupt navigation;
those events must be identified in the log separately from barcode recognition.
