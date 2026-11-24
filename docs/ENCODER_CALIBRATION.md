# ENC1 provisional encoder scale - 2026-10-30

The requested check was one physical wheel revolution per side, wheels lifted,
with before/after raw encoder readings. The user supplied the repeated check:

| Wheel | Before | Stopped after rotation | Difference |
| --- | ---: | ---: | ---: |
| Left | 23212 | 25713 | 2501 |
| Right | 19943 | 22459 | 2516 |

The right value settled to 22456 after handling, giving 2513 instead. The two
initial differences agree within about 0.6%. Taking each rotation as the single
revolution requested, use a rounded common 2500 counts/revolution provisionally.
The raw readings came from another flashed image. Transfer assumes that image
uses the same full-quadrature counting convention as this application; our
quad.c counts every valid A/B transition. Repeat over multiple revolutions on
the current normal firmware if greater accuracy or provenance is required.

The previous 1400 count setting would complete a nominal 90-degree pivot in
about 50.4 physical degrees if all other geometry assumptions are correct.
That is consistent with, but does not independently prove the cause of, the
shallow left turn in the supplied successful barcode video.

The normal integrated firmware retains BC3 barcode decoding and now prints:

```text
[car] calibration=ENC1 encoder=2500 counts/rev wheel=65mm track=114mm axle=130mm
```

The wheel diameter and junction-to-axle distance remain provisional; track is
the user's earlier 114 mm wheel-centre measurement. This update changes the
shared count-to-distance scale for motor feedback, finite travel/turn commands,
barcode distance widths and other encoder-derived quantities. Raw encoder
counts themselves do not change. Physical speeds at unchanged requested mm/s
can increase because the old feedback overestimated actual speed.

Host motion simulation uses the configured encoder count rather than a fixed
1400. Small-error integration cases now derive their synthetic tick counts
around the same physical target speed, preserving the original test intent.
The existing test suite and normal TEST=0 firmware build are run after the change.

Use the standard `build_make/mtk3pico_smp0_usb_cdc_wifi.uf2`, confirm the ENC1
banner, then repeat the same A-before-junction route and save the complete serial
log/video. Check both axle alignment and actual turn angle before tuning either.
This calibration does not implement a new closed-loop line-reacquisition
algorithm. Its existing permissive line-visible condition remains a limitation
to evaluate after the physical turn scale is corrected.
