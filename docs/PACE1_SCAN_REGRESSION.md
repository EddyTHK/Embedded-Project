# PACE1: compensate motion settings after encoder calibration

The first ENC1 physical run regressed: the user reports increased speed and no
barcode turn. The supplied log confirms BC3+ENC1, roughly 1999-2000 Hz sampling,
450-551 us spacing, no capture drops, and equal raw/clean edge counts. Only eight
transitions were recorded over the barcode, forming an invalid seven-element
capture. The junction was detected with no pending letter; it did not request a
turn. Thus this run did not test the corrected turn angle.

The latest 25.52 s supplied video shows the car passing the barcode and crossing
without the requested left turn. It does not expose the sensing point well
enough to rule out path/alignment changes as a contributor. Do not attribute
every missing edge to speed alone.

## Correction

ENC1 changed the distance scale from 1400 to 2500 counts/revolution while leaving
the speed targets in the old units. At the same nominal target, physical speed
could therefore increase. PACE1 retains the measured 2500 count scale and
approximately restores the successful BC3 physical motion profile:

| Quantity | Old successful setting at 1400 CPR | Corrected setting at 2500 CPR |
| --- | ---: | ---: |
| Cruise speed | 90 | 50 mm/s |
| Barcode speed | 40 | 22 mm/s |
| Bend speed | 60 | 34 mm/s |
| Turn speed | 80 | 45 mm/s |
| Search speed | 60 | 34 mm/s |
| Acceleration | 600 | 336 mm/s^2 |
| Minimum finite-move speed | 30 | 17 mm/s |
| Steering base / growth per step | 25 / 2 | 14 / 1 mm/s |
| Stall speed threshold | 15 | 8 mm/s |

Speed quantities use approximately 1400/2500. FF/KP/KI gains multiply a speed
quantity, so they use the inverse unit conversion: 2200/3000/1500 become
3929/5357/2679. Friction offset, time settings and distance/angle goals remain
unchanged. These are coordinate/unit conversions of the previous profile,
rounded for integer control, not newly measured optimal gains. Physical wheel
and junction geometry still need validation.

The normal integrated TEST=0 image now prints:

```text
[car] pace=PACE1 cruise=50 barcode=22 turn=45 search=34 mm/s
```

The BC3 decoder, 2 kHz sampler and 3 ms filtering are unchanged. No separate
barcode firmware or test image is introduced.

## Validation and next run

Host suite: 501 car-logic checks, 48 foundation checks, 640/640 noisy sampler
trials, 32 real-sample capture cases and BC3 boundary/recovery cases pass. Two
additional checks run the actual production motor configuration at the physical
scan/cruise speeds against unequal simulated motors, checking settling and
absence of faults. This does not guarantee physical scan quality or peak speed.

Build the usual SMP=0 USB CDC WiFi TEST=0 image, check its ELF/UF2 correspondence
and confirm ENC1+PACE1 in serial. Repeat the A-before-crossing route at the same
sensor height/position. Record the complete log/video and distinguish successful
decoding, pending command, junction detection, turn execution and line recovery.
Check the observed motion against the prior successful BC3 run. The post-turn
line-visible ambiguity remains an outstanding issue after scanning is restored.
