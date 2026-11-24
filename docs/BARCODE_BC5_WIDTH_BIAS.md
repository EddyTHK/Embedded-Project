# BC5: recorded F rejected by the shared width threshold

The supplied COM7 log (attachment 620632f8-d452-4e01-8eb2-94024ac430a9)
contains two attempts, neither accepted by BC4. The second contains a complete
29-element reverse *F* frame followed by two extra widths:

```
60 28 194 31 167 54 70 129 95 31
64 40 58 174 160 40 169 42 64 46
95 29 169 40 170 35 71 131 69 176 148
```

The first marker's narrowest wide element is 129 and widest narrow element
is 95: the shared ratio is only 1.36, below the existing 1.5 threshold.
Comparing like colours gives wide/narrow bar separation 167/95 = 1.76
and space separation 129/54 = 2.39. The last marker has the same problem.
This establishes a decoder rejection; the log alone does not establish
whether optical footprint, comparator threshold, motion, or another physical
effect caused the measured width imbalance.

BC5 preserves the existing global classifier. When its margin fails, it
tries the alphanumeric/start-stop structure of two wide bars and one wide
space, requiring the same 1.5 minimum separation independently in each colour.
Both complete markers remain mandatory; no edges are invented. The first
recorded attempt still rejects. Equal widths and incomplete frames reject.

Validation: 644 car-logic checks pass, including A-Z at three ordinary scales
and one bar/space-biased scale, both directions. Twenty capture-to-mission
flows pass: professor A/F/W/Z samples plus recorded F, both directions and
both time/distance widths. These assert stored command, intersection wait,
correct motion and line recovery. Thirty-two sample capture cases also pass.
Normal TEST=0 firmware builds successfully. Startup reports profile=BC5.
No speed, sampling, movement mapping or turn-controller changes are included.

Physical right/straight/U-turn behavior still needs confirmation on the car.
Start each traversal on the white quiet zone before the first black bar.

Additional tracking check: each of the twenty navigation flows now feeds
independent simulated GPIO levels through the actual line polarity conversion,
scan guard, line logic and wheel controller, both while scanning and after
storing the command. Left tape slows the left wheel, right tape slows the
right wheel, and centred placement drives both wheels. Toggling GP27 does
not change the line sensor interpretation. All checks pass. This verifies
software routing; it does not measure physical alignment or floor traction.
The integrated firmware remains BC5, with 200 Hz line reads and a dedicated
2 kHz barcode sampler. The tests do not create a separate hardware test build.
