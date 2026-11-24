# RAW1: observe small-barcode input without changing control

Branch: `twy-barcode-smaller-`. BC8 decoding and the working RIGHT1 movement
logic remain intact. RAW1 observes the same GP27 digital input and adds task
logging to the normal integrated TEST=0 image.

Why: the smallest F log showed only eight sampled transitions before its
junction, with raw/filtered counts matching. Existing counters could not
distinguish a quiet GPIO from fast excursions between the 500 us polls.
Another width-classifier change cannot resolve that uncertainty.

Acquisition:

- Each existing 500 us callback reads GP27's sticky rise/fall flags in raw
  IO_BANK0 INTR3 and clears only GP27's two edge bits. These flags latch even
  when the pin's interrupt is disabled. No GPIO interrupt is enabled and no
  callback is added, so chatter cannot increase interrupt frequency.
- The HAL refuses to consume flags for any pin registered to an IRQ callback,
  protecting the encoder and ultrasonic handlers. Register fields were checked
  against Pico SDK 2.2.0 `hardware/regs/io_bank0.h`: GP27 rising/falling flags
  are bits 15/14, write-one-clear.
- Sampled level changes additionally record the completed LOW or HIGH duration.
  The initial quiet period before the first observed edge is omitted. Times
  use the existing 1 us timer, but transition observations still have 500 us
  sampling granularity plus measured scheduling variation.
- Diagnostic data never enters the debounce filter, decode ring or mission
  event path. ISR work is bounded and contains no logging or kernel calls.

New serial output:

```
[barcode] diag=RAW1 ...
[bcraw] RAW1 interval: rise-win=... fall-win=... both-win=... same-level-pair-win=... pulses=... short=... min-us[L/H]=.../... diag-drops=...
[bcraw] sampled-width-us: L:... H:... omitted=...
```

`rise-win` and `fall-win` count sampling windows with the respective sticky
flag, not exact physical edge totals. `both-win` means both polarities were
latched. `same-level-pair-win` additionally means consecutive GPIO samples
had the same level: useful evidence of excursions missed by level-only
sampling. Noise can also produce those excursions; they are not decoded as
barcode strips. Separate MMIO reads have small boundary timing uncertainty.
Several fast edges within a window collapse to the same flags. This does
not determine exact widths or counts of sub-sample pulses.

`L/H` refer to raw electrical levels, independent of configured black/white
polarity. `short` counts retained sampled pulses shorter than the existing
3 ms filter setting; it does not assert that each was a real barcode strip
or was rejected by the integrating filter. A zero minimum means no retained
pulse of that level in the interval.

The 128-entry SPSC diagnostic ring retains up to 127 widths. It drains at
the existing 2-second report interval, prints at most 32 widths and reports
the omitted count. Overflow increments cumulative `diag-drops`; it does not
damage or reject barcode capture. Summary minima cover retained entries,
including entries omitted from printing. During overflow the displayed
pulse sequence is incomplete and must not be treated as a whole barcode.

Interpretation:

- Few sampled transitions plus many same-level edge pairs: investigate
  between-sample input activity; distinguish noise from useful narrow pulses.
- Many sampled transitions but few clean transitions: compare their durations
  with filtering before changing the filter.
- Few sampled transitions and little sticky edge activity across the code:
  little distinct switching reached the GPIO; investigate the optical or
  comparator front end rather than guessing missing letters.

Validation: all 2766 car-logic checks, 640 noisy sampler cases, 48 small
capture-to-command cases and 28 navigation flows pass. Dedicated RAW1 checks
cover pulse widths, same-level edge pairs without manufactured clean edges,
1 ms pulse rejection, 4 ms capture, timer wrap, overflow and bounded drain.
Normal firmware builds without warnings. Host tests simulate latch flags;
physical latch behavior and pulse observations require the next car log.

No speed, sample period, filtering, polarity, pull configuration, movement
or decode settings changed. RAW1 is instrumentation, not a claimed fix for
the smallest printed size or arbitrary lighting conditions.
