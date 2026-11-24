# BC2 integrated barcode sampling

BC2 supersedes BC1's sampler only. Barcode decoding, movement mapping,
junction behaviour, the 400 ms capture gap timeout, and other sensors remain
unchanged. The senior's downloaded sources remain read only.

The user reports improved optical contrast after adjusting sensitivity but
occasional missed bars. This experiment tests sampling/filtering as a contributor;
it cannot recover a bar that the optical sensor does not distinguish.

## Implementation

- Request a GPIO sample every 500 microseconds (2 kHz) using RP2040 TIMER alarm 3,
  IRQ 3 on core 0. This alarm is reserved for the barcode sampler. The current
  kernel uses SysTick and no other application module uses a hardware alarm.
  Do not introduce an SDK alarm pool on alarm 3 without changing ownership.
- Register the handler during line initialisation and propagate registration
  failure through the existing subsystem startup checks. Start the alarm only
  after the common application-ready gate opens.
- The interrupt reads GPIO/encoder position/time, counts sampled raw transitions,
  filters the sample and buffers accepted edges. It does not print, decode,
  allocate memory, or call kernel services. Missed deadlines are skipped rather
  than replayed as a burst. GPIO chatter cannot increase the interrupt frequency.
- Keep the existing sampler task as the gated starter and a diagnostic reporter.
  Every approximately 2 seconds, print measured samples/second, cumulative
  minimum/maximum sample spacing, raw/clean edge counts and buffer drops.
- Use a seven-step Schmitt counter: at an uninterrupted 500 us sample interval,
  the first-to-seventh observation spans 3 ms. A 2 ms window initially failed
  6 of 640 noisy simulation trials; 3 ms passed all 640. This is simulated
  evidence, not a measured hardware recognition rate.

BC1 used a requested `tk_dly_tsk(1)` between samples. The local kernel's timer
registration adds `TIMER_PERIOD` to the delay, with a configured 1 ms system
tick. Thus the old banner did not guarantee actual 1 kHz sampling. The hardware
alarm avoids task-delay quantisation but can still be delayed by interrupt
masking or a higher-priority interrupt. The new runtime metrics expose that.

## Test

Flash the normal `build_make/mtk3pico_smp0_usb_cdc_wifi.uf2` and confirm `profile=BC2` plus
`timer-sample=500us filter=3000us k=7`. Stay in READY for the first check. Make one
steady pass across all of A, starting and finishing on white space. Wait a
second before reversing. Save the whole serial log, especially:

```text
[barcode] sample-rate=...Hz dt-us[min/max]=.../... raw-edges=... clean-edges=... drops=...
[line] barcode *A* ...
```

The rate should be near 2000 Hz, but its actual value is unmeasured until this
test. If raw counts rise substantially while clean counts barely rise, filtering
or comparator chatter needs examination. If neither rises enough during a full
pass, investigate the physical signal, sensor path or wiring. These cumulative
counts must be compared before and after each pass, not interpreted as a frame
length. The 400 ms inactivity cutoff can still fragment paused manual scans.

## Software verification

The host suite covers both legacy and BC2 sampling profiles: 640/640 noisy
simulated scans at 40/90 mm/s across supplied sample patterns. There are 499
car-logic assertions and 48 foundation assertions. The actual timer callback is
also exercised with a 4 ms bar and a rejected 1 ms pulse, along with interval
counters and the existing 32 capture direction/unit cases. Startup fault
injection covers 27 existing scenarios; it does not exercise physical timer IRQs.
Normal TEST=0 target build and ELF/UF2 consistency checks accompany the integrated image. No separate firmware test mode or standalone barcode firmware is used.
