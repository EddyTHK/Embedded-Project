# BC1 barcode test run

This is the agreed experimental behaviour, not a claim that every detail is
required by the professor's documents. The downloaded barcode_reader.c/.h were
read only. No hardware was flashed or operated by the assistant.

## Behaviour

- Decode one Code 39 letter framed by `*` start/stop markers in either direction.
  The existing decoder supports A-Z as well as the other Code 39 symbols.
- Keep the existing nominal 1 ms GP27 sampler and five-step Schmitt filter.
  Decode and print from the line task, not from an interrupt or timer callback.
  Prefer encoder-distance widths when there is enough movement, otherwise time.
- Try a complete 29-element frame immediately after its final bar ends.
  Incomplete/noisy captures retain the existing gap-based tolerant decode.
  Zero-width symbol elements and overflowing captures are rejected.
- For this test, A=left, B=right, C=straight, D=U-turn. Other recognised letters
  are logged with command 0 and do not create a pending movement. The supplied
  F/Z/W/X/Y examples therefore test recognition, not turning.
- Store the first mapped letter and command. Further scans cannot replace it.
  Keep following at scan speed until a confirmed junction. Do not turn merely
  because 400 mm has elapsed. A junction before this scan cannot trigger it.
- At the junction, consume the instruction once: stop, dwell 500 ms, align the
  axle, perform the encoder-based movement, then recover/follow the line.
  A junction encountered during the same scan can be used if decoding completes
  within the existing 150 mm late-decode window.
- Pause, emergency stop, fault, line loss, and obstacle bypass cancel pending
  navigation as before. No pending command means ordinary line following.

## What was useful in the sample

The Code 39 table, start/stop framing, narrow/wide classification, reverse scan
normalisation, and timeout recovery are useful concepts already present in our
pipeline. The sample was not copied into production:

- Its GP7 pin and HIGH-on-black default do not establish our GP27 wiring/polarity.
- It prints, decodes, and invokes an application callback inside a repeating
  timer callback. Our task-based decoder avoids that work in interrupt context.
- It always labels the three longest elements wide without a separation test.
  Our decoder additionally rejects ambiguous narrow/wide groups.
- It ignores failure to start the repeating timer, and timeout/reset code can
  modify decoder state concurrently with the callback. Its API is not an RTOS
  integration or a barcode-to-junction controller.

## First physical tests

1. Flash `build_make/csc12-bc1_smp0_usb_cdc_wifi.uf2`. Save the complete USB serial
   log from boot; confirm `profile=BC1` and the printed map. GP20 starts/pauses
   the mission; GP21 is the existing emergency stop.
2. In READY, push a clean printed A barcode past GP27 in each direction. Repeat
   with Z. Expect `barcode *A* forward/reversed` and `barcode *Z* ... -> cmd 0`.
   READY does not queue a movement. Save the GP27 transition/distance messages.
3. Start a run with A before a crossing. Expect `scan started`, decoded A,
   `stored=A action=left; waiting for junction`, junction detection, and
   `stored=A consumed at junction`, followed by return to line following.
4. Repeat with B/C/D for right/straight/U-turn, and successive crossings to
   verify that an instruction is not reused. A physical reversed scan should
   produce the same letter/action as a forward scan.
5. Send the log, barcode letter and orientation, actual versus expected action,
   and approximate barcode-to-crossing distance. Failed scans print captured
   widths and chatter/drop counts; do not omit those lines.

The supplied layout specifies an 18 mm line, 20 mm line-to-barcode gap and
approximately 141 mm barcode length. Keep white space before/after the barcode;
avoid generator watermark text in the sensor's path. Printer scaling matters.

## Validation and limits

Host results: 48 foundation checks, 499 car logic checks (including A-Z at three
scales in both directions), 32 real-sample capture direction/unit cases plus an
incomplete frame, and 27 startup fault scenarios passed. The existing sampled
reader simulation also decoded 320/320 noisy trials within the logic suite.
These are software checks, not a measured physical recognition rate.

A forced normal SMP=0, USB CDC, WiFi build completed without compiler warnings
or errors using Pico SDK 2.2.0 and Arm GCC 10.3.1. No MQTT mapping protocol was
added. IMU and ultrasonic implementations are unchanged.

Scan speed remains 40 mm/s. The incomplete-scan mission timeout is now 10 s;
the old 3 s timeout was shorter than a 141 mm scan at that speed. The retained
straddle line-loss guard is still 4 s of both tracking sensors seeing white,
which can also happen when centred: this may interrupt a long straight barcode
test and must be distinguished from a decode failure in the serial log.
Junction-to-axle alignment remains the provisional 130 mm setting; stopping
distance, encoder calibration, turn accuracy, sampler jitter and GP27 polarity
need physical validation. Two tracking sensors infer a crossing; they cannot
prove that every both-black pattern is a cross-junction.

Build/test transcripts and hashes are in the chat's external `barcode-bc1`
scratch folder. The named UF2 is a copy of the freshly built normal image.
