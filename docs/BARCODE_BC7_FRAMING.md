# BC7: explicit barcode framing with bounded resynchronisation

The user requested the useful framing ideas from the senior reader without
a major rewrite or changes to the successful motion configuration.

The existing width decoder now exposes an explicit frame probe:

1. WAIT_START: search for a complete nine-element start marker.
2. READ_LETTER: use that marker's direction to interpret the payload.
3. WAIT_STOP: require the closing marker in the same direction.
4. FRAME_COMPLETE: publish one decoded symbol through the existing event path.

A bad payload or stop releases that candidate and searches subsequent offsets,
including overlapping starts. Prefix inspection begins at nine widths rather
than waiting for twenty-nine. The probe reconstructs state from each bounded
width snapshot; time and encoder-distance widths are never mixed within it.
The existing complete-frame search API remains available as a wrapper.

The line task preserves the capture while collecting a frame. At buffer
pressure (61 edges), it first tries both clean decoding and the existing
tiny-chatter merge. If neither produces a complete letter, it retains the
surviving partial candidate or the most recent 33 edges. This allows long
leading noise to retire without poisoning every subsequent frame. Actual
sampler drops still invalidate capture; no missing edges are invented.

Short progress logs identify a locked start and a captured payload awaiting
its stop. These logs do not themselves publish a movement command. Existing
mission logic still stores a valid mapped letter and waits for a junction.

Unchanged: 2 kHz sampler, filter settings, polarity, pull configuration,
speed/steering settings, encoder geometry, A/F/W/Z mapping, movement sequence,
line recovery, and BC6 width confidence checks. GPIO electrical settings were
not inferred from an LED indication or copied from a different sensor module.

Validation includes A-Z start/payload/stop stages at all existing scales and
both directions; bad-payload resynchronisation; opposite-direction stop
rejection; more leading noise than the ring capacity; and streaming recovery
of tiny chatter inside a start marker. Existing sample, recorded Z/F,
navigation and line-steering checks remain in the host suite. The normal
integrated TEST=0 firmware identifies itself as BC7; no hardware test image
is produced. These checks do not establish physical tracking reliability
or explain the earlier driving capture with missing input transitions.
