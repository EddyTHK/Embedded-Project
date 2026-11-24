# BC6: bounded tolerance for recorded Z/F

The stationary logs supplied after BC5 contain two identifiable failed
captures: second Z in attachment 13526c4e-b8f3-452d-8bcd-14928e4fc3bc,
and first F in attachment 286a98e2-349f-4a1b-a0e6-aacf49157315.
Both complete frame orderings match their stated letters. Z has per-colour
wide/narrow separation down to 1.469; F down to 1.421. BC5 requires 1.5.
The first 29 widths of F form reverse *F*; two extra widths follow it.

BC6 preserves every existing global acceptance and the existing 1.5
per-colour fallback. It additionally accepts per-colour separation of at
least 1.4 only when the global top-three classification and independent
two-wide-bar/one-wide-space classification give exactly the same pattern.
Both start/stop markers and a valid data symbol remain mandatory. It does
not infer missing edges, force the user-stated letter, or use movement
mapping to choose the decode. This is a deliberate bounded margin change,
not a correction to sampling frequency or proof of hardware accuracy.

The two recorded captures are regression fixtures, including both reading
directions and both time/distance capture paths through production mission
logic. They extend the navigation checks from twenty to twenty-eight flows.
Checks reject incomplete frames, flat widths, below-1.4 widths, and a
borderline frame whose global/per-colour rankings disagree. Existing
644 car-logic checks, A-Z coverage and thirty-two sample capture cases pass.
Normal TEST=0 integrated firmware builds as BC6.

No motor speed, steering, polarity, sampler, filter, junction or recovery
settings changed. This change cannot repair the earlier driving capture
that contained only twelve input transitions. The A stationary log contains
no accepted A and insufficient printed width data to identify its complete
62-edge capture; no A success is claimed for that log. Physical line
tracking and the cause of missing driving transitions remain unresolved.
