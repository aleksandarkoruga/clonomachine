# Our firmware for the OXI E16

The E16 (16 push encoders with RGB rings, a 128×64 screen, Shift) is the board's controller. It
runs our own firmware, built with OXI's open SDK ([E16-SDK](https://github.com/OXI-Instruments/E16-SDK),
MIT). The SDK is a dependency, not a fork: `deps/E16-SDK` at the revision pinned in `deps.lock`.
Its drivers, start-up code, bootloader handshake and uploader are used as they are, and our code
sits on top. A newer SDK is taken by moving the pin after reading its changes.

**The board owns every value.** The E16 draws what the board tells it and reports what the hands
do. It never writes its own flash, so the official firmware's scenes stay on it. The Machinedrum,
the board and the E16 are one instrument: the E16's screen is the system's screen.

## Files

| File | What it does |
|---|---|
| `proto.h` | the link: SysEx from the board (pages, controls, values, lists, views ...), plain CC / notes back, and the pushes' meaning |
| `core/ui.c` | the E16's side, no hardware: parses the board's messages, times the pushes, encoder acceleration, draws the screen and the rings. Runs on the E16 and on the PC |
| `main.c` | the E16's hardware: encoders, Shift, display pages that changed, LED frames, USB MIDI, the haptic motor (off unless built with it) |
| `../fw/e16_layout.h` | the pages per instrument, for the board's side |
| `../include/param_info.txt` | every control's value format, detents, pulse and description |
| `../host/e16_sim.py` | the E16 on the PC with a stand-in board, see below |

## The screen
- **Top line:** the page's title. A mode's title is inverted (assign).
- **Second line:** what the touched control does, scrolling. Its name comes first when the labels
  aren't showing.
- **Middle:** its value, large; or a status line from the board.
- **Lower half:** the 16 labels as the encoders sit, each with its value as a thin bar, the touched
  one inverted. While a control is touched, instead:
  - **its list:** the choices around the selected one, for every choice by name (samples,
    tables, scales, warps, mod sources and destinations, filter models, note modes, outputs,
    the reverb's glide mode, the cutter's presets ...), with a scroll bar; on / off is a switch
    and has none;
  - **its view** (below).

  A **pinned view** stays there when nothing is touched.
- **Shift held:** the board's second page: instruments (their rings flash with their notes), in
  rows: drums, melody 1 and 2, harmony / synth osc, filter, mod, routes / cutter, reverb, keep,
  undo / the pages; the tempo in the title.

## Views
The board sends their content; the E16 draws and animates them.

| View | Shown by | What it draws |
|---|---|---|
| sample | a voice's controls | the overview, the transients (the board's detector), the playhead running from each note, where the note struck |
| table | an oscillator's controls | the frame at the table position |
| envelope | an envelope's controls | its shape; the touched segment shaded |
| filter XY | the filter's controls | the morph's cursor, the four slots at the corners |
| LFO | an LFO's controls | its shape (the crossfade between shapes), its phase running at its rate |
| harmony | the harmony page | the chord large, the bass and the step |
| cutter | the cutter page | the bar's 16 steps (accents tall, cuts short), the current step on the clock |
| reverb | the reverb's controls | the decay of the lows (solid) and the highs (dotted) |

## The rings
- The control's colour, a dim track all around, the value lit over it:
  - from the middle for a bipolar control;
  - in sections for one with up to 16 steps (a two-way choice in halves);
  - a switch (off / on): dark / full.
- **Detents:** a white tip while the value sits on one; a flash when one is reached.
- **Ends:** a pale flash when a turn hits the end.
- **Modulation:** the reach of the routes into a control as a pale band, the modulated value as a
  white dot.
- **Pulses:** a rate pulses at its rate (an LFO's rate in the LFO's shape), a time with its period
  (bars and beats on the clock). Too quick or too slow to see: folded by octaves into 0.25..4 s.
- **Push + turn:** a vernier dot, where the value sits inside one plain step.
- **Held still:** the ring fills towards the long push.
- **Haptic motor** (if the E16 has one, see below): a tick on a detent, a bump at an end, a
  pulse on a long push.

## The hands

| Gesture | What it does |
|---|---|
| turn | the value; quick turns go further |
| push + turn | fine steps (a tenth of a plain step); in a list, by group |
| tap | switches an on / off |
| double tap | back to the default |
| long push | pins the control's view, or unpins it; on an LFO's destination slot or a route's row: assign (below) |
| Shift held | the second page: instruments, keep / undo, pages |
| Shift alone | the way back: out of assign, a pinned view unpinned |

The E16 times the pushes and sends their meaning on channel 2, next to the raw notes on channel 1.

**An LFO's page.** "synth mod" page n is LFO n: its controls in the top two rows, its destinations
in the lower two, four slots of a destination and an amount. A slot shows the n-th route from that
LFO (of the synth's eight); turning an empty slot's destination picks one from the list and makes
the route, turning it back to "none" or a double tap removes it. "synth routes" has all eight
routes, a row each (source, destination, amount), for the envelopes, macros, wheel and the rest.

**Assign.** A long push on a destination slot (or a route's row) starts it; the title says
"lfo1 > turn targets". Every page now shows what the source reaches: the targets' rings show its
amounts in the source's colour, the rest go dim. Go to any page (Shift), turn a target: the route
is made (or found) and the turn sets the amount; a push on a target picks it too (its route at
0, then turn). Double tap a target to remove its route. Shift alone, or a long push off the
targets, ends it. No holding two encoders on different pages.

A status line from the board (like "not a target") gives way as soon as another control is
touched, so the new control's value shows at once.

## Values
**One rule for every value** (`include/param_info.txt`, which also holds every control's description):
- amounts in % (0 to 100), bipolar ones from −100 to +100;
- real units where there are some: Hz, ms / s, semitones, cents, octaves, dB, ×, bars, beats;
- counts as numbers;
- choices by name, in the firmware's order: warps, mod sources, scales, filter models, outputs,
  the drums' player (MIDI / cutter); samples and tables by their file names; a count can name a
  value (the cutter's silences: 127 is "no limit");
- a sign only where a value can go below 0 (pitch "+2 st", the bend range "2 st").

No raw 0..127. The board formats its own value: a turn moves the board's internal value (16-bit
for the synth and the voices), not a 0..127 position. A plain step is 1/200 of the range and the
text shows the digits one step shows; push + turn steps a tenth of that and shows the value as
precisely as the board holds it (the cutoff near 1 kHz: "1035 Hz" turning, "1002.1 Hz" fine). At
exactly zero: "0 ms", "0 st".

**Detents** (in `param_info.txt`, by the format unless a control says otherwise): bipolar amounts
and cents at 0, semitones at 0 and the octaves, octaves at whole ones, ratios at 1 (the voices'
rate also at −1, ±½, 0, 2), gains at 0 dB, bar lengths at powers of two, the stutter interval at
note lengths at the tempo (1/64 … 1/4, triplets too). A detent holds for 3 plain steps (1 fine).

## Building and installing
```bash
host/e16_build.sh
```
This gives `build/e16/clono_e16.bin`, plus `.syx` (the update file) and `.hex`. It uses the Arm
compiler in `tools/` and the SDK in `deps/`. `E16_HAPTIC=ON host/e16_build.sh` drives the haptic
motor's pin: the SDK marks it unverified and OXI's firmware doesn't use it, so check it on the unit
first.

To install:
1. Switch the E16 off, hold encoders 15 and 16, and press Shift. It appears as "OXI E16 FW Update".
2. Run `host/e16_build.sh upload`. This needs `python-rtmidi` in `.venv`.

The same combo and an official update file bring OXI's firmware back.

## On the PC
```bash
host/e16_sim.py [--card DIR]
```
Then open http://127.0.0.1:8716/ in Brave. The core is built for the PC; a stand-in for the board
serves the pages with the real names, ranges and formats, and values, a clock and notes of its own.
It does what the board's E16 layer is meant to do: gestures, detents, lists, pulses, assign, the
modulation's band and dot, the views. `--card` points at a copy of the SD card: the views then show
its samples (with the board's own transient detector, `fw/transients.c`) and tables.

- **Wheel:** turn. **Click:** tap. **Double click:** double tap. **Hold still:** long push.
- **Hold and drag:** push + turn.
- **Shift key:** Shift; on its own, the way back.

`host/e16_sim.py --png DIR` runs scripted scenes and saves each as a picture, with a sheet of all.

**Transients.** The sample view shows spectral flux's, what `host/prepare_sd.cpp` writes to the card
(`fw/onsets.c`, the board's own); under the device, "flux + kick" shows a candidate from `host/onset_lab.py`
instead (`--onsets NAME` starts with one). The board plays what its card's caches hold.

## Tests
```bash
host/e16_test.py
```
Behaviour tests in virtual time: scripted hands, and what the E16 shows read back from its screen
(glyph by glyph, the SDK's font) and its rings (LED by LED). They cover the values and their
digits, plain and fine steps, detents, ends, tap / double tap / long push, lists, views, pinning,
assign (every source, across pages, the first step, removal, all routes full, leaving), the
modulation's band and dot, the size and validity of every message both ways, a random monkey
(invariants checked after each move, the big value against the board's text) and malformed
messages into the core.
- `--asan`: the core under AddressSanitizer and UBSan, so a memory error or undefined behaviour
  in the firmware's code stops the run.
- `--steps N --seed S`: a long random run.
- `--card DIR`: with a copy of the SD card.
- `-k name`: only some tests.

A failure in `core/ui.c` is a firmware bug; in `host/e16_sim.py`'s board, a bug of the stand-in
(the prototype of the board's E16 layer).

```bash
host/e16_page_test.py
```
The simulator's web page in a real browser: headless Brave with a throwaway profile, driven over
its DevTools protocol against a simulator of its own. Shift on every page, the Shift button,
releases off the encoder or never delivered, a lost window, a reload with a button held, drags,
sideways wheels, assign, a burst of quick moves. It checks the page's errors, that it keeps asking
for the state, and what the stand-in board saw (`/debug`: held encoders, Shift, page, assign). A
page that fails reports itself in the simulator's log (its errors, when it stopped asking).

## Still to do
- **On the board** (when the E16 is here):
  - SysEx out on the USB host (`fw/usbh.c`).
  - Recognise the E16 by its USB ID (`28E9:1112`, the same as OXI's firmware) and our HELLO answer.
  - The E16 layer: what `host/e16_sim.py`'s stand-in does, in C, from `fw/e16_layout.h` and
    `include/param_info.txt`; the views' data from the samples, tables, envelopes, harmony and
    cutter the board has.
  - How fast a page switch goes over the board's USB host: within an instrument ~0.5–0.9 KB,
    to another one ~1.5 KB (descriptions go when a control is first touched).
  - Counts the library knows: a voice's banks are its folder's (52 drums, 85 melody on today's
    card, not 128) and a bank's samples its files; the stand-in uses 128 for the banks.
  - The cutter's stepped CCs sent as the ESP reads them (`cc_value`, tested against
    `esp/cutter/cutter.c`): phrases per section and the preset aren't a plain 0..127 spread.
- **On the unit:**
  - Where each ring's LED 0 sits (`ARC_START`, `ARC_DIR` in `core/ui.c`).
  - Steps per detent, and how the push timings feel (`TAP_MAX`, `DOUBLE_GAP`, `LONG_MS`).
  - Brightness and how the screen reads.
  - The haptic motor's pin.
