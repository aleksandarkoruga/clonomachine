# Our firmware for the OXI E16

The E16 (16 push encoders with RGB rings, a 128×64 screen, Shift) is the board's controller. It
runs our own firmware, built with OXI's open SDK ([E16-SDK](https://github.com/OXI-Instruments/E16-SDK),
MIT). The SDK is a dependency, not a fork: `deps/E16-SDK` at the revision pinned in `deps.lock`.
Its drivers, start-up code, bootloader handshake and uploader are used as they are, and our code
sits on top. A newer SDK is taken by moving the pin after reading its changes.

**The board owns every value.** The E16 draws what the board tells it and reports what the hands
do. It never writes its own flash, so the official firmware's scenes stay on it.

## Files

| File | What it does |
|---|---|
| `proto.h` | the link: SysEx from the board (pages, controls, values, notes), plain CC / notes back |
| `core/ui.c` | the E16's side, no hardware: parses the board's messages, encoder acceleration, draws the screen and the rings. Runs on the E16 and on the PC |
| `main.c` | the E16's hardware: encoders, Shift, display pages that changed, LED frames, USB MIDI |
| `../fw/e16_layout.h` | the pages per instrument, for the board's side |
| `../host/e16_sim.py` | the E16 on the PC, see below |

## The screen and the rings
- **Top line:** the page's title.
- **Under it:** what the control last touched does, scrolling when it's longer than the line, and its value large; or a status line from the board.
  The name isn't repeated: the touched label is already inverted.
- **Lower half:** the 16 labels as the encoders sit, each with its value as a thin bar. The touched one is inverted.
- **Rings:** the control's colour, a dim track and the value over it:
  - from the middle for a bipolar control;
  - in sections for one with up to 16 steps.
- **Shift held:** shows the board's second page (instruments, keep / undo, pages).

## The pages
`fw/e16_layout.h` follows the Twister's rows, with three changes:
- **Each parameter is in one place.**
  - The sends are on the reverb page.
  - Scale, tuning, root and scale map are on the harmony page.
  - The cutter's switch is on the cutter page.
- **What the Machinedrum plays is left out:** the synth's live controls, presets A / B and their morph.
- **Names leave out the category the page already gives.** On the harmony page `harmTrig` is "trig". The grid labels get at most 6 characters.

**Values read by one rule** (`include/param_info.txt`, which also holds every control's description):
- amounts in % (0 to 100), bipolar ones from −100 to +100;
- real units where there are some: Hz, ms / s, semitones, cents, octaves, dB, ×, bars;
- counts as numbers;
- choices by name: warps, mod sources, scales, filter models.

No raw 0..127.

## Building and installing
```bash
host/e16_build.sh
```
This gives `build/e16/clono_e16.bin`, plus `.syx` (the update file) and `.hex`. It uses the Arm
compiler in `tools/` and the SDK in `deps/`.

To install:
1. Switch the E16 off, hold encoders 15 and 16, and press Shift. It appears as "OXI E16 FW Update".
2. Run `host/e16_build.sh upload`. This needs `python-rtmidi` in `.venv`.

The same combo and an official update file bring OXI's firmware back.

## On the PC
```bash
host/e16_sim.py
```
Then open http://127.0.0.1:8716/ in Brave. The core is built for the PC, and a stand-in for the board
serves the pages with the real names but its own values.

- **Wheel:** turns an encoder.
- **Click:** pushes it.
- **Click and drag:** turns it while pushed.
- **Shift key:** Shift.

`host/e16_sim.py --png out.png` runs a few scripted moves and saves the picture.

## Still to do
- **On the board:**
  - SysEx out on the USB host (`fw/usbh.c`).
  - Recognise the E16 by its USB ID (`28E9:1112`, the same as OXI's firmware) and our HELLO answer.
  - The controller layer from `fw/e16_layout.h`, with names, labels and value texts.
- **On the unit:**
  - Where each ring's LED 0 sits (`ARC_START`, `ARC_DIR` in `core/ui.c`).
  - Steps per detent.
  - Brightness and how the screen reads.
