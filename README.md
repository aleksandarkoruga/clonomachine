# Clonomachine

A time-stretching sampler and wavetable synth on the ULX3S-85F FPGA board:

- three sample voices on a [BufGrainPlay](https://github.com/aleksandarkoruga/BufGrainPlay) grain
  engine and a [Bungee](https://github.com/bungee-audio-stretch/bungee) phase vocoder in fabric
  (per voice, switchable live), with gates, attack / release and stutter;
- a three-voice [wavetable synth](#wavetable-synth): two oscillators per voice, a quad morph filter
  (clean SVF, Moog, TB-303, low-pass gate), envelopes, LFOs with a bounce, a mod matrix, presets
  on the card that morph;
- a [PMWave](https://github.com/aleksandarkoruga/pmwave) [plate reverb](#plate-reverb);
- a [break cutter](#break-cutter-on-board-esp32) and a harmony generator on the on-board ESP32;
- a VexRiscv / LiteX SoC: SD sample library, USB-MIDI host (a Machinedrum, a Midi Fighter
  Twister; our own firmware for the OXI E16 in progress), the
  [playing state kept through power cycles](#playing-state-through-power-cycles), status LEDs,
  OSC control (through a PC bridge for now, see [OSC](#osc)), ΔΣ audio out.

```bash
. ./env.sh          # tools/ (yosys, nextpnr, verilator, openFPGALoader, riscv gcc) + .venv (LiteX)
```

`tools/`, `.venv/`, `deps/` (LiteX git clones) and `build/` are not versioned; the LiteX
revisions in use are pinned in `deps.lock`, and so is OXI's E16 SDK (the controller's firmware,
[e16/](e16/README.md); its Arm compiler is in `tools/` too).

## Layout

| Path | What |
|---|---|
| `rtl/sampler_engine.v` | audio engine: 3 voices × 32 grains, per-grain SDRAM line cache, gate with attack / release, stutter, latency line, algorithm crossfade, stereo mixer (per-voice left/right/both) |
| `rtl/pv_unit.v` | phase vocoder (Bungee Basic) shared by the slots: FFT, CORDIC, partials, overlap-add rings |
| `rtl/reverb_unit.v` | the PMWave plate reverb (bit-exact with `model/reverb_model.cpp`) |
| `rtl/dsm_dac.v` | 2nd-order ΔΣ → 4-bit R-2R (mode 0) or 1-bit (mode 1), OSR 256; one per jack channel |
| `rtl/synth_*.v`, `rtl/line_arb.v` | wavetable synth (in the default gateware, `--no-synth` leaves it out): oscillators, filter engine, mixer, SDRAM line arbiter |
| `rtl/*.hex` | Hann / 2^x / PV sine, CORDIC, synthesis-window ROMs, synth tables (`scripts/gen_roms.py`), synth microcode (`scripts/synth_asm.py`) |
| `model/` | bit-exact C++ golden models (engine, `pv_model`), float references (BufGrainPlay, `pv_float` = Bungee), `pv_render`, `test_pv_engine`; the wavetable synth model (`synth_*`, `wt_tables`) |
| `sim/` | Verilator: RTL vs model (`make run`), PV unit job by job (`make pvrun`), the reverb, the synth's units and its firmware against its RTL, DSM spectrum test; `test_sdcard_fix.py` (Migen) for the SD fixes |
| `include/sampler_regs.h` | engine register map (RTL, model, firmware) |
| `include/sampler_events.h` | 8-byte control events + SLIP/CRC framing + RAW_PARAM ids |
| `soc/ulx3s_sampler.py` | LiteX SoC (VexRiscv, SDRAM, SD, SPI flash, on-board ESP32 UART, USB host on US2 (OHCI), sampler, synth, reverb); `soc/sdcard_fix.py`: litesdcard's write path and DMA with the fixes the board needs |
| `fw/` | firmware: SD card driver (`sdc.c`), SD index + SDRAM cache (`samples.c`), tempo/voice logic, USB-MIDI host + MIDI pages (`/midimap.json`), Monomachine map, the Twister and the E16's pages (`twister.c`, `e16_layout.h`), the ESP link (`esplink.c`), the reverb's control (`reverb_ctl.c`), the playing state (`state.c`), the LEDs (`leds.c`), shell; the synth's control (`synth_ctl.c`, `synth_filt_ctl.c`), wavetable levels (`synth_wt.c`), presets (`synth_preset.c`), scales and tunings (`scales.c`), its board glue (`synth.c`) |
| `include/synth_params.h` | the synth's parameters (firmware, MIDI map, OSC bridge, ESP) |
| `include/param_info.txt` | every control's value format, detents and description (the E16, the Twister: `fw/param_rules.h` is generated from it) |
| `esp/` | the on-board ESP32's MicroPython with our C module: the break cutter (`esp/cutter`), the harmony generator (`esp/harmony`) |
| `e16/` | our firmware for the OXI E16 controller, on OXI's SDK ([e16/README.md](e16/README.md)) |
| `scripts/` | ROM generators (`gen_roms.py`), the synth's microcode assembler (`synth_asm.py`), the nextpnr seed sweep (`seed_sweep.sh`), out-of-context unit builds (`ooc/`) |
| `host/` | loader, console, flash script, OSC bridge, SD card and wavetable preparation (`prepare_sd`, `prepare_wt`), a full card backup (`sd_backup.sh`), MIDI map editor, the Twister's layout and editor, the E16 simulator, preset tools, SuperCollider example, the PC-side tests |

## Plate reverb

The [PMWave](https://github.com/aleksandarkoruga/pmwave) UGen as a 2x2 plate (16 waveguide rails
up to 40 ms) in the gateware
(`rtl/reverb_unit.v`, bit-exact with `model/reverb_model.cpp`; `model/pmwave_ref.cpp` is the float
original): every voice has a send (`fxSend`), the plate comes back on the right output only, so the
drums stay alone on the left. The soft core runs its control every 256 samples
(`fw/reverb_ctl.c`: glide, wander, decay tables), MIDI channel 8 is its page (all controls on CCs
16..27: size decay damp diffusion wander return send0 send1 send2 glide spread glideMode; the
pitch bend sets its control in all 14 bits), the console has `rev [<control> <0..127>]` and
`revq <control> <0..65536>`. The knobs hold 16 bits (the playing state keeps them so).

```bash
build/host/test_reverb loop.wav 4 1 0.3 0.25 0.005  # float vs fixed, WAVs in build/reverb/
cd sim && make reverbrun                             # unit vs model, sample by sample
```

## Break cutter (on-board ESP32)

`esp/cutter/` is the procedural break cutter (portable C): metric weight x tension -> how far a
hit moves from the loop -> a move from a palette (reorder, repeat, mangle, texture, silence),
phrase memory, release, an optional conductor. It runs on the on-board ESP32 inside our own
MicroPython (`esp/mpy`: C module `cutter` + the 3 Mbaud link on the ESP's UART0 pins, moved to
UART1 when it starts; `esp/boards/ULX3S_CUTTER`; app `esp/py`, settings `/cutter.json` on the ESP):

```bash
host/esp32/setup_toolchain.sh                   # once: ESP-IDF 5.2.2 + MicroPython 1.24.1 in tools/esp
host/esp32/build.sh                             # -> build/esp32
host/esp32/flash_esp.sh                         # pass-through, esptool, sampler bitstream back
```

The ESP starts the cutter one second after boot (Ctrl-C on its REPL before that, through the
pass-through at 115200, keeps the REPL). Its link task is on the ESP's task watchdog: stuck for
3 s, the ESP restarts and the board sends it everything again when the link comes back; its
hellos say why it last started and, after a crash, where the task was stuck. Every crash (a
panic, a watchdog, a brownout) also leaves a crash record: a hook in ESP-IDF's panic handler
keeps the CPU state, both backtraces (what ran on the core, and the link task's own, from its
saved context), the link UART's registers and the top of the stack in RTC memory over the
restart, the ESP sends it to the board until the board has
written it to the card as `/logs/esp_crash_NNN.txt` (`esp crash` shows the last one, `esp log 0`
keeps them off the card), and `host/esp32/crash_decode.py <log>` names the functions and lines
from that build's ELF (`host/esp32/build.sh` keeps each one in `build/esp32_elfs/`), with a hint
whether it was a code path or garbage. `esp` on the
board's console shows the link, how often it came up and went down, and that reason;
`host/esp32/listen.py` listens to the ESP through the pass-through without resetting it,
`host/esp32/wdt_test.py` stalls the task to check the restart and the crash record,
`host/esp32/crash_inject.py` checks the board's side without a crash or the card. The PC can still stand in for it
over the console with the same protocol (`esp sim 1`):

```bash
python host/cutter_live.py --preset 2           # p N, k energy 0.7, c 1, own 1, s, q
build/host/cutter_sim 2 8 173.5 -q              # offline: move histogram + silences per preset
build/host/cutter_sim 6 16 173.5 -q 16=127 27=1 # ... with cutter-channel CCs (energy up, 1 silence)
```

It plays voice 0 only while it owns it (drum page pitch bend below the centre, or `cutter 1`).
Its speeds are relative to the voice's own rate and pitch, however they were set (the drum
page, the Twister, OSC, the console): its 1 is the voice's setting, so a slowed or detuned voice
stays so under the cutter, and moving rate or pitch while it plays moves its cuts too.
MIDI channel 7 (`cutterChannel`) goes to it: CC 16.. energy density syncopation anchor build
character release memory surprise, CC 25 phrase bars (the value, 1..127), CC 26 phrases per
section (1..8), CC 27 silences per phrase at most (drops and staccato gaps; 0 none, 127 no
limit, 1 at start-up; a release that drops out keeps one for itself), CC 28 samples (below 64
only the drum page's, from 64 the cutter may switch; switching at start-up), CC 29
arrangement (0 the loop's own order .. 127 every hit from the arrangement; 127 at start-up),
CC 30 preset (0..127 spread over the presets), mod wheel = release, notes = the rhythmic
intensity (the note number 0..127 is the syncopation knob: the remaining bars of the phrase take
it at once, several notes a bar are fine), pitch bend above the centre = the conductor plays the
form. The core is the SC cutters' arrangement: every hit reads from (progress + bar offset +
metric stability) rounded to 1/16 of the buffer, so the loop's pieces come in a new order, and
the cuts act on that. Hits come from the SC pattern generator: density hits, the bits of an
intensity number (the syncopation knob, randomised within its step) on the 16ths in
bit-reversal order (downbeat, half bar, quarters, 8ths, 16ths). The drum page's sample knob
(or OSC `/slot/0/bufNum`) picks the cutter's sample; its velocity (volume) and gate stay
MIDI's, so the gate knob sets how long each cut sounds; stutters, freezes and tape stops hold
the gate open until they return. After a stutter, a ratchet or a silence the arrangement comes
back on the next 16th, at full volume.
Presets: straight, edits, jungle, drill, tape, v13, texture.

## OSC

Today `host/osc_bridge.py` runs on the PC and turns OSC (UDP 57130) into the board's 8-byte
control events over the USB console: `/slot/<n>/<param>` (the BufGrainPlay argument names plus
the sampler's own: `bank`, `algo`, `noteMode`, `fxSend`, `trig`, ...), `/midi/note|noteoff|cc|pc|bend`,
`/bpm`, `/transport/start|stop`; the synth: `/synth/<param> <value>` in the parameter's units
(`/synth/cutoff 800`, `/synth/scale 3`; the names in `include/synth_params.h`, console
`synth params`), `/synth/note <note> <vel>`, `/synth/degree <degree> <vel>` (a scale degree, 0 =
the root), presets on the card: `/synth/preset/save <n> <name>`, `/synth/preset/load <n>`,
`/synth/preset/delete <n>`, `/synth/preset/list`, and `/synth/dump` (every parameter), answered to the sender
(`/synth/preset/saved|loaded|deleted|entry`, `/synth/param <name> <value>`); `/synth/watch 1` follows
the board: every parameter once, then each one that changes (MIDI knobs, presets, the morph) as
`/synth/param`, until `/synth/watch 0`. `host/sampler_example.scd`
drives it from SuperCollider; any OSC sender (TouchOSC, ...) works the same way.
`sclang host/synth_editor.scd` is a preset editor for the synth (every parameter, presets as
JSON files on the computer and on the board) through the bridge; it follows the board's
parameters as they change ("Follow the board") and shows its presets A and B and the morph
(`host/test_synth_editor.scd` checks it headless).

Planned:

- **OSC on the board:** the on-board ESP32 receives OSC over WiFi and sends the same events
  to the FPGA over the link the cutter already uses, so no PC is needed.
- **Wireless controllers over ESP-NOW:** ESP32-based controllers talk to the board's ESP32
  directly, peer to peer: no WiFi router or network needed.
- **Self-describing parameters:** the board announces its address space (OSCQuery-style:
  every voice parameter with its range, the banks and samples, the MIDI pages, the reverb and
  the cutter), so a controller sets itself up instead of every address being typed by hand.
- Possibly a small REST API for the same (MIDI map, presets, status).

## Build / run

```bash
python soc/ulx3s_sampler.py --build                 # gateware + BIOS, default seed (routing 1-4 h; --no-synth: minutes)
make -C fw                                          # firmware -> fw/sampler.bin
python host/load_fw.py --bit build/ulx3s_sampler/gateware/radiona_ulx3s.bit -i   # RAM, dev loop
host/flash.sh [all|bit|fw]                          # SPI flash: boots standalone at power-up
python host/ftdi_console.py -i                      # shell (status, list, buf, note, set, ...)
python host/osc_bridge.py                           # OSC udp:57130 -> board, 1 Mbaud (see host/sampler_example.scd)
python host/osc_stress.py                           # Monomachine-like load test against the bridge
python host/console_cmd.py status usb "list 1"      # one-shot console lines (fixed read time each)
python host/check_wallclock.py                      # board check: bgAdvance = the file's own playhead
host/prepare_wt.sh /run/media/$USER/FPGA tables/*.wav   # the synth's wavetables onto the card
host/esp32/build.sh && host/esp32/flash_esp.sh      # the ESP32's firmware (cutter, harmony generator)
cd sim && make run                                  # RTL == model regression
cd sim && make pvrun                                # pv_unit == pv_model, job by job, all stages
cd sim && make synthfw && ./obj_sfw/Vsynth_top      # the synth's firmware driving its RTL
g++ -O2 -std=c++20 -fwrapv -DPV_RTL_DIR=\"$PWD/rtl\" -o pv_render model/pv_render.cpp model/pv_float.cpp model/pv_model.cpp
./pv_render in.wav out_float.wav --speed 0.5 --pitch 3 --loop --fixed out_fpga.wav   # offline PV renders
```

A nextpnr seed's timing only holds for the netlist it was found on. After a change to the RTL,
route several seeds in parallel and pack one that meets all three clocks:

```bash
python soc/ulx3s_sampler.py --build --no-compile-gateware        # Verilog, BIOS, headers
(cd build/ulx3s_sampler/gateware && yosys -q -l radiona_ulx3s.rpt radiona_ulx3s.ys)
scripts/seed_sweep.sh build/ulx3s_sampler/gateware <tag> 1 2 3 4 5 6 7 8   # -> build/seeds/<tag>_s<N>.log/.config
ecppack --bootaddr 0 --compress build/seeds/<tag>_s<N>.config --bit build/ulx3s_sampler/gateware/radiona_ulx3s.bit
```

then set `nextpnr_seed` in `soc/ulx3s_sampler.py`. The firmware is built against the generated
headers; it only needs a rebuild when the registers change.

The console and loader talk to the FT231X over libusb (pyftdi) because openFPGALoader
leaves the chip in bit-bang mode. Only one program can hold the board at a time
(bridge, console or loader).

## SD card

FAT32 or exFAT, MBR or GPT. Folders are libraries: `/drums` → slot 0, `/melody` → slot 1
(`/bass`, `/kick` indexed for later). WAV PCM 8/16/24/32-bit or float 32/64-bit, 1–8
channels (mixed to mono), any rate.

- **Banks:** every subfolder is a bank; loose files are packed in name order into banks of
  ≤ 5.5 MB / 127 files (4 banks resident with the synth, whose wavetables take the top
  8 MB of the SDRAM; 5 without it). A slot's whole bank sits in SDRAM: CC1 / `bufNum`
  switch instantly inside it. Program change / `/slot/n/bank` loads the new bank in the
  background, the requested sample first (~0.1–0.3 s), while the old bank keeps playing; the
  next bank is prefetched, so stepping banks upward is usually instant. Loading ~2 MB/s.
- **Long files are split:** a WAV longer than 60 s (or larger than a bank) becomes the
  fewest equal parts of at most 60 s (a 300 s recording: 6 parts of 50 s, the last one ends
  at the file end), each a sample of its own (`list` shows `name.wav#k`) in a bank of its
  own (`list 1`: `0014 38-Audio #0`, `#1`, ...): program change steps through the file.
  Constants in `fw/wavutil.h`; `host/test_wavutil.cpp` checks the conversion and the split.
- **Index:** `<dir>/.smpidx` caches format, length, BPM, peak per WAV (name + size + date);
  only new or changed files are parsed (848 files index in ~0.8 s). A file in a format the
  board can't play (e.g. ADPCM) is named at boot and skipped; it doesn't make the index new.
- **Card access** (`fw/sdc.c`, from LiteX's driver): litesdcard drops a command response with a
  bad CRC without saying so and skips the data phase, leaving the card waiting for a block (and,
  on a write, the block in the DMA's FIFO). So writes go one block at a time with CMD13 after
  each; a skipped one is finished with CMD12 and the same block from the FIFO; failed transfers
  are retried after the card is back in its transfer state; every wait is bounded. In the
  gateware (`soc/sdcard_fix.py`, `sim/test_sdcard_fix.py`) the write path times out on a missing
  status token or an endless busy, and the DMA FIFOs are emptied when a transfer is cut short.
  Console `sdc`: counters, the card's state and the last faults; `sdtest`: the dropped-response
  fault made on purpose on `/sdwt.bin`'s first block, then the recovery. Reads ~7 MB/s raw.
- **Seamless switching:** every grain keeps reading the buffer it started in, the playhead
  moves to the same sixteenth of the bar in the new loop: switches crossfade, no gap.
- **Backup:** `host/sd_backup.sh` copies the whole card to `~/Music/fpga_sd_full_<date>` and
  compares it (only reads the card; these copies are never deleted by the tools).
- **Preparing a card on the PC** (faster loads, nothing left to analyse on the board), also
  after adding new samples: `host/prepare_sd.sh /run/media/$USER/FPGA` reports,
  `... --write` backs the card up to `~/Music/fpga_sd_backup_<date>` (older backups go to
  the trash: only the newest is kept), converts every WAV to
  mono 16-bit (own rate, normalised) and writes `.smpidx` / `.smptr` with the firmware's own
  code. Drum loops that are not 2^k beats get a fitting whole-beats tempo (`list` shows
  "N beats (PC)"); uncertain ones are listed as "maybe". The script builds the tool itself.
- **Loudness** (`host/loudness.cpp`, checks: `host/test_loudness.cpp`): the report shows each
  file's loudness (BS.1770 LUFS) and each folder's spread. Files below their folder's target
  (drums -12, melody -14 LUFS by default, `--target folder=LUFS`) are raised to it: a 3-band
  compressor and a look-ahead limiter (at most `--limit` dB, default 6) make the room, the peak
  stays at full scale. Louder files stay as they are (the board would bring a lower peak back
  up). A levelled file carries a `lvl ` chunk after its audio and isn't levelled again;
  `--no-loudness` skips the stage.
- **Transients:** `<dir>/.smptr` caches up to 64 onsets per sample (at most one per 1/64 of
  the sample, the strongest), found by spectral flux (`fw/onsets.c`, after FluCoMa's
  OnsetSlice) on the PC by `host/prepare_sd.sh` or, for files it hasn't seen, at boot (the boot
  lines name them; about as long as the sample; bank loads only copy); `list` shows the count;
  used by `noteMode` 1/2. `host/onset_lab.py` compares detectors and checks the board's
  integer version against its float reference, `host/transient_check.py` scores a card's.

## MIDI (USB-MIDI cable on US2)

A class-compliant USB-MIDI interface on **US2** (tested: CH345 cables `1a86:752d`; "U2MIDI Pro" `7104:1400`, which stays clean with the board's audio going into the Machinedrum) is
enumerated by the firmware, directly or behind USB hubs (up to 3 hubs, 7-port ones are two hubs in
one box, and 9 MIDI devices, e.g. the cable and a Midi Fighter Twister; their MIDI merges; a hub
needs its own power supply); console `usb` shows the tree. A **Midi Fighter Twister** there is a
port of its own (`fw/twister.c`, never the MIDI pages: its channels would collide with them), with
MIDI out to it. Its encoders set to relative (Enc 3FH/41H in its configuration, `host/mft_web.sh`
serves a browser editor for it), the board owns every value: the left side buttons step through
the instruments (drums, melody 1, melody 2, synth osc / filter+env / mod / routes, harmony,
cutter, reverb), its four banks are their pages, the E16's (`fw/e16_layout.h`: related controls
in one row, never split over two banks, each parameter in one place only, the Machinedrum's live
controls and presets left out), the rings follow the parameters whatever moves them, controls
without one are dark.
Turning acts on the parameter itself, finer than 128 steps (the synth's and the reverb's knobs,
the voices' curves interpolated; the cutter's continuous CCs keep 128); turning a pressed encoder
takes coarse steps. Values stop at the same detents as on the E16 (`fw/param_rules.h`, generated
from `include/param_info.txt` by `host/param_rules_gen.py`: centres, 0 and the octaves for
semitones, 1 for ratios, 0 dB, powers of two for bar lengths, note lengths at the tempo for the
stutter interval, the LFO's shapes). Choices step (the reverb's glide mode too, and the cutter's
phrase bars, phrases per section, silences, sample switch and preset, sent as the values the ESP
reads as those states). A tap on an encoder flips an on / off, a double tap sets the default. On
synth mod, bank n is LFO n with four destination slots (the routes from that LFO: turning an
empty one up makes a route, down to none frees it); the eight routes are synth routes, with the
four macros (knobs that act only as a route's source) on its bank 3. After a
bank or instrument change the encoder with the bank's number blinks; `host/twister_layout.py`
prints the layout (`host/test_twister.c` checks the controls on the PC). The right top button keeps the synth's patch (`synth keep`, below), the
right bottom one undoes it. Console `twister` (status, `fine` / `coarse` ticks
for a whole range, `in` to feed it a message). The **OXI E16** takes over from it with our own
firmware ([e16/](e16/README.md), in progress: the E16's side and a PC simulator so far). MIDI pages from **`/midimap.json`** on the card (written with the
defaults when missing; edit on a PC, `midimap reload` on the console) map channels to voices:
default Machinedrum MIDI machines on channel 5 (drums, voice 0), 3 (melody, voice 1), 6
(third voice). Consecutive CCs from the page's first one (16, 16, 25) drive bufNum bank rate
pitch gate interval (the 6 the MD's MIDI machine sends), then repeats fxSend overlap randPos
randomPitch prob separation maxGrains tempoLock bgAdvance envHold pvTransient; velocity =
volume (a multiplier on top of amp, also while the cutter plays voice 0: 0..1 up to 63, then
up to +12 dB at 127), pitch bend = cutter handover (voice 0) / noteMode (the MD sends only its 7 coarse bits), mod wheel = grains / time
stretcher, aftertouch = grainDur. gate: 1/32 bar .. 16 bars, exponential (64 ~ 3/4 bar), also
while the cutter plays. `"noteOff": false` on a page: note-offs don't end its gate. `midimap defaults` rewrites the
file with these (the old one stays as `/midimap.json.bak`). Other channels use the Monomachine
table. The synth has a page of its own on **channel 9** (`"synth"`), laid out for a drum
machine's MIDI track (six CCs, mod wheel, aftertouch, pitch bend): notes play it, CC 16..21 =
`liveAttack liveLength noteOffset liveCutoff liveMod presetMorph`, mod wheel = `presetA`,
aftertouch = `presetB`, pitch bend = `livePos`, a program change = preset A; CC 22.. the
patch's own parameters (cutoff res aPos, `liveTune` on CC 25, mod1Amt fxSend, the envelopes, warps,
tables, ..., tuning and the harmony generator; the editor and `midimap json` show the list).

- **Clock:** the global bpm follows MIDI clock (least-squares slope over the last 96 ticks,
  ticks the cable lost counted in from the interval, 0.1 bpm steps); `clock 0` turns that off. **Start** restarts the beat and the time `bgAdvance` counts, **Stop**
  closes every gate, **Continue** changes nothing.
- The Elektron TM-1 does not come up on US2 (it reboots: US2 seems to give it too little 5 V);
  TurboMIDI from the Machinedrum can't be read by a plain cable (set the MD to 1x).
- **Note-off closes the gate:** a short note length on the sending track (MD MID machine LEN)
  gives clicks.
- **CH345 cables:** running-status messages arrive without their status byte (the firmware puts
  it back), and the input is not opto-isolated: with the board's audio going into the
  Machinedrum it drops out for 40-400 ms whenever the board plays (notes in the gap are lost).
  An isolated MIDI input fixes that (audio isolation transformer, an opto-isolated interface,
  or a DIN opto input on a GPIO).
- The host keeps 8 IN transfers queued and also collects them inside SD reads (time-stamped),
  so loading banks doesn't drop or delay-stamp MIDI.
- **Editor in the browser:** `.venv/bin/python3 host/midimap_web.py`, then http://localhost:8765:
  the board's map as tables (CC -> control per page, the reverb page, the cutter's channel),
  edit, warnings for clashes, "Send to board" (the board checks it, saves it, keeps the old one as
  `/midimap.json.bak`, uses it at once), export / import, live MIDI (the rows light up). It holds
  the console like the other tools; `--mock` works without the board. `host/midimap-ui start`
  (runs it in the background if it isn't running, opens the browser) / `host/midimap-ui stop`
  (frees the console), handy for desktop shortcuts.
- Console: `usb`, `usbdesc`, `midimon 1` (decoded) / `2` (raw, timestamped) / `3` (raw incl.
  clock), `midimap [reload]`, `midiin <st> <d1> <d2>` (hex).

## Playing state through power cycles

The board has no shutdown, it gets unplugged, so it keeps its playing state on its own: every
synth knob (presets A / B and the morph too, so tweaks never kept come back), each sampler
voice's controls (bank and sample included), the reverb, the cutter channel's CCs (sent to the
ESP when its link comes up), the Twister's instrument and bank, MIDI clock follow. About 5 s
after the last change (at most every 30 s while things keep changing) it writes them to the
board's SPI flash: a ring of 256 sectors at 13 MB, below the top 2 MB its protection bits cover (`fw/state.c`, records in
`fw/state_rec.c`: items keyed by name hashes, a sequence number and a CRC; the header page goes
last and the record is read back). At boot the newest valid record comes back, so a write cut
short by the power only loses that one save. Nothing goes to the SD card. A Machinedrum kit load
still sends its own values over them.

**Defaults:** hold **UP** for 2 s while it runs (it then reboots), or hold it while plugging in
and for about 10 s after (the firmware starts about 8 s after power and looks at it from then on): an empty "defaults" record makes the next boots start from the defaults.
Console `state` (status), `state save`, `state defaults`, `state on|off` (autosave), `state dump`,
`state erase` (the whole area), `state unprotect` (if the flash's protection bits are set).
`host/test_state.c` checks the records on the PC (writes cut at any byte, corrupt records, the
ring wrapping).

**The eight LEDs** (`fw/leds.c`): during boot one lights per stage done (card mounted, samples
indexed, MIDI map, wavetables, presets, ESP link, USB devices, ready; a missing one stays dark),
so a boot that hangs shows where. Then: 0-3 the beat in the bar (dark while stopped), 4 MIDI in,
5 the card busy (blinking after a card fault, fast when the card is left alone until a restart),
6 the ESP link (blinking when down), 7 a change not yet in the flash (a slow blink while things
change all along, e.g. an LFO on a CC: saved every 30 s); a bank taking longer than 150 ms to
load shows a bar across all eight. **With 5 and 7 dark, unplugging loses nothing.** Console
`leds` prints what they show.

## Behaviour notes (design decisions)

- Grain engine = BufGrainPlay: "OLA stretch" and "granular" are only parameter values.
  `/slot/n/` names = BufGrainPlay arguments (`bufNum pos rate pitch grainDur overlap prob
  separation randPos randomPitch`); `pos` ≥ 0 pins, < 0 runs free.
- `/slot/n/algo 1`: phase vocoder (Bungee Basic) with the same rate/pitch/pos/gate
  semantics; switches live with a 5 ms crossfade. Every slot output has a constant
  2.7 ms latency (the PV start-up time), so grain and PV slots stay in sync. Pinned pos +
  PV = spectral freeze. Paulstretch: next.
- `/slot/n/noteMode`: 0 notes 0..127 spread over the sample (0 = the first frame, 127 =
  the last), 1 note k → transient k mod n (note 0 = the first, so with 4 transients notes
  0 4 8 .. play the first), 2 the note's position moved to the nearest transient within
  half a 16th. A sample without transients (or not analysed yet) plays as 0.
- Gate: `(CC10+1)/32` bar in real time (`240/bpm` s per bar, measured engine rate),
  identical for every loop at a given bpm. A note-off ends the gate early (1 ms ramp), so
  the gate length is the longest a note plays; `envHold 1` keeps it open until the note-off.
  `attack` / `release` (1 ms .. 10 s, 1 ms each by default: a click-free gate) fade the voice in
  when a note starts and out once its gate ends; a new note rises from where the fade is.
- Stutter: TRIG latches POS; `REPEATS` retrigger pulses every `INTERVAL` samples
  re-latch the playhead (no record buffer).
- Engine rate 48014.3 Hz (PLL 49.1667 MHz); tempo and pitch are compensated.
- Outputs: slot 0 (drums) on the left channel, every other slot on the right;
  `/slot/n/out` 0 left, 1 right, 2 both.
- Voices: 0 plays `/drums`, 1 and 2 play `/melody`. Defaults: time stretcher, drum notes on
  transients, the melody voices with `bgAdvance` (the drums without).
- `bgAdvance`: a note starts from pos + the file's own playhead in real time, the time since
  Start at the file's sample rate wrapped at its length (no tempo, no rate; after a buffer
  switch the new file's own playhead), then the playhead runs at `rate` from there (slow,
  reverse...). Not synced to the bars: a long file plays a different part on every pass.

## Wavetable synth model

`model/synth_engine.*` is the synth's model, written before its hardware (in the style of
today's software wavetable synths): 2 wavetable
oscillators per voice (256 frames x 2048 samples, octave mip levels in SDRAM played from block-RAM
frame caches, 2x oversampled with an 8-tap sinc read and a half-band decimator), stepped or smooth
table position, two warp slots per oscillator (sync, bend, asym, PWM, mirror, quantize, odd/even,
FM/AM/RM between the oscillators), unison, sub, noise, the quad morph filter of
[QuadMorphFilter](https://github.com/OTODESK4193/QuadMorphFilter) (`model/synth_qmf.h`), 3
envelopes, 4 LFOs and a mod matrix. It renders a song file (`model/synth_songs/`) twice, as an 8x
floating-point reference and as the hardware would compute it (word lengths, control rate,
frame cache and SDRAM traffic), and counts what the hardware version costs:

    model/build_synth.sh
    build/synth/synth_render model/synth_songs/filter.txt      # -> build/synth/filter_{ref,hw}.wav

## Wavetable synth

Three voices, each two wavetable oscillators (unison up to 4, two warps: sync, bend, PWM, asym,
mirror, flip, quantize, odd/even, FM / AM / RM / thru-zero FM, ...), a sub and noise into a
quad morph filter (four slots of clean SVF, Moog, TB-303 or a low-pass gate, blended by an XY
morph), three envelopes, four LFOs (each with a bounce: its cycle as a dropped ball, the shape
repeating shorter and lower each time, speeding up or slowing down) and an 8-slot mod matrix;
mono / legato / portamento. Played on MIDI
channel 9 (its page in `/midimap.json`), by OSC (`/synth/...`) or the console (`synth`,
`synth params`, `synth note 60`, `synth cutoff 800`).

- **Wavetables** are prepared on the PC: `host/prepare_wt.sh <card> [WAVs / folders]` writes
  the built-ins (basic, saw, square, pwm, sine, formant, fold) and any wavetable WAVs (frames
  from the `clm ` chunk, else 2048 samples; other sizes resampled, up to 256 frames) as
  `/wavetables/NN_name.wtl`: their band-limited levels, ready for SDRAM. The card holds as many
  as you like: the file's number is its index, `aBank` / `bBank` pick a bank of 128 (up to 16
  banks) and `aTable` / `bTable` the table in it (two MIDI controls, like the sample banks).
  The chosen table loads in the background while the old one plays, the next one ahead; four
  stay in the 8 MB. The board only reads them. `host/wt_banks.sh <clone> <dir>`
  lays out a clone of mattetti's wavetable collection on GitHub as banks 1..13 (digital, analog +
  EDM, classic, by instrument, by manufacturer, and its single-cycle folders as one table each)
  next to the card's first 128 (`prepare_wt --first N` numbers from N; `--table-per-folder`).
- **Low-pass gate** (filter model 3, after Parker and D'Angelo's model of the Buchla 292,
  DAFx-13; `host/lpg_ref.py` checks the form the microcode uses against the paper's): a
  vactrol-driven gate that closes by itself. `cutoff` is the light on the vactrol (the bottom of
  the knob is dark), `res` its feedback, `drive` the input; the slot's type is the mode: 0 both
  (filter and amplitude), 1 VCA, 2 lowpass (it doesn't close fully: give the amplitude envelope
  a decay), 3 lowpass with a limiter in the feedback (self-oscillating at the top). The vactrol
  rises within about a millisecond and falls 12 to 40 octaves a second (faster when bright), so
  a short strike on the cutoff (an envelope of 10-50 ms) gives the pluck, ~150-250 ms long; an
  LFO with a bounce on the cutoff gives a bouncing ball.
- **Presets** on the card, `/presets/NNN_name.json` (`fw/synth_preset.h`: the patch in natural
  units with the parameter names, the tables by name). `presetA` and `presetB` pick two by
  number, `presetMorph` morphs the patch between them (knobs move along their curve, switches
  and tables change at the middle); a program change on channel 9 picks A. Preset 0 is the
  power-up sound when the card has it. Console `synth save <n> [name]` (the board writes the
  current patch: only on request), `synth load <n>`, `synth delete <n>`, `synth presets`, `synth dump`.
  `synth keep` (the Twister's right top button) writes the patch as it sounds over preset A when
  the morph is below the middle (0..62 of 127), over B above it (64..127), nothing at 63; the morph
  then goes to that end, so the sound stays, and a MIDI knob on the morph takes it again only once
  it reaches that value (pickup: the Machinedrum can't be told). `synth undo` (right bottom) puts
  the last keep's preset and the morph back (one step; the sound stays until the morph moves).
  A save goes to a temporary file, is read back and compared, then replaces the old file, so a
  failed write leaves the old preset (the card's driver recovers the faults the SD core hides,
  see [SD card](#sd-card)). It takes ~0.4 s of card work, with MIDI and the synth served between
  its steps as during a bank load. Console `sdwt <KB>` writes, reads back and compares a
  scratch file `/sdwt.bin`, `sdwt stress <n>` n of them at random sizes, `sdwt rm` removes it.
  `host/lpg_presets.py` builds a set around the low-pass gate and the bounce (`lab` renders each
  in the simulator for its level, `upload` saves them through the board).
- **Live controls** for a drum machine's few knobs, offsets on whatever the preset set (not
  saved in presets): `liveAttack` (every attack), `liveLength` (every decay and release: short
  to long notes in one knob), `liveTune` (semitones), `liveCutoff` (+-5 octaves), `liveMod`
  (every mod route x 0..2), `livePos` (both table positions).
- **Scales:** `scaleMap` on: consecutive MIDI keys are consecutive degrees of `scale` (109: the
  usual ones, the Arabic maqamat in quarter tones, Partch's) in `tuning` (35: just,
  Pythagorean, meantones, well temperaments, equal divisions to 53, Partch's 43, the harmonic
  series, Bohlen-Pierce, Carlos alpha / beta / gamma), key 60 = `root`. A scale uses the tuning
  when it counts in as many steps, else that many equal steps; the chromatic scales play every
  step of the tuning. `noteOffset` adds to the incoming note (held notes too): an LFO on its CC
  is an arpeggiator, in degrees with `scaleMap`.
- **Harmony generator** (ESP32, beside the cutter; `harmony` 1 or 2, 2 from power-up): functional harmony after the
  SuperCollider HarmonyGenerator: a chain of degrees 1 3 6 (resolution) -> 2 4 (preparation) ->
  5 7 (tension) that only moves forward (jumps allowed, often staying) and a cadence at the end
  of each phrase (authentic, deceptive or half, on the roots). A chord that stays moves to its
  next inversion (its bass to the next tone up: root, third, fifth; with the melody, when the
  melody would give the same bass again), except on a cadence. A melody grown from a seed by
  inversion / retrograde / transposition / shuffle / rotation is the bass line (a bassetto,
  `harmMelody`): each step takes the chain's move whose chord has the bass note as root or
  third (a second inversion only as the same chord with the bass moving through it), or else
  bends the bass to the nearest chord tone (~6 % of the steps). The upper voices take the
  chord's other tones, each in the octave that moves least, in order above the bass, without
  parallel or contrary fifths and octaves between any two voices (judged in semitones) and with
  the leading tone resolving. Any scale works the same way (thirds = every other degree), so a
  five-note or a chromatic scale gives its own chords. It sends scale degrees, so the synth's
  scale and tuning apply; `harmBeats`, `harmPhrase`, `harmOctave`, `harmVoices` (1: the bass
  alone), `harmGate`, `harmSeed`. `harmony` 1 plays the chords (MIDI notes on channel 9 wait
  meanwhile); 2 adds the chord's root to the MIDI notes instead, like `noteOffset`, in the octave
  nearest the last one (IV -> V a step up, not six down): in degrees with `scaleMap`, else the
  MIDI note moves by that many degrees of the scale, so a line in the key stays in it (held
  notes follow). With `harmLead` on (CC 80 on channel 9) the chord replaces the shift: each
  MIDI note moves to the chord's nearest tone (root, third, fifth: every other degree), the
  notes of one chord to different ones, a held tone stays, and no two voices move in parallel
  fifths or octaves where a note or two further avoids them (from C E G, I -> IV gives C F A,
  -> V B D G, -> ii A D F, not D F A). When two or more notes sound, the lowest takes the
  chord's bass, which the ESP sends with the root (the bass line of `harmMelody`, else the
  root), the others stay above it: the generator's bass line picks the inversion. The FPGA
  places the notes (`fw/synth_ctl.c` lead_solve, checked by `host/test_harmlead.c`;
  `host/harmony_play.c` prints what a chord played on every step comes out as). A six-note
  scale has only two such chords (every other degree of six). `host/test_harmony.c` checks the rules, the voicing and the offsets on the PC. `harmTrig` 0 steps the chords every
  `harmBeats` beats, 1 on every `harmBeats`-th chord on channel 9, note-ons within 20 ms of the
  first counting as one chord that all gets the same step (in play mode too, where the notes
  don't sound themselves). The ESP sends the next chord's offset ahead and the FPGA
  applies it on the step's 32nd, or before the note that steps it, so the notes of that step
  already have it (a note that started up to 4 ms before a beat step jumps without a glide).

The firmware's control runs every 64 samples (integer arithmetic) and writes only the registers
that change; `sim/tb_synth_fw.cpp` runs it against the RTL in Verilator (pitch, filter, ladders,
scales, degrees, glide, the budget, presets, the live controls, the low-pass gate) and checks its table levels
against the model. A table position moves at most one frame per tick: an oscillator caches two
frames, and a bigger jump (a fast LFO on the position) would replace both and drop out until
they load. In poly mode each voice plays at 1/sqrt(3) so three voices don't clip; a DC blocker
(7.5 Hz) follows the decimator, and the plate reverb has one on its input and its return (its
gain at DC is large: an offset in the send pinned the return to a rail).

### The RTL

The model's audio path in hardware, in the default gateware (`--no-synth` leaves it out: then 5
sample banks stay resident instead of 4 and the BIOS keeps its console). `rtl/synth_osc.v` runs the oscillators as jobs on one datapath: frame caches in
block RAM filled from SDRAM through `rtl/line_arb.v` (the sampler engine keeps priority on the line
queue), the warp ALU, the 8-tap sinc read, sub and noise. `rtl/synth_filt.v` is a microcoded
engine (programs from `scripts/synth_asm.py`): the four filter slots run as threads, the three
voices as lanes; clean SVF, Moog, TB-303 and the low-pass gate (its vactrol runs in the
firmware, at the control rate). `rtl/synth_top.v` adds the voice mixer and the
half-band decimator. The output is mono, added to the right channel, and sent to the plate reverb
(`SMP_G_SYN_SEND`, `fxSend`). Its wavetables live in the top 8 MB of the SDRAM; a write to an
oscillator's level address drops its cached frames (another table or level never plays stale
frames), and a note can restart the unison phases (start phase, randomness).

    cd sim && make synthosc && ./obj_so/Vsynth_osc     # oscillators vs the model's float read
    cd sim && make synthfilt && ./obj_sf/Vsynth_filt   # filter engine vs a float run of its microcode
    cd sim && make synthtop && ./obj_st/Vsynth_top     # end to end -> build/synth/top_saw110.wav
    scripts/ooc/run.sh scripts/ooc/ooc_osc.v osc rtl/synth_osc.v      # one unit alone: area, Fmax
    python3 soc/ulx3s_sampler.py --build [--synth-voices 2]     # the default gateware

Out of context the oscillators take 7.1k LUTs, 15 block RAMs and 17 multipliers (70 MHz), the
filter engine 11.9k LUTs, 4 block RAMs and 15 multipliers (62 MHz). Of the 1024 cycles per sample,
the oscillators use 925 with 3 voices x 2 oscillators x unison 4, the filter engine 980 with four
TB-303 slots. In the full gateware it needs 203 of the 208 block RAMs (with the BIOS built with LTO
and without its console, which frees 9; the boot sequence stays, the prompt goes) and 94 % of the
logic; routing then takes 1-4 hours. Seed 4 (the default): audio 55.2 MHz (49.15 needed), sys
51.6 (45), USB 72.2 (48); 203 / 208 block RAMs, 94 % of the logic, 87 multipliers. The USB host's control port sits behind a register stage
(`_WbSlice` in `soc/ulx3s_sampler.py`): the shared bus's decode into its clock-crossing inputs had
become the sys clock's worst path.

## Board facts (this unit)

ULX3S v3.0.8, LFE5U-85F, SDRAM MT48LC16M16-compatible (32 MB, memtest OK),
SPI flash ISSI IS25LP128 (bitstream @0, firmware boot image @4 MB).
On-board ESP32 (ESP32-D0WD-V3, PSRAM, 16 MB flash) on its own UART: K3 FPGA TX -> ESP RX, K4 ESP
TX -> FPGA RX, 3 Mbaud. The board has the v3.1.6+ ESP pinout (EN J5, GPIO0 F1, GPIO22 L2; the
LiteX platform has the v3.0.x pins), see `host/esp32/README` for the pass-through / esptool.
The ESP's flash voltage is set to 3.3 V by its efuses (its strapping pin could pick 1.8 V at a
reset, which corrupted the flash). The board can't switch itself off while a PC holds US1 (the
FT231X keeps it powered): it gets unplugged, see the LEDs above.

## License

MIT (`LICENSE`), except:

- the phase-vocoder files derived from [Bungee](https://github.com/bungee-audio-stretch/bungee)
  (`model/pv_float.*`, `model/pv_model.*`, `model/pv_render.cpp`, `rtl/pv_unit.v`): Mozilla
  Public License 2.0, as stated in each file;
- FatFs in `fw/fatfs/`: its own BSD-style license (ChaN), in the files;
- the SD card driver `fw/sdc.c` (from LiteX's liblitesdcard) and `soc/sdcard_fix.py` (from
  litesdcard): BSD 2-Clause, as stated in the files;
- the quad morph filter port `model/synth_qmf.h`, derived from
  [QuadMorphFilter](https://github.com/OTODESK4193/QuadMorphFilter): GNU AGPL 3.0, as stated in the
  file (the synth model binary links it); likewise the synth microcode `scripts/synth_asm.py` with
  its output `rtl/sy_ucode.hex` and `sim/tb_synth_filt.cpp`, and the firmware's coefficient
  formulas `fw/synth_filt_ctl.c`. The microcode is in the default gateware and the formulas in the
  firmware, so their bitstream and binary are AGPL too; `--no-synth` builds a gateware without it.
