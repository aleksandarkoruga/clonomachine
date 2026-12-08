<!-- made from README.nfo by scripts/nfo2md.py: edit that file, then run this -->
<pre>
 ░▒▓█▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀█▓▒░

                ████████░███░     ████████░████████░████████░
                ███░     ███░     ███░ ███░███░ ███░███░ ███░
                ███░     ███░     ███░ ███░███░ ███░███░ ███░
                ████████░████████░████████░███░ ███░████████░

        ███████████░████████░████████░███░ ███░███░████████░████████░
        ███░███░███░███▄▄███░███░     ███▄▄███░███░███░ ███░███▄▄▄▄░
        ███░███░███░███▀▀███░███░     ███▀▀███░███░███░ ███░███▀▀▀▀░
        ███░███░███░███░ ███░████████░███░ ███░███░███░ ███░████████░

 ░▒▓█▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄█▓▒░
            a time-stretching sampler &amp; wavetable synth in an ECP5
            ·  gateware  ·  firmware  ·  esp32  ·  controllers  ·

 ╔══════════════════════════════════════════════════════════════════════════╗
 ║                     ░▒▓ R E L E A S E   I N F O ▓▒░                      ║
 ╟──────────────────────────────────────────────────────────────────────────╢
 ║  PLATFORM ....... Radiona ULX3S-85F (Lattice ECP5 LFE5U-85F, 32 MB       ║
 ║                   SDRAM, ESP32)                                          ║
 ║  TYPE ........... Sampler / wavetable synth: gateware + firmware + ESP32 ║
 ║                   firmware                                               ║
 ║  VOICES ......... 3 sample voices (grains or phase vocoder) + 3 synth    ║
 ║                   voices                                                 ║
 ║  ENGINE RATE .... 48014.3 Hz, 2nd-order delta-sigma out (4-bit R-2R or   ║
 ║                   1-bit)                                                 ║
 ║  CONTROL ........ USB-MIDI (Machinedrum), Midi Fighter Twister, OXI E16  ║
 ║                   (our firmware), OSC via a PC bridge, the console       ║
 ║  SOC ............ VexRiscv on LiteX: SDRAM, SD card, SPI flash, USB host ║
 ║                   (OHCI) on US2                                          ║
 ║  TOOLCHAIN ...... yosys + nextpnr-ecp5 + prjtrellis, Verilator, riscv    ║
 ║                   gcc, ESP-IDF + MicroPython                             ║
 ║  <a href="LICENSE">LICENSE</a> ........ MIT, with exceptions (see 13)                          ║
 ║  PROTECTION ..... none (open source)                                     ║
 ╚══════════════════════════════════════════════════════════════════════════╝

 ╔══════════════════════════════════════════════════════════════════════════╗
 ║                         ░▒▓ C O N T E N T S ▓▒░                          ║
 ╟──────────────────────────────────────────────────────────────────────────╢
 ║  01 .... THE RELEASE                                                     ║
 ║  02 .... FILE LIST                                                       ║
 ║  03 .... INSTALL NOTES                                                   ║
 ║  04 .... THE SAMPLER                                                     ║
 ║  05 .... SD CARD                                                         ║
 ║  06 .... MIDI &amp; CONTROLLERS                                              ║
 ║  07 .... WAVETABLE SYNTH                                                 ║
 ║  08 .... PLATE REVERB                                                    ║
 ║  09 .... BREAK CUTTER                                                    ║
 ║  10 .... OSC                                                             ║
 ║  11 .... PLAYING STATE &amp; LEDS                                            ║
 ║  12 .... BOARD FACTS                                                     ║
 ║  13 .... <a href="LICENSE">LICENSE</a>                                                         ║
 ║  14 .... GREETZ                                                          ║
 ╚══════════════════════════════════════════════════════════════════════════╝


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 01 ░▒▓█  T H E  R E L E A S E  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   A time-stretching sampler and wavetable synth on the ULX3S-85F FPGA board:
   · three sample voices on a BufGrainPlay grain engine and a Bungee phase
     vocoder in fabric (per voice, switchable live), with gates, attack /
     release and stutter;
   · a three-voice wavetable synth: two oscillators per voice, a quad morph
     filter (clean SVF, Moog, TB-303, low-pass gate), envelopes, LFOs with a
     bounce, a mod matrix, presets on the card that morph;
   · a PMWave plate reverb;
   · a break cutter, a harmony generator and the generator LFOs' streams on
     the on-board ESP32;
   · a VexRiscv / LiteX SoC: SD sample library, USB-MIDI host (a Machinedrum,
     a Midi Fighter Twister, an OXI E16 with our own firmware), the playing
     state kept through power cycles, status LEDs, OSC control through a PC
     bridge (see 10), delta-sigma audio out.

   # tools/ (yosys, nextpnr, verilator, openFPGALoader, riscv gcc) and .venv
   # (LiteX) on the path
     . ./env.sh

   tools/, .venv/, deps/ (LiteX git clones) and build/ are not versioned; the
   LiteX revisions in use are pinned in <a href="deps.lock">deps.lock</a>, and so is OXI's E16 SDK
   (the controller's firmware, <a href="e16/README.md">e16/README.md</a>; its Arm compiler is in tools/
   too).


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 02 ░▒▓█  F I L E  L I S T  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   <a href="rtl/sampler_engine.v">rtl/sampler_engine.v</a>  audio engine: 3 voices x 32 grains, per-grain SDRAM
                         line cache, gate with attack / release, stutter,
                         latency line, algorithm crossfade, stereo mixer
                         (left/right/both)
   <a href="rtl/pv_unit.v">rtl/pv_unit.v</a>         phase vocoder (Bungee Basic) shared by the voices:
                         FFT, CORDIC, partials, overlap-add rings
   <a href="rtl/reverb_unit.v">rtl/reverb_unit.v</a>     the PMWave plate reverb (bit-exact with the model)
   <a href="rtl/dsm_dac.v">rtl/dsm_dac.v</a>         2nd-order delta-sigma -&gt; 4-bit R-2R (mode 0) or 1-bit
                         (mode 1), OSR 256; one per jack channel
   rtl/synth_*.v         wavetable synth (in the default gateware; --no-synth
                         leaves it out): oscillators, filter engine, mixer
   <a href="rtl/line_arb.v">rtl/line_arb.v</a>        the SDRAM line arbiter (the engine first, then the
                         synth)
   <a href="rtl/">rtl/</a>*.hex             Hann / 2^x / PV sine, CORDIC, synthesis-window ROMs,
                         synth tables (<a href="scripts/gen_roms.py">scripts/gen_roms.py</a>), synth microcode
                         (<a href="scripts/synth_asm.py">scripts/synth_asm.py</a>)
   <a href="model/">model/</a>                bit-exact C++ golden models (engine, pv_model), float
                         references (BufGrainPlay, pv_float = Bungee),
                         pv_render, test_pv_engine; the synth model (synth_*,
                         wt_tables)
   <a href="sim/">sim/</a>                  Verilator: RTL vs model (make run), PV unit job by
                         job (make pvrun), the reverb, the synth's units and
                         its firmware against its RTL, DSM spectrum test;
                         test_sdcard_fix.py (Migen) for the SD fixes
   <a href="include/">include/</a>              sampler_regs.h (engine register map: RTL, model,
                         firmware), sampler_events.h (8-byte control events,
                         SLIP/CRC framing, RAW_PARAM ids), synth_params.h (the
                         synth's parameters), param_info.txt (every control's
                         format, detents, description: <a href="fw/param_rules.h">fw/param_rules.h</a>)
   <a href="soc/ulx3s_sampler.py">soc/ulx3s_sampler.py</a>  LiteX SoC: VexRiscv, SDRAM, SD, SPI flash, ESP32
                         UART, USB host on US2 (OHCI), sampler, synth, reverb
   <a href="soc/sdcard_fix.py">soc/sdcard_fix.py</a>     litesdcard's write path and DMA with the board's
                         fixes
   <a href="fw/">fw/</a>                   firmware: SD card driver (sdc.c), SD index + SDRAM
                         cache (samples.c), tempo / voice logic, USB-MIDI host
                         + MIDI pages (/midimap.json), Monomachine map, the
                         Twister and the E16's pages (twister.c,
                         e16_layout.h), the E16's layer (e16.c,
                         e16_board.c), ESP link (esplink.c), system routes
                         (sysroute.c), reverb control (reverb_ctl.c),
                         playing state (state.c), LEDs
                         (leds.c), shell; the synth's control (synth_ctl.c,
                         synth_filt_ctl.c), wavetable levels (synth_wt.c),
                         presets (synth_preset.c), scales and tunings
                         (scales.c), its board glue (synth.c)
   <a href="esp/">esp/</a>                  the ESP32's MicroPython with our C module: the break
                         cutter (<a href="esp/cutter">esp/cutter</a>), the harmony generator
                         (<a href="esp/harmony">esp/harmony</a>), the LFO generators (<a href="esp/gen">esp/gen</a>)
   <a href="e16/">e16/</a>                  our firmware for the OXI E16, on OXI's SDK
   <a href="scripts/">scripts/</a>              ROM generators, the synth microcode assembler, the
                         nextpnr seed sweep (seed_sweep.sh), out-of-context
                         builds
   <a href="host/">host/</a>                 loader, console, flash script, OSC bridge, SD card
                         and wavetable preparation (prepare_sd, prepare_wt),
                         card backup (sd_backup.sh), MIDI map editor, the
                         Twister's layout and editor, the E16 simulator,
                         preset tools, SuperCollider example, the PC-side
                         tests
   <a href="README.nfo">README.nfo</a>            this file (README.md is made from it by
                         <a href="scripts/nfo2md.py">scripts/nfo2md.py</a>)


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 03 ░▒▓█  I N S T A L L  N O T E S  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   # gateware + BIOS with the default seed (routing 1-4 h; --no-synth:
   # minutes)
     python <a href="soc/ulx3s_sampler.py">soc/ulx3s_sampler.py</a> --build
   # firmware -&gt; <a href="fw/sampler.bin">fw/sampler.bin</a>
     make -C fw
   # into RAM: the dev loop
     python <a href="host/load_fw.py">host/load_fw.py</a> --bit \
         build/ulx3s_sampler/gateware/radiona_ulx3s.bit -i
   # SPI flash: boots alone at power-up
     <a href="host/flash.sh">host/flash.sh</a> [all|bit|fw]
   # shell (status, list, buf, note, set ..)
     python <a href="host/ftdi_console.py">host/ftdi_console.py</a> -i
   # OSC udp:57130 -&gt; board, 1 Mbaud
     python <a href="host/osc_bridge.py">host/osc_bridge.py</a>
   # Monomachine-like load on the bridge
     python <a href="host/osc_stress.py">host/osc_stress.py</a>
   # one-shot console lines
     python <a href="host/console_cmd.py">host/console_cmd.py</a> status usb "list 1"
   # bgAdvance = the file's own playhead
     python <a href="host/check_wallclock.py">host/check_wallclock.py</a>
   # wavetables -&gt; card
     <a href="host/prepare_wt.sh">host/prepare_wt.sh</a> /run/media/$USER/FPGA tables/*.wav
   # the ESP32 (cutter, harmony)
     <a href="host/esp32/build.sh">host/esp32/build.sh</a> &amp;&amp; <a href="host/esp32/flash_esp.sh">host/esp32/flash_esp.sh</a>
   # RTL == model regression
     cd sim &amp;&amp; make run
   # pv_unit == pv_model, job by job
     cd sim &amp;&amp; make pvrun
   # synth firmware vs its RTL
     cd sim &amp;&amp; make synthfw &amp;&amp; ./obj_sfw/Vsynth_top
   # the offline PV renderer
     g++ -O2 -std=c++20 -fwrapv -DPV_RTL_DIR=\"$PWD/rtl\" -o pv_render \
         <a href="model/pv_render.cpp">model/pv_render.cpp</a> <a href="model/pv_float.cpp">model/pv_float.cpp</a> <a href="model/pv_model.cpp">model/pv_model.cpp</a>
   # float and FPGA renders
     ./pv_render in.wav out.wav --speed 0.5 --pitch 3 --loop --fixed \
         out_fpga.wav

   A nextpnr seed's timing only holds for the netlist it was found on. After a
   change to the RTL, route several seeds in parallel and pack one that meets
   all three clocks:

   # Verilog, BIOS
     python <a href="soc/ulx3s_sampler.py">soc/ulx3s_sampler.py</a> --build --no-compile-gateware
   # synthesis (~5 min)
     (cd build/ulx3s_sampler/gateware &amp;&amp; yosys -q -l radiona_ulx3s.rpt \
         radiona_ulx3s.ys)
   # 4 seeds in parallel (a few GB of RAM each) -&gt;
   # build/seeds/&lt;tag&gt;_s&lt;N&gt;.log / .config
     <a href="scripts/seed_sweep.sh">scripts/seed_sweep.sh</a> build/ulx3s_sampler/gateware &lt;tag&gt; 1 2 3 4
   # the bitstream of the seed that passes
     ecppack --bootaddr 0 --compress build/seeds/&lt;tag&gt;_s&lt;N&gt;.config --bit \
         build/ulx3s_sampler/gateware/radiona_ulx3s.bit

   then set nextpnr_seed in <a href="soc/ulx3s_sampler.py">soc/ulx3s_sampler.py</a>. The firmware is built
   against the generated headers; it only needs a rebuild when the registers
   change.

   The console and the loader talk to the FT231X over libusb (pyftdi) because
   openFPGALoader leaves the chip in bit-bang mode. Only one program can hold
   the board at a time (bridge, console or loader).


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 04 ░▒▓█  T H E  S A M P L E R  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   Each voice plays a sample from its bank through one of two engines,
   switched live with a 5 ms crossfade: grains in the time domain, or a phase
   vocoder (the time stretcher) whose analysis frames are grains as well. The
   controls are the arguments of BufGrainPlay, the SuperCollider UGen the
   grain engine implements, under /slot/&lt;n&gt;/ on OSC: bufNum pos rate pitch
   grainDur overlap prob separation randPos randomPitch, with maxGrains, the
   gate and the stutter beside them.

   · GRAINS (algo 0): up to 32 grains per voice (maxGrains), each a
     Hann-windowed segment grainDur long. They start overlap times per
     grainDur (overlap 4: four sound at once), each at 1/overlap of the level,
     and read from a playhead that moves at rate (1 the sample's own speed,
     0.5 half, negative backwards; with tempoLock a loop follows the bpm).
     pitch is each grain's own playback rate, so it transposes without
     changing the time scale. pos &gt;= 0 pins the playhead (a freeze), pos &lt; 0
     lets it run.
   · TIME STRETCH: with the random knobs at 0 the grains come at a steady rate
     and add up to a continuous sound. A playhead slower than 1 makes
     consecutive grains repeat material, a faster one skips some, while the
     pitch stays where it is set.
   · CLOUDS: the random knobs make the stream asynchronous. separation moves
     each grain's start by up to 90 % of the interval either way, prob lets
     each one sound or not (the density), randPos reads each from a random
     offset ahead of the playhead (up to that share of the sample),
     randomPitch transposes each by a random amount within its range in
     octaves, up or down. Short, sparse, scattered grains break the sound into
     a texture; long, dense ones blur it.
   · PHASE VOCODER (algo 1, Bungee Basic, <a href="rtl/pv_unit.v">rtl/pv_unit.v</a>; the voices' default):
     the same rate, pitch, pos and gate. Its grains are analysis frames: every
     512 samples a frame of 85 ms at the playhead is windowed and transformed,
     each partial's phase carries on from the previous frame, and the frames
     are overlap-added four at a time. A pinned pos repeats one spectrum: a
     spectral freeze. Every voice is delayed by 2.7 ms (the PV's start-up), so
     grain and PV voices stay in time with each other.
   · PAULSTRETCH (/slot/&lt;n&gt;/paulstretch 1 / 2): the same unit with random
     phases for every bin, a frozen sound without the PV's periodic buzz; 1
     takes over as the playhead slows (none at 0.25x, all of it at 0.05x), 2
     always. Its frames are the PV's 85 ms, shorter than Paulstretch's usual
     windows, so it is grainier.
   · The grain knobs act on the PV's frames too: prob drops frames, separation
     jitters their times, randPos and randomPitch move each one, overlap sets
     the hop (4 = its own; 1 leaves gaps, 8 is denser), grainDur below 40 ms
     shrinks the analysis window (sharper in time, blurrier in pitch). At
     their defaults they leave the PV as it is.
   · NOTE MODE (/slot/&lt;n&gt;/noteMode): 0 notes 0..127 spread over the sample (0
     = the first frame, 127 = the last), 1 note k -&gt; transient k mod n (note 0
     = the first, so with 4 transients notes 0 4 8 .. play the first), 2 the
     note's position moved to the nearest transient within half a 16th. A
     sample without transients plays as 0.
   · GATE: a length in bars (1/32 bar to 16 bars on the MIDI pages), in real
     time (240/bpm s per bar), the same for every loop at a given bpm. A
     note-off ends the gate early (1 ms ramp), so the gate length is the
     longest a note plays; envHold 1 keeps it open until the note-off. attack
     / release (1 ms .. 10 s, 1 ms each by default: a click-free gate) fade
     the voice in when a note starts and out once its gate ends; a new note
     rises from where the fade is.
   · STUTTER: a note latches the playhead's position; repeats retriggers it
     that many times, every interval samples.
   · The engine runs at 48014.3 Hz (PLL 49.1667 MHz); tempo and pitch are
     scaled to it.
   · OUTPUTS: voice 0 (drums) on the left channel, every other voice on the
     right; /slot/&lt;n&gt;/out 0 left, 1 right, 2 both.
   · VOICES: 0 plays /drums, 1 and 2 play /melody. Defaults: the phase
     vocoder, drum notes on transients, the melody voices with bgAdvance (the
     drums without).
   · BACKGROUND PLAYHEAD (bgAdvance): each file has a playhead of its own that
     runs in real time from MIDI Start, at the file's sample rate, wrapping at
     its end. A note starts from pos plus that playhead and moves at rate from
     there, so a long file plays a different part on every pass, as if it had
     been playing all along.


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 05 ░▒▓█  S D  C A R D  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   FAT32 or exFAT, MBR or GPT. Folders are libraries: /drums -&gt; voice 0,
   /melody -&gt; voices 1 and 2. WAV PCM 8/16/24/32-bit or float 32/64-bit, 1-8
   channels (mixed to mono), any rate.
   · BANKS: every subfolder is a bank; loose files are packed in name order
     into banks of up to 5.5 MB / 127 files (4 banks resident with the synth,
     whose wavetables take the top 8 MB of the SDRAM; 5 without it). A voice's
     whole bank sits in SDRAM: CC1 / bufNum switch instantly inside it.
     Program change / /slot/&lt;n&gt;/bank loads the new bank in the background, the
     requested sample first (~0.1-0.3 s), while the old bank keeps playing;
     the next bank is prefetched, so stepping banks upward is usually instant.
     Loading ~2 MB/s.
   · LONG FILES ARE SPLIT: a WAV longer than 60 s (or larger than a bank)
     becomes the fewest equal parts of at most 60 s (a 300 s recording: 6
     parts of 50 s, the last one ends at the file end), each a sample of its
     own (list shows name.wav#k) in a bank of its own (list 1: 0014 38-Audio
     #0, #1, ...): program change steps through the file. Constants in
     <a href="fw/wavutil.h">fw/wavutil.h</a>; <a href="host/test_wavutil.cpp">host/test_wavutil.cpp</a> checks the conversion and the split.
   · INDEX: &lt;dir&gt;/.smpidx caches format, length, BPM, peak per WAV (name +
     size + date); only new or changed files are parsed (848 files index in
     ~0.8 s). A file in a format the board can't play (e.g. ADPCM) is named at
     boot and skipped.
   · CARD ACCESS (<a href="fw/sdc.c">fw/sdc.c</a>, from LiteX's driver): litesdcard drops a command
     response with a bad CRC without saying so and skips the data phase,
     leaving the card waiting for a block (and, on a write, the block in the
     DMA's FIFO). So writes go one block at a time with CMD13 after each; a
     skipped one is finished with CMD12 and the same block from the FIFO;
     failed transfers are retried after the card is back in its transfer
     state; every wait is bounded. In the gateware (<a href="soc/sdcard_fix.py">soc/sdcard_fix.py</a>,
     <a href="sim/test_sdcard_fix.py">sim/test_sdcard_fix.py</a>) the write path times out on a missing status
     token or an endless busy, and the DMA FIFOs are emptied when a transfer
     is cut short. Console sdc: counters, the card's state and the last
     faults; sdtest: the dropped-response fault made on purpose on /sdwt.bin's
     first block, then the recovery. Reads ~7 MB/s raw.
   · SAMPLE SWITCHES: every grain keeps reading the buffer it started in,
     the playhead moves to the same sixteenth of the bar in the new loop:
     switches crossfade, no gap.
   · BACKUP: <a href="host/sd_backup.sh">host/sd_backup.sh</a> copies the whole card to
     ~/Music/fpga_sd_full_&lt;date&gt; and compares it (it only reads the card).
   · PREPARING A CARD ON THE PC (faster loads, nothing left to analyse on the
     board), also after adding new samples: <a href="host/prepare_sd.sh">host/prepare_sd.sh</a>
     /run/media/$USER/FPGA reports, ... --write backs the card up to
     ~/Music/fpga_sd_backup_&lt;date&gt; (older backups go to the trash: only the
     newest is kept), converts every WAV to mono 16-bit (own rate, normalised)
     and writes .smpidx / .smptr with the firmware's own code. Drum loops that
     are not 2^k beats get a fitting whole-beats tempo (list shows "N beats
     (PC)"); uncertain ones are listed as "maybe". The script builds the tool
     itself.
   · LOUDNESS (<a href="host/loudness.cpp">host/loudness.cpp</a>, checks: <a href="host/test_loudness.cpp">host/test_loudness.cpp</a>): the report
     shows each file's loudness (BS.1770 LUFS) and each folder's spread. Files
     below their folder's target (drums -12, melody -14 LUFS by default,
     --target folder=LUFS) are raised to it: a 3-band compressor and a
     look-ahead limiter (at most --limit dB, default 6) make the room, the
     peak stays at full scale. Louder files stay as they are (the board
     normalises every sample's peak). A levelled file carries a "lvl " chunk
     after its audio and isn't levelled again; --no-loudness skips the stage.
   · TRANSIENTS: &lt;dir&gt;/.smptr caches up to 64 onsets per sample (at most one
     per 1/64 of the sample, the strongest), found by spectral flux
     (<a href="fw/onsets.c">fw/onsets.c</a>, after FluCoMa's OnsetSlice) on the PC by <a href="host/prepare_sd.sh">host/prepare_sd.sh</a>
     or, for files it hasn't seen, at boot (the boot lines name them; about as
     long as the sample; bank loads only copy); list shows the count; used by
     noteMode 1/2. <a href="host/onset_lab.py">host/onset_lab.py</a> compares detectors and checks the board's
     integer version against its float reference, <a href="host/transient_check.py">host/transient_check.py</a>
     scores a card's.


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 06 ░▒▓█  M I D I  &amp;  C O N T R O L L E R S  ░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   A class-compliant USB-MIDI interface on US2 (tested: CH345 cables
   1a86:752d; "U2MIDI Pro" 7104:1400, which stays clean with the board's audio
   going into the Machinedrum) is enumerated by the firmware, directly or
   behind USB hubs (up to 3 hubs, 7-port ones are two hubs in one box, and 9
   MIDI devices, e.g. the cable and a Midi Fighter Twister; their MIDI merges;
   a hub needs its own power supply); console usb shows the tree.

   ░▒▓ MIDI FIGHTER TWISTER ▓▒░ ··············································

   A Midi Fighter Twister gets a port of its own (<a href="fw/twister.c">fw/twister.c</a>; not through
   the MIDI pages), with MIDI out to it. With its encoders set to relative
   (Enc 3FH/41H in its configuration; <a href="host/mft_web.sh">host/mft_web.sh</a> serves a browser editor
   for it), the board owns every value: the left side buttons step through the
   instruments (drums, melody 1, melody 2, synth osc / filter+env / mod /
   routes, harmony, cutter, reverb), its four banks are their pages, the E16's
   (<a href="fw/e16_layout.h">fw/e16_layout.h</a>: related controls in one row, never split over two banks,
   each parameter in one place only, the Machinedrum's live controls and
   presets left out), the rings follow the parameters whatever moves them,
   controls without one are dark.

   Turning acts on the parameter itself, finer than 128 steps (the synth's and
   the reverb's knobs, the voices' curves interpolated; the cutter's
   continuous CCs keep 128); turning a pressed encoder takes coarse steps.
   Values stop at the same detents as on the E16 (<a href="fw/param_rules.h">fw/param_rules.h</a>, generated
   from <a href="include/param_info.txt">include/param_info.txt</a> by <a href="host/param_rules_gen.py">host/param_rules_gen.py</a>: centres, 0 and the
   octaves for semitones, 1 for ratios, 0 dB, powers of two for bar lengths,
   note lengths at the tempo for the stutter interval, the LFO's shapes).
   Choices step (the reverb's glide mode too, and the cutter's phrase bars,
   phrases per section, silences, sample switch, preset, complexity,
   principles and cycle, sent as the values the ESP reads as those states),
   and a list only as far as there is something to pick, on the Twister as on
   the E16 (<a href="fw/ctl.c">fw/ctl.c</a> ctl_steps: a voice's banks and its bank's samples, the
   109 scales, the 35 tunings, the card's wavetable banks and a bank's
   tables), its ring full at the last one; the Machinedrum's CCs wrap over the
   library. A tap on an encoder flips an on / off (the cutter's banks 2 and 3
   have theirs bottom right), a double tap sets the default (on the cutter's
   banks 2 and 3: the knobs at rest, the switches on). On synth mod, bank n is
   LFO n with four destination slots (the routes from that LFO: turning an
   empty one up makes a route, down to none frees it); the eight routes are on
   synth routes, with the four macros (knobs that act only as a route's
   source) on its bank 3 and the system routes (below) on bank 4. After a bank
   or instrument change the encoder with the bank's number blinks;
   <a href="host/twister_layout.py">host/twister_layout.py</a> prints the layout, with a page of what each cutter
   knob does and its values (from <a href="include/param_info.txt">include/param_info.txt</a>); <a href="host/test_twister.c">host/test_twister.c</a>
   checks the controls on the PC. The right top button keeps the synth's patch
   (synth keep, see 07), the right bottom one undoes it. Console twister
   (status, fine / coarse ticks for a whole range, in to feed it a message).

   ░▒▓ OXI E16 ▓▒░ ···························································

   The OXI E16 runs our own firmware (<a href="e16/README.md">e16/README.md</a>) and has the Twister's
   banks as its pages, with names, values, lists and views: the E16's side,
   a PC simulator, and the board's layer (<a href="fw/e16.c">fw/e16.c</a>: the E16 on the USB
   host's second port). The layer is tested on the PC against the
   simulator's stand-in (<a href="host/e16_cboard_test.py">host/e16_cboard_test.py</a>; the controls' rules on
   every control: <a href="host/ctl_rules_test.py">host/ctl_rules_test.py</a>).

   ░▒▓ MIDI PAGES ▓▒░ ························································

   MIDI pages from /midimap.json on the card (written with the defaults when
   missing; edit on a PC, midimap reload on the console) map channels to
   voices: default Machinedrum MIDI machines on channel 5 (drums, voice 0), 3
   (melody, voice 1), 6 (third voice). Consecutive CCs from the page's first
   one (16, 16, 25) drive bufNum bank rate pitch gate interval (the 6 the MD's
   MIDI machine sends), then repeats fxSend overlap randPos randomPitch prob
   separation maxGrains tempoLock bgAdvance envHold pvTransient; velocity =
   volume (a multiplier on top of amp, also while a cutter plays the voice:
   0..1 up to 63, then up to +12 dB at 127), pitch bend = cutter handover
   (voice 0) / noteMode, mod wheel = grains / time stretcher, aftertouch =
   grainDur. gate: 1/32 bar .. 16 bars, exponential (64 ~ 3/4 bar), also while
   the cutter plays. "noteOff": false on a page: note-offs don't end its gate.
   midimap defaults rewrites the file with these (the old one stays as
   /midimap.json.bak). Other channels use the Monomachine table.

   The synth has a page of its own on channel 9 ("synth"), laid out for a drum
   machine's MIDI track (six CCs, mod wheel, aftertouch, pitch bend): notes
   play it, CC 16..21 = liveAttack liveLength noteOffset liveCutoff liveMod
   presetMorph, mod wheel = presetA, aftertouch = presetB, pitch bend =
   livePos, a program change = preset A; CC 22.. the patch's own parameters
   (cutoff res aPos, liveTune on CC 25, mod1Amt fxSend, the envelopes, warps,
   tables, ..., tuning and the harmony generator; the editor and midimap json
   show the list). The reverb's page is channel 8, the cutter's channel 7.

   ░▒▓ NOTES ▓▒░ ·····························································

   · CLOCK: the global bpm follows MIDI clock (least-squares slope over the
     last 96 ticks, ticks the cable lost counted in from the interval, 0.1 bpm
     steps); clock 0 turns that off. Start restarts the beat and the time
     bgAdvance counts, Stop closes every gate, Continue changes nothing.
   · The Elektron TM-1 does not come up on US2 (it reboots: US2 seems to give
     it too little 5 V); TurboMIDI from the Machinedrum can't be read by a
     plain cable (set the MD to 1x).
   · NOTE-OFF CLOSES THE GATE: a short note length on the sending track (MD
     MID machine LEN) gives clicks.
   · CH345 CABLES: running-status messages arrive without their status byte
     (the firmware puts it back), and the input is not opto-isolated: with the
     board's audio going into the Machinedrum it drops out for 40-400 ms
     whenever the board plays (notes in the gap are lost). The U2MIDI Pro
     (above) stays clean in the same setup.
   · The host keeps 8 IN transfers queued and also collects them inside SD
     reads (time-stamped), so loading banks doesn't drop or delay-stamp MIDI.
   · EDITOR IN THE BROWSER: .venv/bin/python3 <a href="host/midimap_web.py">host/midimap_web.py</a>, then
     <a href="http://localhost:8765">http://localhost:8765</a>: the board's map as tables (CC -&gt; control per page,
     the reverb page, the cutter's channel), edit, warnings for clashes, "Send
     to board" (the board checks it, saves it, keeps the old one as
     /midimap.json.bak, uses it at once), export / import, live MIDI (the rows
     light up). It holds the console like the other tools; --mock works
     without the board. <a href="host/midimap-ui">host/midimap-ui</a> start (runs it in the background if it
     isn't running, opens the browser) / <a href="host/midimap-ui">host/midimap-ui</a> stop (frees the
     console), for desktop shortcuts.
   · Console: usb, usbdesc, midimon 1 (decoded) / 2 (raw, timestamped) / 3
     (raw incl. clock), midimap [reload], midiin &lt;st&gt; &lt;d1&gt; &lt;d2&gt; (hex).


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 07 ░▒▓█  W A V E T A B L E  S Y N T H  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   Three voices, each two wavetable oscillators (unison up to 4, two warps:
   sync, bend, PWM, asym, mirror, flip, quantize, odd/even, FM / AM / RM /
   thru-zero FM, ...), a sub and noise into a quad morph filter (four slots of
   clean SVF, Moog, TB-303 or a low-pass gate, blended by an XY morph), three
   envelopes, four LFOs (each with a bounce: its cycle as a dropped ball, the
   shape repeating shorter and lower each time, speeding up or slowing down;
   or a generator, below) and an 8-slot mod matrix; mono / legato /
   portamento. Played on MIDI channel 9 (its page in /midimap.json), by OSC
   (/synth/...) or the console (synth, synth params, synth note 60, synth
   cutoff 800).
   · WAVETABLES are prepared on the PC: <a href="host/prepare_wt.sh">host/prepare_wt.sh</a> &lt;card&gt; [WAVs /
     folders] writes the built-ins (basic, saw, square, pwm, sine, formant,
     fold) and any wavetable WAVs (frames from the "clm " chunk, else 2048
     samples; other sizes resampled, up to 256 frames) as
     /wavetables/NNN_name.wtl: their band-limited levels, ready for SDRAM. The
     board takes up to 2048 (names up to 63 characters; a longer one is
     skipped with a console line): the file's number is its index, aBank /
     bBank pick a bank of 128 (16 banks) and aTable / bTable the table in it
     (two MIDI controls, like the sample banks). The chosen table loads in the
     background while the old one plays, the next one ahead; four stay in the
     8 MB. <a href="host/wt_banks.sh">host/wt_banks.sh</a> &lt;clone&gt; &lt;dir&gt; lays out a clone of mattetti's
     wavetable collection on GitHub as banks 1..13 (digital, analog + EDM,
     classic, by instrument, by manufacturer, and its single-cycle folders as
     one table each) next to the card's first 128 (prepare_wt --first N
     numbers from N; --table-per-folder).
   · LOW-PASS GATE (filter model 3, after Parker and D'Angelo's model of the
     Buchla 292, DAFx-13; <a href="host/lpg_ref.py">host/lpg_ref.py</a> checks the form the microcode uses
     against the paper's): a vactrol-driven gate that closes by itself. cutoff
     is the light on the vactrol (the bottom of the knob is dark), res its
     feedback, drive the input; the slot's type is the mode: 0 both (filter
     and amplitude), 1 VCA, 2 lowpass (it doesn't close fully: give the
     amplitude envelope a decay), 3 lowpass with a limiter in the feedback
     (self-oscillating at the top). The vactrol rises within about a
     millisecond and falls 12 to 40 octaves a second (faster when bright), so
     a short strike on the cutoff (an envelope of 10-50 ms) gives the pluck,
     ~150-250 ms long; an LFO with a bounce on the cutoff gives a bouncing
     ball.
   · GENERATOR LFOs: an LFO's shape past S&amp;H (6..11) plays a generator
     instead of a cycle: markov (a feedback Markov chain), walk (GENDY-style
     Cauchy steps between barriers), chaos (the logistic, sine or tent map),
     net (a feedback neural net), 1/f (white to pink to brown) or sieve
     (residue classes on the step counter); <a href="esp/gen/gen.h">esp/gen/gen.h</a> describes them. One
     value a cycle of the LFO's rate, held till the next; synced, the steps
     fall on the clock's 32nds (rate 4: every 16th). The LFO's other knobs
     become the generator's: mode its variant (the markov's 2..16 states, the
     walk's order, the chaos map, the net's 4 / 8 / 16 neurons, the 1/f's
     octaves, the sieve's moduli; the Twister's ring and the E16 follow the
     count), phase its seed (the same seed, the same stream), bounce its
     character from tame to wild (the chaos map through its period doublings,
     the net from a fixed row to a changing one, the sieve from one class to
     six). Delay and rise still act per note; the three voices share one
     stream. The ESP computes the streams (<a href="include/sampler_events.h">include/sampler_events.h</a> EV_GEN_*,
     <a href="esp/gen/genlink.c">esp/gen/genlink.c</a>): the board tells it each step and holds the value now
     and the next one, so a step never waits for the link; a new type, mode
     or seed starts the stream again, and so does an ESP restart. A preset
     keeps the knobs (a morph switches a generator at the middle), not the
     stream's state. <a href="host/test_genlfo.c">host/test_genlfo.c</a> runs both sides with a delaying link.
   · SYSTEM ROUTES (sr1..4 Src / Dst / Amt, the routes' 4th page on the
     Twister and the E16): an LFO or a macro onto a sampler voice's control
     (rate, pitch, gate, grainDur, randPos, fxSend, volume ...), the reverb's
     (size, decay, damp ... shimmer) or the cutter's (energy .. surprise,
     arrangement, mirror, the time page's knobs: its CCs, sent to the ESP);
     <a href="include/sysroute_list.h">include/sysroute_list.h</a> lists them. The amount is of the destination's
     whole range, either way, on top of the knob: the knob stays where it is
     set (the rings, a turn and the saved state see it), the route moves the
     sound, and the knob comes back when the route goes. They read each LFO
     from a copy of its own that no note restarts (a synced one on the clock's
     32nds, its phase knob the offset; a generator as it steps) and are not
     part of the synth presets, so loading a preset leaves them as they are.
     <a href="fw/sysroute.c">fw/sysroute.c</a>, console "synth routes"; <a href="host/test_sysroute.c">host/test_sysroute.c</a> checks them
     against stand-ins of the voices, the reverb and the link.
   · PRESETS on the card, /presets/NNN_name.json (<a href="fw/synth_preset.h">fw/synth_preset.h</a>: the patch
     in natural units with the parameter names, the tables by name). presetA
     and presetB pick two by number, presetMorph morphs the patch between them
     (knobs move along their curve, switches and tables change at the middle);
     a program change on channel 9 picks A. Preset 0 is the power-up sound
     when the card has it. Console synth save &lt;n&gt; [name] (the current patch),
     synth load &lt;n&gt;, synth delete &lt;n&gt;, synth presets, synth dump. synth keep
     (the Twister's right top button) writes the patch as it sounds over
     preset A when the morph is below the middle (0..62 of 127), over B above
     it (64..127), nothing at 63; the morph then goes to that end, so the
     sound stays, and a MIDI knob on the morph takes it again only once it
     reaches that value (pickup). synth undo (right bottom) puts the last
     keep's preset and the morph back (one step; the sound stays until the
     morph moves). A save goes to a temporary file, is read back and compared,
     then replaces the old file, so a failed write leaves the old preset (the
     card's driver recovers the faults the SD core hides, see 05). It takes
     ~0.4 s of card work, with MIDI and the synth served between its steps as
     during a bank load. Console sdwt &lt;KB&gt; writes, reads back and compares a
     scratch file /sdwt.bin, sdwt stress &lt;n&gt; n of them at random sizes, sdwt
     rm removes it. <a href="host/lpg_presets.py">host/lpg_presets.py</a> builds a set around the low-pass gate
     and the bounce (lab renders each in the simulator for its level, upload
     saves them through the board), <a href="host/gen_presets.py">host/gen_presets.py</a> presets 90..100 around
     the generator LFOs; <a href="host/card_presets.sh">host/card_presets.sh</a> puts a set on the card on the PC
     (the older files of those numbers kept aside, then removed).
   · LIVE CONTROLS for a drum machine's few knobs, offsets on whatever the
     preset set (not saved in presets): liveAttack (every attack), liveLength
     (every decay and release: short to long notes in one knob), liveTune
     (semitones), liveCutoff (+-5 octaves), liveMod (every mod route x 0..2),
     livePos (both table positions).
   · SCALES: scaleMap on: consecutive MIDI keys are consecutive degrees of
     scale (109: the usual ones, the Arabic maqamat in quarter tones,
     Partch's) in tuning (35: just, Pythagorean, meantones, well temperaments,
     equal divisions to 53, Partch's 43, the harmonic series, Bohlen-Pierce,
     Carlos alpha / beta / gamma), key 60 = root. A scale uses the tuning when
     it counts in as many steps, else that many equal steps; the chromatic
     scales play every step of the tuning. noteOffset adds to the incoming
     note (held notes too): an LFO on its CC is an arpeggiator, in degrees
     with scaleMap.

   ░▒▓ HARMONY GENERATOR ▓▒░ ·················································

   The harmony generator runs on the ESP32 beside the cutter (harmony 1 or 2,
   2 from power-up): functional harmony after the SuperCollider
   HarmonyGenerator: a chain of degrees 1 3 6 (resolution) -&gt; 2 4
   (preparation) -&gt; 5 7 (tension) that only moves forward (jumps allowed,
   often staying) and a cadence at the end of each phrase (authentic,
   deceptive or half, on the roots). A chord that stays moves to its next
   inversion (its bass to the next tone up: root, third, fifth; with the
   melody, when the melody would give the same bass again), except on a
   cadence.

   A melody grown from a seed by inversion / retrograde / transposition /
   shuffle / rotation is the bass line (a bassetto, harmMelody): each step
   takes the chain's move whose chord has the bass note as root or third (a
   second inversion only as the same chord with the bass moving through it),
   or else bends the bass to the nearest chord tone (~6 % of the steps). The
   upper voices take the chord's other tones, each in the octave that moves
   least, in order above the bass, without parallel or contrary fifths and
   octaves between any two voices (judged in semitones) and with the leading
   tone resolving. Any scale works the same way (thirds = every other degree),
   so a five-note or a chromatic scale gives its own chords. It sends scale
   degrees, so the synth's scale and tuning apply; harmBeats, harmPhrase,
   harmOctave, harmVoices (1: the bass alone), harmGate, harmSeed.

   harmony 1 plays the chords (MIDI notes on channel 9 wait meanwhile); 2 adds
   the chord's root to the MIDI notes instead, like noteOffset, in the octave
   nearest the last one (IV -&gt; V a step up, not six down): in degrees with
   scaleMap, else the MIDI note moves by that many degrees of the scale, so a
   line in the key stays in it (held notes follow).

   With harmLead on (CC 80 on channel 9) the chord replaces the shift: each
   MIDI note moves to the chord's nearest tone (root, third, fifth: every
   other degree), the notes of one chord to different ones, a held tone stays,
   and no two voices move in parallel fifths or octaves where a note or two
   further avoids them (from C E G, I -&gt; IV gives C F A, -&gt; V B D G, -&gt; ii A D
   F, not D F A). When two or more notes sound, the lowest takes the chord's
   bass, which the ESP sends with the root (the bass line of harmMelody, else
   the root), the others stay above it: the generator's bass line picks the
   inversion. The FPGA places the notes (<a href="fw/synth_ctl.c">fw/synth_ctl.c</a> lead_solve, checked by
   <a href="host/test_harmlead.c">host/test_harmlead.c</a>; <a href="host/harmony_play.c">host/harmony_play.c</a> prints what a chord played on
   every step comes out as). A six-note scale has only two such chords (every
   other degree of six). <a href="host/test_harmony.c">host/test_harmony.c</a> checks the rules, the voicing and
   the offsets on the PC.

   harmTrig 0 steps the chords every harmBeats beats, 1 on every harmBeats-th
   chord on channel 9, note-ons within 20 ms of the first counting as one
   chord that all gets the same step (in play mode too, where the notes don't
   sound themselves). The ESP sends the next chord's offset ahead and the FPGA
   applies it on the step's 32nd, or before the note that steps it, so the
   notes of that step already have it (a note that started up to 4 ms before a
   beat step jumps without a glide).

   ░▒▓ CONTROL ▓▒░ ···························································

   The firmware's control runs every 64 samples (integer arithmetic) and
   writes only the registers that change; <a href="sim/tb_synth_fw.cpp">sim/tb_synth_fw.cpp</a> runs it against
   the RTL in Verilator (pitch, filter, ladders, scales, degrees, glide, the
   budget, presets, the live controls, the low-pass gate) and checks its table
   levels against the model. A table position moves at most one frame per
   tick: an oscillator caches two frames, and a bigger jump (a fast LFO on the
   position) would replace both and drop out until they load. In poly mode
   each voice plays at 1/sqrt(3) so three voices don't clip; a DC blocker (7.5
   Hz) follows the decimator, and the plate reverb has one on its input and
   its return.

   ░▒▓ THE RTL ▓▒░ ···························································

   The model's audio path in hardware, in the default gateware (--no-synth
   leaves it out: then 5 sample banks stay resident instead of 4 and the BIOS
   keeps its console). <a href="rtl/synth_osc.v">rtl/synth_osc.v</a> runs the oscillators as jobs on one
   datapath: frame caches in block RAM filled from SDRAM through
   <a href="rtl/line_arb.v">rtl/line_arb.v</a> (the sampler engine keeps priority on the line queue), the
   warp ALU, the 8-tap sinc read, sub and noise. <a href="rtl/synth_filt.v">rtl/synth_filt.v</a> is a
   microcoded engine (programs from <a href="scripts/synth_asm.py">scripts/synth_asm.py</a>): the four filter
   slots run as threads, the three voices as lanes; clean SVF, Moog, TB-303
   and the low-pass gate (its vactrol runs in the firmware, at the control
   rate). <a href="rtl/synth_top.v">rtl/synth_top.v</a> adds the voice mixer and the half-band decimator.
   The output is mono, added to the right channel, and sent to the plate
   reverb (SMP_G_SYN_SEND, fxSend). Its wavetables live in the top 8 MB of the
   SDRAM; a write to an oscillator's level address drops its cached frames
   (another table or level never plays stale frames), and a note can restart
   the unison phases (start phase, randomness).

   # oscillators vs the model
     cd sim &amp;&amp; make synthosc &amp;&amp; ./obj_so/Vsynth_osc
     cd sim &amp;&amp; make synthfilt &amp;&amp; ./obj_sf/Vsynth_filt # filter engine vs \
         its microcode
   # end to end -&gt; top_saw110.wav
     cd sim &amp;&amp; make synthtop &amp;&amp; ./obj_st/Vsynth_top
   # one unit alone
     <a href="scripts/ooc/run.sh">scripts/ooc/run.sh</a> <a href="scripts/ooc/ooc_osc.v">scripts/ooc/ooc_osc.v</a> osc <a href="rtl/synth_osc.v">rtl/synth_osc.v</a>
   # the default gateware
     python3 <a href="soc/ulx3s_sampler.py">soc/ulx3s_sampler.py</a> --build [--synth-voices 2]

   Out of context the oscillators take 7.1k LUTs, 15 block RAMs and 17
   multipliers (70 MHz), the filter engine 7.0k LUTs, 13 block RAMs (9 of them
   its register files, read a cycle ahead, with a bypass for the write at the
   read's own edge) and 15 multipliers (61 MHz). Of the 1024 cycles per
   sample, the oscillators use 925 with 3 voices x 2 oscillators x unison 4,
   the filter engine 981 with four TB-303 slots. In the full gateware it needs
   all 208 block RAMs (with the BIOS built with LTO and without its console,
   commands, SD-card boot and banner, which frees 15; the boot sequence, flash
   or serial, stays) and 90 % of the logic; routing then takes 1-4 hours. Seed
   2 (the default): audio 53.8 MHz (49.15 needed), sys 47.9 (45), USB 75.6
   (48); 208 / 208 block RAMs, 90 % of the logic, 94 multipliers. The USB
   host's control port sits behind a register stage (_WbSlice in
   <a href="soc/ulx3s_sampler.py">soc/ulx3s_sampler.py</a>), which keeps the shared bus's decode off the sys
   clock's critical path.

   ░▒▓ THE MODEL ▓▒░ ·························································

   model/synth_engine.* is the synth's model, written before its hardware (in
   the style of software wavetable synths): 2 wavetable oscillators
   per voice (256 frames x 2048 samples, octave mip levels in SDRAM played
   from block-RAM frame caches, 2x oversampled with an 8-tap sinc read and a
   half-band decimator), stepped or smooth table position, two warp slots per
   oscillator (sync, bend, asym, PWM, mirror, quantize, odd/even, FM/AM/RM
   between the oscillators), unison, sub, noise, the quad morph filter of
   QuadMorphFilter (<a href="model/synth_qmf.h">model/synth_qmf.h</a>), 3 envelopes, 4 LFOs and a mod matrix.
   It renders a song file (<a href="model/synth_songs/">model/synth_songs/</a>) twice, as an 8x floating-point
   reference and as the hardware would compute it (word lengths, control rate,
   frame cache and SDRAM traffic), and counts what the hardware version costs:

     <a href="model/build_synth.sh">model/build_synth.sh</a>
   # -&gt; filter_{ref,hw}.wav
     build/synth/synth_render <a href="model/synth_songs/filter.txt">model/synth_songs/filter.txt</a>


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 08 ░▒▓█  P L A T E  R E V E R B  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   The PMWave UGen as a 2x2 plate (16 waveguide rails up to 40 ms) in the
   gateware (<a href="rtl/reverb_unit.v">rtl/reverb_unit.v</a>, bit-exact with <a href="model/reverb_model.cpp">model/reverb_model.cpp</a>;
   <a href="model/pmwave_ref.cpp">model/pmwave_ref.cpp</a> is the float original): every voice has a send
   (fxSend), the plate comes back on the right output only, so the drums stay
   alone on the left. The soft core runs its control every 256 samples
   (<a href="fw/reverb_ctl.c">fw/reverb_ctl.c</a>: glide, wander, decay tables), MIDI channel 8 is its page
   (all controls on CCs 16..29: size decay damp diffusion wander return send0
   send1 send2 glide spread glideMode shimmer shimInterval; the pitch bend
   sets its control in all 14 bits), the console has rev [&lt;control&gt; &lt;0..127&gt;]
   and revq &lt;control&gt; &lt;0..65536&gt;. The knobs hold 16 bits (the playing state
   keeps them so).
   Shimmer: a pitch shifter in the plate's loop, every pass another interval
   up (an octave; an octave and a fifth; an octave up and one down), with a
   low-pass, a high-pass and a soft clip in the loop. The knob is its
   feedback: from about a third the octaves build up; up + down turns into a
   drone near the top. Its own multiplier and 2 block RAMs, run while the
   plate works. build/host/shimmer_lab --hw (<a href="host/shimmer_lab.cpp">host/shimmer_lab.cpp</a>) renders a
   file through it (the bit-exact model).

   # float vs fixed -&gt; build/reverb/
     build/host/test_reverb loop.wav 4 1 0.3 0.25 0.005
   # unit vs model, sample by sample
     cd sim &amp;&amp; make reverbrun


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 09 ░▒▓█  B R E A K  C U T T E R  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   <a href="esp/cutter/">esp/cutter/</a> is the procedural break cutter (portable C): metric weight x
   tension -&gt; how far a hit moves from the loop -&gt; a move from a palette
   (reorder, repeat, mangle, texture, silence), phrase memory, release, an
   optional conductor. Three of them, one per sampler voice (drums, melody 1,
   melody 2): the same knobs, each with its own dice, its voice's sample and
   loop length, its own heard history. They run on the on-board ESP32 inside
   our own MicroPython (<a href="esp/mpy">esp/mpy</a>: C module cutter + the 3 Mbaud link on the
   ESP's UART0 pins, moved to UART1 when it starts; <a href="esp/boards/ULX3S_CUTTER">esp/boards/ULX3S_CUTTER</a>;
   app <a href="esp/py">esp/py</a>, settings /cutter.json on the ESP):

   # once: ESP-IDF 5.2.2 + MicroPython 1.24.1 -&gt; tools/esp
     <a href="host/esp32/setup_toolchain.sh">host/esp32/setup_toolchain.sh</a>
   # -&gt; build/esp32
     <a href="host/esp32/build.sh">host/esp32/build.sh</a>
   # pass-through, esptool, sampler bitstream back
     <a href="host/esp32/flash_esp.sh">host/esp32/flash_esp.sh</a>

   The ESP starts the cutter one second after boot (Ctrl-C on its REPL before
   that, through the pass-through at 115200, keeps the REPL). Its link task is
   on the ESP's task watchdog: stuck for 3 s, the ESP restarts and the board
   sends it everything again when the link comes back; its hellos say why it
   last started and, after a crash, where the task was stuck. Every crash (a
   panic, a watchdog, a brownout) also leaves a crash record: a hook in
   ESP-IDF's panic handler keeps the CPU state, both backtraces (what ran on
   the core, and the link task's own, from its saved context), the link UART's
   registers and the top of the stack in RTC memory over the restart, the ESP
   sends it to the board until the board has written it to the card as
   /logs/esp_crash_NNN.txt (esp crash shows the last one, esp log 0 keeps them
   off the card), and <a href="host/esp32/crash_decode.py">host/esp32/crash_decode.py</a> &lt;log&gt; names the functions and
   lines from that build's ELF (<a href="host/esp32/build.sh">host/esp32/build.sh</a> keeps each one in
   build/esp32_elfs/), with a hint whether it was a code path or garbage. esp
   on the board's console shows the link, how often it came up and went down,
   and that reason; <a href="host/esp32/listen.py">host/esp32/listen.py</a> listens to the ESP through the
   pass-through without resetting it, <a href="host/esp32/wdt_test.py">host/esp32/wdt_test.py</a> stalls the task
   to check the restart and the crash record, <a href="host/esp32/crash_inject.py">host/esp32/crash_inject.py</a>
   checks the board's side without a crash or the card. The PC can still stand
   in for it over the console with the same protocol (esp sim 1):

   # p N, k energy 0.7, c 1, own 1, s, q
     python <a href="host/cutter_live.py">host/cutter_live.py</a> --preset 2
   # offline: moves + silences per preset
     build/host/cutter_sim 2 8 173.5 -q
     build/host/cutter_sim 6 16 173.5 -q 16=127 27=1 # ... with \
         cutter-channel CCs

   A cutter plays its voice only while the voice's cutter switch is on: the
   drums' at the bottom right of the controllers' cutter bank 1 (or the drum
   page's pitch bend below the centre), melody 1's and 2's in the bottom row
   of bank 2 (or a "cutter" control on their MIDI pages), on the console
   cutter &lt;voice&gt; &lt;0|1&gt; (cutter &lt;0|1&gt;: the drums). Each is saved with the
   state. While a voice is its cutter's, its MIDI notes are ignored as the
   drums' are (the velocity still sets the volume, the gate knob how long each
   cut sounds). Handed back to MIDI, the voice returns as it was: the board
   keeps its sample, stutter (repeats, interval), gain, gate hold and
   bgAdvance from the moment the cutter took it and puts them back (a control
   moved meanwhile comes back at its new value). Its speeds are relative to
   the voice's own rate and pitch, however they were set (the voice's page,
   the Twister, OSC, the console): its 1 is the voice's setting, so a slowed
   or detuned voice stays so under the cutter, and moving rate or pitch while
   it plays moves its cuts too.

   MIDI channel 7 (cutterChannel) goes to all three: CC 16.. energy density
   syncopation anchor build character release memory surprise, CC 25 phrase
   bars (the value, 1..127), CC 26 phrases per section (1..8), CC 27 silences
   per phrase at most (drops and staccato gaps; 0 none, 127 no limit, 1 at
   start-up; a release that drops out keeps one for itself), CC 28 samples
   (below 64 only the voice page's, from 64 the cutter may switch; switching
   at start-up), CC 29 arrangement (0 the loop's own order .. 127 every hit
   from the arrangement; 127 at start-up), CC 30 preset (0..127 spread over
   the presets), mod wheel = release, notes = the rhythmic intensity (the note
   number 0..127 is the syncopation knob: the remaining bars of the phrase
   take it at once, several notes a bar are fine), pitch bend above the centre
   = the conductor plays the form.

   The rhythm page (CC 31.., the controllers' cutter bank 2) acts on metric
   time; at rest (CC 31 0) the cutter plays as without it. CC 31 complexity:
   0..6 of Messiaen's principles on the phrase's rhythm (the first bar's hits
   become a tala, its durations in 16ths; the principles transform it, and it
   runs through the phrase at its own length, across the bar lines; from the
   next phrase). CC 32 which ones: all, dots, added values, expansion /
   contraction, augmentation / diminution, inexact augmentation, chromatic
   durations, dissociation / coagulation, Greek metres. CC 33 the tala's
   length: free, the next prime, or a prime 5..47. CC 34 how often it is made
   non-retrogradable. CC 46 is the page's switch (the bank's bottom right, as
   page 1's is the cutter's own; on at start-up): off, the page is at rest and
   its knobs stay where they are; switched in a phrase it acts from the
   current bar, off bringing back the phrase's own bars (as they were before
   the tala), on growing a tala from this bar. CC 35-45 are free.
   <a href="host/test_cutter_rhythm.c">host/test_cutter_rhythm.c</a> checks each principle against its definition and
   the switch; <a href="host/cutter_gaps.c">host/cutter_gaps.c</a> how long voice 0 goes without a hit or a
   held gate; <a href="host/test_cutter_voices.c">host/test_cutter_voices.c</a> the three cutters (each on its own
   voice, the same phrase grid, their own dice and history).

   The time page (CC 47.., the controllers' cutter bank 3) acts on heard time:
   the cutter keeps what it played, 16th by 16th (2048 of them, a take per
   phrase), and plays against it. All it adds sits on the 16th grid. At rest
   (all 0, the memory and the forecast 64) the cutter plays as without it. CC
   47 haunt: the take some phrases back pulls this one's choices to its own (a
   cut or none, the move, where it read), silently. CC 48 how far back (1..16
   phrases). CC 49 memory: how many phrases the forecast learns from (1..16, 8
   at start-up). CC 50 the forecast (the chance of a cut on each 16th from the
   history: the same 16th in the kept takes and this take's bars so far,
   combined by their certainty as in IDyOM): above the centre the cutter
   fulfils it, below it betrays it. CC 51 ghosts: the old take's cuts where
   this one has none, faint for a 16th. CC 52 pre-echo: a cut the forecast
   expects, faint, a 16th before it. CC 55 eerie presence: once a phrase at
   most, the cut the forecast is surest of is left out (a silence). CC 56
   eerie absence: a faint sound where it is surest nothing comes. CC 57 weird:
   rarely a cut from a sample 3..8 further along the bank, then back. CC 58
   departed agent: how often a rule (one move every 3, 5, 6 or 7 16ths) visits
   for 1..4 phrases, then leaves. CC 62 is the page's switch (the bank's
   bottom right, on at start-up): off, the page is at rest from the next 16th
   (a visiting agent leaves) and its knobs stay where they are; what is heard
   is still kept, so the forecast and the haunt have their history when it is
   on again. CC 53, 54, 59-61 are free. <a href="host/test_cutter_time.c">host/test_cutter_time.c</a> checks the
   rest, the grid, each knob and the switch.

   The core is the arrangement: every hit reads from (progress +
   bar offset + metric stability) rounded to 1/16 of the buffer, so the loop's
   pieces come in a new order, and the cuts act on that. Hits come from a
   pattern generator: density hits, the bits of an intensity number (the
   syncopation knob, randomised within its step) on the 16ths in bit-reversal
   order (downbeat, half bar, quarters, 8ths, 16ths). A voice's sample knob
   (or OSC /slot/&lt;n&gt;/bufNum) picks its cutter's sample; its velocity
   (volume) and gate stay MIDI's, so the gate knob sets how long each cut
   sounds; stutters, freezes and tape stops hold the gate open until they
   return, and a phrase's release that lets the loop run holds it till the
   phrase's one.
   After a stutter, a ratchet or a silence the arrangement comes back on the
   next 16th, at full volume.

   Presets: straight, edits, jungle, drill, tape, v13, texture.


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 10 ░▒▓█  O S C  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   <a href="host/osc_bridge.py">host/osc_bridge.py</a> runs on the PC and turns OSC (UDP 57130) into the
   board's 8-byte control events over the USB console: /slot/&lt;n&gt;/&lt;param&gt; (the
   BufGrainPlay argument names plus the sampler's own: bank, algo, noteMode,
   fxSend, trig, ...), /midi/note|noteoff|cc|pc|bend, /bpm,
   /transport/start|stop; the synth: /synth/&lt;param&gt; &lt;value&gt; in the parameter's
   units (/synth/cutoff 800, /synth/scale 3; the names in
   <a href="include/synth_params.h">include/synth_params.h</a>, console synth params), /synth/note &lt;note&gt; &lt;vel&gt;,
   /synth/degree &lt;degree&gt; &lt;vel&gt; (a scale degree, 0 = the root), presets on the
   card: /synth/preset/save &lt;n&gt; &lt;name&gt;, /synth/preset/load &lt;n&gt;,
   /synth/preset/delete &lt;n&gt;, /synth/preset/list, and /synth/dump (every
   parameter), answered to the sender
   (/synth/preset/saved|loaded|deleted|entry, /synth/param &lt;name&gt; &lt;value&gt;);
   /synth/watch 1 follows the board: every parameter once, then each one that
   changes (MIDI knobs, presets, the morph) as /synth/param, until
   /synth/watch 0. <a href="host/sampler_example.scd">host/sampler_example.scd</a> drives it from SuperCollider; any
   OSC sender (TouchOSC, ...) works the same way. sclang <a href="host/synth_editor.scd">host/synth_editor.scd</a>
   is a preset editor for the synth (every parameter, presets as JSON files on
   the computer and on the board) through the bridge; it follows the board's
   parameters as they change ("Follow the board") and shows its presets A and
   B and the morph (<a href="host/test_synth_editor.scd">host/test_synth_editor.scd</a> checks it headless).


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 11 ░▒▓█  P L A Y I N G  S T A T E  &amp;  L E D S  ░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   The board has no shutdown (it is unplugged), so it keeps its playing state
   itself: every synth knob (presets A / B and the morph too, so tweaks never
   kept come back), each sampler voice's controls (bank and sample included),
   the reverb, the cutter channel's CCs (sent to the ESP when its link comes
   up), the Twister's instrument and bank, MIDI clock follow. About 5 s after
   the last change (at most every 30 s while things keep changing) it writes
   them to the board's SPI flash: a ring of 256 sectors at 13 MB, below the
   top 2 MB its protection bits cover (<a href="fw/state.c">fw/state.c</a>, records in <a href="fw/state_rec.c">fw/state_rec.c</a>:
   items keyed by name hashes, a sequence number and a CRC; the header page
   goes last and the record is read back). At boot the newest valid record
   comes back, so a write cut short by the power only loses that one save. A
   Machinedrum kit load still sends its own values over them.

   DEFAULTS: hold UP for 2 s while it runs (it then reboots), or hold it while
   plugging in and for about 10 s after (the firmware starts about 8 s after
   power and looks at it from then on): an empty "defaults" record makes the
   next boots start from the defaults. Console state (status), state save,
   state defaults, state on|off (autosave), state dump, state erase (the whole
   area), state unprotect (if the flash's protection bits are set).
   <a href="host/test_state.c">host/test_state.c</a> checks the records on the PC (writes cut at any byte,
   corrupt records, the ring wrapping).

   ░▒▓ THE EIGHT LEDS ▓▒░ ····················································

   <a href="fw/leds.c">fw/leds.c</a>. During boot one lights per stage done, so a boot that hangs
   shows where:

     LED  0     1      2         3           4        5      6     7
          card  index  MIDI map  wavetables  presets  ESP    USB   ready

   A stage that never comes (no card, the ESP or USB missing) stays dark.
   Then:

     0-3  the beat in the bar (dark while stopped)
     4    MIDI in
     5    the card busy; blinking after a card fault, fast when the card is
          left alone until a restart
     6    the ESP link; blinking when down
     7    a change not yet in the flash; a slow blink while things change all
          along (an LFO on a CC: saved every 30 s)
     all  a bank taking longer than 150 ms to load: a bar

   With 5 and 7 dark, unplugging loses nothing. Console leds prints what
   they show.


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 12 ░▒▓█  B O A R D  F A C T S  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   ULX3S v3.0.8, LFE5U-85F, SDRAM MT48LC16M16-compatible (32 MB, memtest OK),
   SPI flash ISSI IS25LP128 (bitstream at 0, firmware boot image at 4 MB).
   On-board ESP32 (ESP32-D0WD-V3, PSRAM, 16 MB flash) on its own UART: K3 FPGA
   TX -&gt; ESP RX, K4 ESP TX -&gt; FPGA RX, 3 Mbaud. The board has the v3.1.6+ ESP
   pinout (EN J5, GPIO0 F1, GPIO22 L2; the LiteX platform has the v3.0.x
   pins), see <a href="host/esp32/README">host/esp32/README</a> for the pass-through / esptool. The ESP's
   flash voltage is set to 3.3 V by its efuses (its strapping pin could pick
   1.8 V at a reset, which corrupted the flash). The board can't switch itself
   off while a PC holds US1 (the FT231X keeps it powered): it gets unplugged,
   see 11.


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 13 ░▒▓█  L I C E N S E  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   MIT (<a href="LICENSE">LICENSE</a>), except:
   · the phase-vocoder files derived from Bungee (model/pv_float.*,
     model/pv_model.*, <a href="model/pv_render.cpp">model/pv_render.cpp</a>, <a href="rtl/pv_unit.v">rtl/pv_unit.v</a>): Mozilla Public
     License 2.0, as stated in each file;
   · FatFs in <a href="fw/fatfs/">fw/fatfs/</a>: its own BSD-style license (ChaN), in the files;
   · the SD card driver <a href="fw/sdc.c">fw/sdc.c</a> (from LiteX's liblitesdcard) and
     <a href="soc/sdcard_fix.py">soc/sdcard_fix.py</a> (from litesdcard): BSD 2-Clause, as stated in the
     files;
   · the quad morph filter port <a href="model/synth_qmf.h">model/synth_qmf.h</a>, derived from
     QuadMorphFilter: GNU AGPL 3.0, as stated in the file (the synth model
     binary links it); likewise the synth microcode <a href="scripts/synth_asm.py">scripts/synth_asm.py</a> with
     its output <a href="rtl/sy_ucode.hex">rtl/sy_ucode.hex</a> and <a href="sim/tb_synth_filt.cpp">sim/tb_synth_filt.cpp</a>, and the firmware's
     coefficient formulas <a href="fw/synth_filt_ctl.c">fw/synth_filt_ctl.c</a>. The microcode is in the default
     gateware and the formulas in the firmware, so their bitstream and binary
     are AGPL too; --no-synth builds a gateware without it.


 ▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄▄
 █▓▒░ 14 ░▒▓█  G R E E T Z  ░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░
 ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀

   Built on:

   BufGrainPlay ........ <a href="https://github.com/aleksandarkoruga/BufGrainPlay">https://github.com/aleksandarkoruga/BufGrainPlay</a>
   Bungee .............. <a href="https://github.com/bungee-audio-stretch/bungee">https://github.com/bungee-audio-stretch/bungee</a>
   PMWave .............. <a href="https://github.com/aleksandarkoruga/pmwave">https://github.com/aleksandarkoruga/pmwave</a>
   QuadMorphFilter ..... <a href="https://github.com/OTODESK4193/QuadMorphFilter">https://github.com/OTODESK4193/QuadMorphFilter</a>
   LiteX / litesdcard .. <a href="https://github.com/enjoy-digital/litex">https://github.com/enjoy-digital/litex</a>
   OXI E16 SDK ......... <a href="https://github.com/OXI-Instruments/E16-SDK">https://github.com/OXI-Instruments/E16-SDK</a>
   ULX3S ............... <a href="https://github.com/emard/ulx3s">https://github.com/emard/ulx3s</a>

   · Parker &amp; D'Angelo, "A digital model of the Buchla lowpass-gate"
     (DAFx-13), for the low-pass gate;
   · FluCoMa's OnsetSlice, for the transients; mattetti's wavetable
     collection; FatFs (ChaN);
   · yosys, nextpnr, prjtrellis, Verilator, VexRiscv, ESP-IDF and MicroPython:
     the open toolchain all of this is built with.


                      ·  ·  ·   e n d   o f   f i l e   ·  ·  ·
</pre>
