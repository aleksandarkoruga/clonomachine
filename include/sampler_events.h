/* Control events. The on-board ESP32 (or host/osc_bridge.py) turns OSC / MIDI
 * into these and sends them SLIP-framed to the FPGA soft core:
 *
 *   frame   = SLIP( event[0] .. event[n-1], crc8 )      n >= 1
 *   event   = type u8 | chan u8 | a u8 | b u8 | value i32 (little endian)   (8 bytes)
 *   crc8    = CRC-8, poly 0x07, init 0x00, over all event bytes of the frame
 *   SLIP    : END 0xC0 (also sent before the frame), ESC 0xDB, ESC_END 0xDC, ESC_ESC 0xDD
 *
 * Links: USB console UART (1 Mbaud, mixed with the text shell) and the on-board ESP32's
 * UART (3 Mbaud).
 */
#ifndef SAMPLER_EVENTS_H
#define SAMPLER_EVENTS_H

#include <stdint.h>

enum {
    EV_NOTE_ON   = 0,   /* chan, a = note, b = velocity                                  */
    EV_NOTE_OFF  = 1,   /* chan, a = note                                                */
    EV_CC        = 2,   /* chan, a = cc, b = value                                       */
    EV_PC        = 3,   /* chan, a = program                                             */
    EV_BEND      = 4,   /* chan, value = 0..16383                                        */
    EV_BPM       = 5,   /* value = bpm * 1000                                            */
    EV_CLOCK     = 6,   /* MIDI clock tick (24 ppq)                                      */
    EV_START     = 7,
    EV_STOP      = 8,
    EV_RAW_PARAM = 9,   /* a = slot, b = param id (P_*), value = x * 2^frac (see below)  */
    EV_LOAD_BUF  = 10,  /* a = slot, b = buffer index in the slot's bank                 */
    /* FPGA <-> on-board ESP32 (fw/esplink.c) */
    EV_TICK      = 11,  /* FPGA -> ESP: a 32nd. value = step (since start), chan = source
                           (0 engine beat, 1 MIDI clock), a = flags (bit 0 playing)         */
    EV_OWNER     = 12,  /* FPGA -> ESP: a = slot, b = 1 the cutter plays it, 0 MIDI does    */
    EV_HELLO     = 13,  /* ESP -> FPGA, every <= 1 s: value = protocol version (1); chan = why
                           the ESP last started (bits 0-3: ESP-IDF's esp_reset_reason, 1 power
                           on, 4 panic, 6 task watchdog ...) and after a crash where its link
                           task was (bits 4-7, esp/mpy/cutter/modcutter.c W_*)                */
    /* the wavetable synth (fw/synth.c; its MIDI notes / CCs: the synth channel's events)     */
    EV_SYN_NOTE  = 14,  /* a = scale degree + 64 (64: the root at MIDI 60), b = velocity, 0 off
                           (the harmony generator: degrees go through the synth's scale)     */
    EV_SYN_PARAM = 15,  /* a = parameter (include/synth_params.h), value = natural units x 2^16 */
    EV_SYN_HOFS  = 16,  /* ESP -> FPGA, harmony offset mode: a = offset in scale degrees + 64 for
                           the synth channel's notes; b = 0 now, 1 at the next chord step: the
                           32nd tick value (harmTrig 0) or the next step trig (harmTrig 1);
                           chan = 1 + the chord's bass (a degree in the octave), 0 none */
    EV_SYN_TRIG  = 17,  /* FPGA -> ESP: a chord step trig (every harmBeats-th note-on on the
                           synth's channel, harmTrig 1); the pending offset has just been applied */
    EV_ESP_CRASH = 18,  /* ESP -> FPGA: a piece of the ESP's crash record (include/esp_crash.h):
                           chan = its seq & 255, a = the piece, b = how many, value = 4 bytes of it
                           (little-endian), sent again every few seconds until FPGA -> ESP
                           a = 255, chan = seq: written to the card                            */
    /* the synth's LFOs playing a generator (shapes 6..11): the ESP computes the streams
       (esp/gen/genlink.c), the FPGA steps them on the LFO's own phase, a synced one on the 32nd
       ticks (fw/synth_ctl.c struct sy_gen). chan =
       the LFO (0..3) | the epoch << 2 (a new one on every new type, mode or seed: older values
       are dropped). Values are numbered from the seed (seq); the FPGA holds seq = its steps (now)
       and steps + 1 (next), so a step never waits for the link. */
    EV_GEN_CONF  = 19,  /* FPGA -> ESP: a = the generator (esp/gen/gen.h GEN_*, 255 none), b = its
                           mode, value = its seed; the stream starts again                     */
    EV_GEN_CHAR  = 20,  /* FPGA -> ESP: value = the character, -1..1 x 2^16 (live; before a CONF
                           too: the stream starts with it)                                      */
    EV_GEN_STEP  = 21,  /* FPGA -> ESP: value = the steps the FPGA has taken in this epoch       */
    EV_GEN       = 22   /* ESP -> FPGA: b = seq & 255, value = 0..1 x 2^16                       */
};

struct __attribute__((packed)) smp_event {
    uint8_t type, chan, a, b;
    int32_t value;
};

/* RAW_PARAM ids: OSC /slot/<n>/<name> [f]. Names follow BufGrainPlay's arguments.
 * Value fixed point: x * 2^frac. One X() per line: host/osc_bridge.py parses this list.
 *   X(ID, oscName, frac)   meaning / range                                              */
#define SMP_PARAMS(X)                                                                        \
    X(TRIG,        trig,        0)  /* strobe: restart at pos, gate + stutter             */ \
    X(BUFNUM,      bufNum,      0)  /* buffer index inside the slot's bank (= CC1)        */ \
    X(BANK,        bank,        0)  /* bank of the slot's folder (= program change)       */ \
    X(POS,         pos,         30) /* 0..1: >= 0 re-pins every sample, < 0 runs free     */ \
    X(RATE,        rate,        16) /* playhead speed at the global tempo, -8..8          */ \
    X(PITCH,       pitch,       16) /* grain read speed, 0.03..8                          */ \
    X(GRAINDUR,    grainDur,    16) /* seconds, 0.001..1                                  */ \
    X(OVERLAP,     overlap,     16) /* 0..16 (0: no new grains)                           */ \
    X(PROB,        prob,        16) /* 0..1 onset probability                             */ \
    X(SEPARATION,  separation,  16) /* 0..1 onset jitter                                  */ \
    X(RANDPOS,     randPos,     16) /* 0..1 of buffer, random read offset                 */ \
    X(RANDOMPITCH, randomPitch, 16) /* octaves, -4..4                                     */ \
    X(TEMPOLOCK,   tempoLock,   0)  /* 0/1: stretch to the global bpm; 0 = own speed      */ \
    X(BGADVANCE,   bgAdvance,   0)  /* 0/1: position = pos + background playhead          */ \
    X(MAXGRAINS,   maxGrains,   0)  /* 1..32                                              */ \
    X(SEED,        seed,        0)  /* random seed                                        */ \
    X(ENVDUR,      envDur,      16) /* gate length in seconds                             */ \
    X(ENVBARS,     envBars,     16) /* gate length in bars at the global bpm (default 1)  */ \
    X(ENVHOLD,     envHold,     0)  /* 0/1: gate open until note-off / gateOff            */ \
    X(GATEOFF,     gateOff,     0)  /* strobe                                             */ \
    X(REPEATS,     repeats,     0)  /* stutter retriggers 0..126                          */ \
    X(INTERVAL,    interval,    16) /* stutter period, seconds, <= 0.25                   */ \
    X(AMP,         amp,         16) /* 0..16                                              */ \
    X(ALGOAMP,     algoAmp,     16) /* 0..1                                               */ \
    X(ALGO,        algo,        0)  /* 0 grains (BufGrainPlay), 1 phase vocoder (Bungee)  */ \
    X(PVTRANSIENT, pvTransient, 0)  /* 0/1: phase vocoder transient handling (default 1)  */ \
    X(NOTEMODE,    noteMode,    0)  /* note -> pos: 0 note/127, 1 transients, 2 snapped */ \
    X(KILL,        kill,        0)  /* strobe: silence all grains                         */ \
    X(ENABLE,      enable,      0)  /* 0/1                                                */ \
    X(OUT,         out,         0)  /* output: 0 left, 1 right, 2 both (default: slot 0 left, others right) */ \
    X(FXSEND,      fxSend,      16) /* send into the plate reverb, 0..2 (default 0)       */ \
    X(ATTACK,      attack,      16) /* gate rise, seconds 0.001..10 (default 0.001)       */ \
    X(RELEASE,     release,     16) /* gate fall after it ends, seconds 0.001..10         */ \
    X(PAULSTRETCH, paulstretch, 0)  /* 0 off, 1 as the playhead slows, 2 on (the PV)      */

#define SMP_PARAM_ENUM(id, name, frac) P_##id,
enum { SMP_PARAMS(SMP_PARAM_ENUM) P_NUM_PARAMS };
#undef SMP_PARAM_ENUM

static inline uint8_t smp_crc8(const uint8_t* p, unsigned n) {
    uint8_t c = 0;
    while (n--) {
        c ^= *p++;
        for (int i = 0; i < 8; ++i)
            c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
    }
    return c;
}

#endif
