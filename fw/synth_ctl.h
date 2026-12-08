/* The wavetable synth's control (rtl/synth_top.v): notes and voices, envelopes, LFOs, the mod
 * matrix, and every SY_TICK samples the registers each voice needs (oscillator increments,
 * table positions and levels, warps, filter coefficients, mixer weights and gains). Integer
 * arithmetic per tick (no FPU); tables are built in double at init and when a parameter
 * changes. No hardware here: the register writes go through a callback (fw/synth.c writes the
 * CSRs, sim/tb_synth_fw.cpp feeds them to the RTL in Verilator). */
#ifndef SYNTH_CTL_H
#define SYNTH_CTL_H

#include <stdint.h>

#include "../include/synth_params.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SY_VOICES     3
#define SY_TICK       64      /* samples per control tick (1.33 ms) */
#define SY_MAX_TABLES 32
#define SY_LEVELS     10      /* mip levels 1..9 are stored (level 0, 2048 samples, isn't played) */

/* a wavetable in SDRAM (fw/synth_wt.h builds them) */
struct sy_table {
    char name[28];
    uint16_t frames;               /* 1..256 */
    uint32_t lvl[SY_LEVELS];       /* SDRAM word address of level k's frame 0, k = 1..9 */
};

typedef void (*sy_write_fn)(uint32_t addr, uint32_t data);

struct sy_env {
    uint8_t st;
    int32_t v;                     /* Q24 */
    uint32_t t;                    /* ticks in the stage */
};
struct sy_lfo {
    uint32_t ph, age;
    int32_t held;                  /* S&H, Q16 */
    uint8_t done;
    int8_t bk;                     /* the bounce it's in (bounce_warp; -1 at rest) */
};
struct sy_voice {
    uint8_t active, gate, degree;  /* degree: note is a scale degree + 64 (the harmony generator) */
    int note;
    int32_t vel, rnd;              /* Q16 */
    uint32_t age;                  /* ticks since the note started (stealing) */
    int lead, lead_prev;           /* harmLead: the degree the note moved to (before harmOctave), and
                                      the one its MIDI note had in the chord before (parallels) */
    uint8_t lead_ok, prev_ok;
    int32_t pitch, target;         /* semitones Q16 */
    struct sy_env env[3];
    struct sy_lfo lfo[4];
    int lev[2];                    /* mip level per oscillator (0: choose afresh) */
    int32_t posq[2];               /* table position per oscillator (frames Q16), slewed */
    const void* ptab[2];           /* the table it was for (a new table jumps) */
    int idle_written;
    int32_t fkey[4][4];            /* each filter slot's last inputs (coefficients only when they move) */
    int32_t vac[4];                /* a low-pass gate slot's vactrol: its light, octaves above 20 Hz (Q16) */
};

struct sy_envp { int32_t atk_step, sus; uint32_t hold, dec_ticks, rel_ticks; int32_t dec_k, rel_k; };

#define SY_GEN_TRACE 32            /* the steps a generator keeps for the E16's LFO view */

/* An LFO playing a generator (its shape 6..11: esp/gen/gen.h's markov walk chaos net 1/f sieve;
   its mode the generator's, its phase the seed, its bounce the character). The ESP computes the
   stream (include/sampler_events.h EV_GEN_*); the synth steps it, one step a cycle of the LFO's
   rate (synced: on the 32nd grid of sy_gen_tick32, so a step falls on the beat), and holds the
   value now and the next one, so a step never waits for the link. One stream for the three
   voices, each through its own delay and rise. */
struct sy_gen {
    int8_t type;                   /* GEN_*, -1: a classic shape */
    uint8_t mode, epoch, flags;    /* flags: what fw/synth.c has to tell the ESP (SYG_*) */
    uint32_t seed;
    int32_t character;             /* Q16 -1..1 */
    uint32_t ph, steps;            /* its own phase (not synced), the steps in this epoch */
    int32_t cur, nxt;              /* Q16 0..1 */
    uint8_t have_nxt;
    /* its last steps for the E16's view (0..126, a ring: tpos the next place); tver counts the
       changes (a step, a late value, a new stream) */
    uint8_t trace[SY_GEN_TRACE], tn, tpos;
    uint16_t tver;
};
enum { SYG_CONF = 1, SYG_CHAR = 2, SYG_STEP = 4 };
#define SY_GEN_SHAPE 6             /* lfoNShape from 5.5 on: a generator, round(shape) - 6 */

struct sy_state {
    int32_t knob[SP_NUM];          /* Q16, 0..65536 */
    struct sy_voice v[SY_VOICES];
    struct sy_table tab[SY_MAX_TABLES]; /* all resident (sy_set_tables): aTable / bTable index these */
    int ntab;
    const struct sy_table* osc_tab[2];  /* what oscillators A and B play (0: silent) */
    uint32_t fs_q16, bpm_milli, rng;
    int32_t bend;                  /* -8192 .. 8191 */
    int harm_ofs;                  /* the harmony generator's offset (scale degrees) on MIDI notes */
    int harm_bass;                 /* harmLead: the chord's bass, a degree in the octave (-1 none) */
    int16_t lead_last[128];        /* harmLead: each MIDI note's last degree (LEAD_NONE: none yet) */
    sy_write_fn wr;
    /* derived (sy_param_changed) */
    struct sy_envp envp[3];
    uint32_t lfo_inc[4], lfo_rise[4], lfo_delay[4];   /* per tick / ticks */
    int8_t lfo_sync[4];            /* synced: log2 of cycles per beat; 127 free */
    struct sy_gen gen[4];
    /* each LFO's copy for the system routes (sy_lfo_global): free running, a synced one on the
       clock's 32nds; its own S&H values (its own generator: the voices' random draws unchanged) */
    uint32_t glfo_ph[4], glfo_rng;
    int32_t glfo_held[4];
    int8_t glfo_bk[4];
    int32_t porta_k;               /* Q30, 0: no glide */
    uint8_t dst_param[24];         /* mod destination index -> parameter */
    int ndst;
    int slot_model[4];             /* what the filter threads run */
    int slot_prog[4];              /* their programs (the low-pass gate's type picks one of two) */
    uint32_t inc_a4;               /* phase increment of 440 Hz per sub-sample */
    uint32_t limit_inc;            /* the mip level limit (43.2 kHz) as an increment */
    int32_t ticks;
    /* register shadow: written only when the value changes */
    uint32_t shadow[8192];
    uint8_t valid[8192 / 8];
    uint32_t writes;
};

void sy_init(struct sy_state* s, uint32_t fs_q16, sy_write_fn wr);
void sy_hw_reset(struct sy_state* s);              /* constants, programs, everything rewritten */
void sy_set_tables(struct sy_state* s, const struct sy_table* t, int n); /* every table resident */
void sy_use_table(struct sy_state* s, int osc, const struct sy_table* t); /* or one at a time (fw/synth.c) */
void sy_set_knob(struct sy_state* s, int p, int32_t knob_q16);
void sy_set_cc(struct sy_state* s, int p, int v127);
void sy_set_natural(struct sy_state* s, int p, int32_t x_q16);   /* OSC: natural units x 2^16 */
int32_t sy_natural_q16(const struct sy_state* s, int p);
int32_t sy_knob_of(int p, double natural);           /* natural units -> knob Q16 (no state) */
double sy_natural_of(int p, int32_t knob);           /* and back */
int32_t sy_default_knob(int p);
int sy_param_is_int(int p);
void sy_set_bpm(struct sy_state* s, uint32_t bpm_milli);
void sy_note_on(struct sy_state* s, int note, int vel127, int degree);
void sy_note_off(struct sy_state* s, int note, int degree);
void sy_all_off(struct sy_state* s);
void sy_bend(struct sy_state* s, int v14);
/* harmony offset mode: added to the MIDI notes (not the degree notes) like noteOffset, in scale
   degrees (with scaleMap off: the interval of that degree above the root). Held notes follow;
   notes that started in the last ticks (the same step as the trig) jump without a glide.
   With harmLead the offset stands for its chord (the root and every other degree above it):
   each MIDI note moves to the chord's nearest tone instead, the notes of one chord to different
   ones, avoiding parallel fifths and octaves (fw/synth_ctl.c lead_solve); the lowest note of a
   chord (two or more sounding) takes the chord's bass when it has one (bass: a degree in the
   octave, -1 none), so the generator's bass line picks the inversion. */
void sy_set_harm_offset(struct sy_state* s, int degrees);
void sy_set_harm_chord(struct sy_state* s, int degrees, int bass);
void sy_tick(struct sy_state* s);                  /* one control tick */
/* the generator LFOs (struct sy_gen): a 32nd of the transport (step since start: the synced ones
   step on it), a value from the ESP (EV_GEN's chan, b, value), what to tell the ESP now (the
   EV_GEN_CHAR / CONF / STEP events into out, at most SY_GEN_EVENTS; returns how many), and the
   link came up again (each one restarts) */
#define SY_GEN_EVENTS 12
struct smp_event;
void sy_gen_tick32(struct sy_state* s, uint32_t step);
void sy_gen_in(struct sy_state* s, int chan, int seq8, int32_t v);
int sy_gen_events(struct sy_state* s, struct smp_event* out);
void sy_gen_resend(struct sy_state* s);
/* lfoNMode's choices: per note / one cycle / free (3), or the generator's modes */
int sy_lfo_mode_states(const struct sy_state* s, int l);
/* LFO l as the system routes read it (bipolar Q16, -65536..65536): not per voice and no note
   restarts it (no delay or rise either); classic shapes on a free phase of their own (synced:
   set from the 32nd ticks of sy_gen_tick32, the phase knob the offset); a generator its value */
int32_t sy_lfo_global(const struct sy_state* s, int l);
/* LFO l's generator's last steps (oldest first, 0..126) into v (up to max), how many (0: a
   classic shape, or nothing yet); *ver changes with them */
int sy_gen_trace(const struct sy_state* s, int l, uint8_t* v, int max, uint32_t* ver);
int sy_param_of(const char* name);                 /* -1 if unknown (case-insensitive) */
const char* sy_param_name(int p);
const char* sy_source_name(int src);
int sy_active_voices(const struct sy_state* s);
/* the patch at power-up: a reese bass (every parameter but the tables: A a saw stack, B a table
   to drift through; fw/synth.c picks them by name) */
void sy_patch_reese(struct sy_state* s);

/* fw/synth_filt_ctl.c (AGPL: the coefficient formulas of the quad morph filter's models) */
struct sy_fslot {
    int model, type;
    int32_t g_q24, res_q16, drive_q16;
    uint32_t light_q16; /* the low-pass gate: its vactrol's light as fc / 20 kHz (Q16) */
};
int sy_filt_coefs(const struct sy_fslot* f, uint32_t fs_q16, uint8_t* reg, int32_t* val); /* -> count; fs: the sample rate */
int sy_filt_state_regs(int model, uint8_t* reg, int32_t* val);                             /* reset values */
int sy_filt_start(int model, int type);
void sy_filt_constants(uint32_t fs_q16, uint8_t* reg, int32_t* val, int* n);

#ifdef __cplusplus
}
#endif

#endif
