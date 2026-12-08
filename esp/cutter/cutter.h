/* The break cutter: a procedural engine that cuts voice 0's loop. Portable C (no allocation,
 * floats), shared by the ESP32 firmware and the PC stand-in (host/cutter_live.py).
 *
 * The idea (from a family of SuperCollider break cutters, abstracted): first re-arrange the loop,
 * every hit reading from a scrambled position (the SC cutters' progress + bar offset + metric
 * stability, see arranged() in cutter.c; CC 29 blends it with the loop's own order), then leave
 * that arrangement alone where the meter is strong and cut it up where the meter is weak and
 * tension is high.
 *
 *   metric weight w   metric stability generalised: sum over the units containing the step
 *                     (8th, beat, bar, phrase) of how early in the unit it sits, weighted by the
 *                     unit's length; 1 on the phrase's first step, small just before a downbeat
 *   tension T         rises over the phrase and the section (build: early / linear / late)
 *   deviation d       energy^0.7 * sqrt(T * (1 - w)^(2 anchor)): 0 plays the loop where it is
 *   move              from a palette ordered by disruption (reorder, repeat, mangle, texture,
 *                     silence: character weights the families), its size scaled by d
 *   release           the end of each phrase lets the loop run, fills, or drops out
 *   memory            a phrase's dice can be replayed, mutated with the tension
 *   conductor (auto)  moves the knobs through groove / build / peak / break sections
 *
 * Hits fall on 16ths from a pattern per bar (the SC pattern generator): density hits, the bits of
 * an intensity number (the syncopation knob, randomised within its step) on the positions in
 * bit-reversal order, so syncopation pushes them to the weak positions.
 *
 * The FPGA sends a tick every 32nd (EV_TICK), the bpm, start/stop, who owns voice 0 and the
 * sample's length in 16ths, and the MIDI messages of the cutter channel (CC 16.. = the knobs,
 * CC 25 phrase bars 1..127, CC 26 phrases per section 1..8, CC 27 silences per phrase at most
 * (127: no limit), CC 28 samples: below 64 only the drum page's, from 64 the cutter may switch,
 * CC 29 arrangement: 0 the loop's own order .. 127 every hit from the arrangement (start-up),
 * CC 30 preset (0..127 over the presets); notes = the rhythmic intensity (the note number is the
 * syncopation knob, the remaining bars of the phrase take it at once), pitch bend = conductor
 * auto / manual; CC 31.. the rhythm page, below). The cutter answers with frames of
 * EV_RAW_PARAM events for slot 0, some of them delayed (ratchets, tape stops). Gate length and
 * volume stay MIDI's (the drum page): the cutter's staccato only closes a gate early, stutters,
 * freezes and tape stops hold it open until they return, a release that lets the loop run holds it
 * till the phrase's one. After a stutter, a ratchet or a
 * silence the arrangement comes back on the next 16th, at full volume.
 *
 * The rhythm page (CC 31 .. 46; the controllers' second cutter page) acts on metric time:
 *   CC 31 complexity    Messiaen's principles applied to the phrase's rhythm, 0 .. 6 of them
 *                       (0: off, the bar patterns as above). The first bar's hits become a tala
 *                       (its durations in 16ths), the principles transform it, and the tala then
 *                       runs through the phrase at its own length, across the bar lines.
 *   CC 32 principles    which: all, dots (add / subtract a dot), added values, expansion and
 *                       contraction, followed by its augmentation / diminution, inexact
 *                       augmentation, chromatic durations, dissociation / coagulation, Greek metres
 *   CC 33 cycle         the tala's length: free, the next prime, or a prime 5 .. 47 (16ths)
 *   CC 34 mirror        how often the tala is made non-retrogradable
 *   CC 35 .. 38         reserved (skeleton, skeleton pick, depth, meter)
 *   CC 39 .. 42         unused
 *   CC 43 .. 46         reserved (similarity, reading, hidden variation)
 * CC 47 .. 62 are reserved for the time page (heard history, forecast, ghosts, eerie moves).
 */
#ifndef CUTTER_H
#define CUTTER_H

#include <stdint.h>

#include "../../include/sampler_events.h"

enum cut_knob { /* 0..1 each */
    CK_ENERGY,      /* how far the cuts move away from the loop                        */
    CK_DENSITY,     /* hits per bar                                                     */
    CK_SYNCOPATION, /* 0: hits on the strong positions .. 1: on the weak ones           */
    CK_ANCHOR,      /* how much a strong position protects the loop                     */
    CK_BUILD,       /* tension over the phrase: 0 early, 0.5 linear, 1 late surge       */
    CK_CHARACTER,   /* palette: 0 edits (reorder) .. 0.33 rolls .. 0.66 tape .. 1 texture */
    CK_RELEASE,     /* length of the phrase's release, 0 .. half the phrase             */
    CK_MEMORY,      /* 0 new dice every phrase .. 1 the same phrase again               */
    CK_SURPRISE,    /* wider choice of moves, abrupt conductor changes                  */
    CK_NUM
};

/* the rhythm and time pages: CC CUT_XCC + n, kept as their 7-bit values. Each page has its switch
   (its bottom right knob, where page 1 has the cutter's own): off, the page acts as at rest and
   its knobs stay where they are. */
#define CUT_XCC 31
enum cut_xknob {
    CX_COMPLEXITY = 0, CX_PRINCIPLES = 1, CX_CYCLE = 2, CX_MIRROR = 3,
    CX_RHYTHM_ON = 15, /* CC 46: the rhythm page on (>= 64) or at rest                    */
    /* the time page (CC 47 ..): heard time. 22, 23 free (the ghost voice's, out), 28 .. 30 the
       Machinedrum's record later. At rest: 0, the memory and the forecast 64. */
    CX_HAUNT = 16,    /* an old take's pull on the choices (silent)                      */
    CX_DISTANCE = 17, /* which take: 1 .. 16 phrases back                                */
    CX_HEARD = 18,    /* memory: 1 .. 16 phrases of heard history (the forecast, the haunt) */
    CX_FORECAST = 19, /* 0 betray .. 64 nothing .. 127 fulfil what the history expects   */
    CX_GHOSTS = 20,   /* the old take's hits made audible, faint                         */
    CX_PREECHO = 21,  /* a hit the forecast expects, faint, a 16th before it             */
    CX_PRESENCE = 24, /* eerie: the phrase's surest hit left out                         */
    CX_ABSENCE = 25,  /* eerie: a faint event where the forecast is surest of none       */
    CX_WEIRD = 26,    /* rarely a hit from a sample further away in the bank             */
    CX_AGENT = 27,    /* how often a rule (a move every k 16ths) visits, then leaves     */
    CX_TIME_ON = 31,  /* CC 62: the time page on (>= 64) or at rest; the history is kept either way */
    CX_NUM = 32
};
/* the power-up values: the switches on, the knobs at rest (0, the memory and the forecast 64) */
#define CX_REST(k) ((k) == CX_HEARD || (k) == CX_FORECAST ? 64 : 0)
#define CX_DEFAULT(k) ((k) == CX_RHYTHM_ON || (k) == CX_TIME_ON ? 127 : CX_REST(k))
enum cut_principle { /* CC 32 over these */
    MP_ALL, MP_DOTS, MP_ADDED, MP_EXPAND, MP_AUGMENT, MP_INEXACT, MP_CHROMATIC, MP_DISSOCIATE, MP_GREEK, MP_NUM
};
#define CUT_TALA_MAX 64

enum cut_heard { CH_HEARD = 0x80, CH_HIT = 0x40, CH_FAINT = 0x20, CH_BUSY = 0x10 /* a move ran on */, CH_MOVE = 0x0F };
enum cut_time_stat { CT_HAUNT, CT_FULFIL, CT_BETRAY, CT_GHOST, CT_PREECHO, CT_PRESENCE, CT_ABSENCE,
                     CT_WEIRD, CT_AGENT, CT_ARRIVE, CT_NUM };
const char* cut_time_stat_name(int k);

enum cut_family { CF_REORDER, CF_REPEAT, CF_MANGLE, CF_TEXTURE, CF_SILENCE, CF_NUM };
enum cut_release { CR_RUN, CR_FILL, CR_DROP };

struct cut_params {
    float knob[CK_NUM];
    float palette[CF_NUM];  /* family weights; set from CK_CHARACTER unless a preset fixes them */
    int palette_fixed;
    int release_mode;       /* enum cut_release */
    float accel;            /* ratchets: 0 even .. 1 accelerating like repeatDur / (1 + k) */
    int beats_per_bar, phrase_bars, section_phrases;
    int base_buf;           /* sample in its voice's bank the cutter plays */
    int max_silences;       /* drops / staccato gaps per phrase, -1: no limit */
    int swap;               /* 1: the cutter may switch samples, 0: only base_buf */
    float arrange;          /* 0 the loop's own order .. 1 every hit from the arrangement */
    uint8_t x[CX_NUM];      /* the rhythm and time pages, as their CCs (0..127) */
};

#define CUT_MAX_BARS 127   /* phrase length */
#define CUT_HEARD 2048     /* 16ths of heard history (a ring) */
#define CUT_TAKES 32       /* phrases (takes) in it, by where they start */

#define CUT_MAX_EV 12      /* events per frame */
#define CUT_QUEUE 64       /* frames waiting for their time */

struct cut_frame {
    double due;             /* seconds, on the host's clock (cut_clock / cut_pop) */
    uint32_t seq;           /* order among frames due together */
    uint8_t slot;           /* the voice its events are for (the cutter's) */
    int n;
    struct smp_event ev[CUT_MAX_EV];
};

struct cutter {
    struct cut_params p;    /* the knobs as set                                   */
    struct cut_params e;    /* what plays: the knobs through the conductor        */
    int conductor;          /* 1 auto */
    int preset;
    int slot;               /* the sampler voice it plays: 0 the drums, 1 and 2 the melodies */
    /* from the FPGA */
    float bpm;
    int owner, playing, n16;
    uint32_t step, have_step;
    /* phrase state */
    uint32_t phrase_seed, rng_fresh, rng_phrase;
    uint32_t phrase_idx;
    uint16_t bar_pattern[CUT_MAX_BARS]; /* hits per bar of the phrase (bit k = 16th k) */
    uint16_t plain_pattern[CUT_MAX_BARS]; /* the same without the rhythm page (its switch off) */
    int cond_state, cond_next;
    double busy_until;         /* a ratchet / tape stop owns the voice until then */
    int resume;                /* then the base again, on the next 16th */
    int held;                  /* gate hold as last sent: 1 a move holds it, -1 unknown */
    int silences;              /* in this phrase */
    int last_buf;
    float last_rate;
    /* the rhythm page */
    int tala_n, tala_seed_n, tala_at; /* the phrase's tala (durations in 16ths), the bar it grew from,
                                         where it starts in the phrase (16ths) */
    uint8_t tala[CUT_TALA_MAX], tala_seed[CUT_TALA_MAX];
    int tala_ops[8];          /* the principles applied, in order (MP_*), for views and tests */
    int tala_nops;
    int stats_hits[16];        /* moves taken, for the console / tests */
    /* the time page: what was heard, 16th by 16th (the takes are phrases as played) */
    uint8_t h_kind[CUT_HEARD];  /* CH_* flags | the move */
    uint16_t h_pos[CUT_HEARD];  /* where it read, in 1/65536 of the buffer */
    uint32_t h_at;              /* the ring index of this take's first 16th */
    uint32_t take_at[CUT_TAKES];
    uint16_t take_len[CUT_TAKES];
    uint32_t takes;             /* takes begun (the current one is takes - 1 while live) */
    int take_live;              /* 1: this phrase is heard and recorded */
    uint32_t rng_time;          /* the time page's own dice: at rest it draws none */
    int presence_at, absence_at; /* the eerie's 16ths in this phrase, -1 none */
    float absence_pos;
    struct { int on, period, phase, move, phrases; float r4, r5; } agent;
    float fc_p, fc_c;           /* the last forecast: p(hit), certainty (1 - entropy) */
    int stats_time[CT_NUM];     /* the time page's events, for the console / tests */
    /* output */
    double now;                /* seconds */
    uint32_t seq;
    struct cut_frame q[CUT_QUEUE];
    int nq;
};

void cut_init(struct cutter* c, uint32_t seed);       /* plays voice 0 */
void cut_set_slot(struct cutter* c, int slot);         /* the voice it plays and listens to (EV_OWNER, EV_LOAD_BUF) */
void cut_preset(struct cutter* c, int n);              /* n % cut_npresets()          */
int cut_npresets(void);
const char* cut_preset_name(int n);
void cut_set_knob(struct cutter* c, int k, float v);
void cut_set_conductor(struct cutter* c, int on);
void cut_set_phrase(struct cutter* c, int bars, int sections); /* 0 keeps; from the next phrase */
void cut_set_silences(struct cutter* c, int n);        /* per phrase at most, < 0: no limit */
void cut_set_swap(struct cutter* c, int on);           /* 0: only the drum page's sample */
void cut_set_arrange(struct cutter* c, float v);       /* 0 the loop's own order .. 1 arranged */
void cut_set_intensity(struct cutter* c, float v);     /* the syncopation knob, from this bar on */
void cut_set_x(struct cutter* c, int k, int v);        /* the rhythm and time pages: CC CUT_XCC + k */
const char* cut_principle_name(int p);
/* the host's clock in seconds: set it before cut_rx, which schedules from it */
void cut_clock(struct cutter* c, double t);
/* an event from the FPGA (EV_TICK, EV_BPM, EV_START, EV_STOP, EV_OWNER, EV_LOAD_BUF, the
   cutter channel's EV_CC / EV_NOTE_ON / EV_BEND) */
void cut_rx(struct cutter* c, const struct smp_event* e);
/* the clock moves to t; returns 1 with a frame whose time has come (copied to out), 0 when
   none is due. Call until it returns 0. */
int cut_pop(struct cutter* c, double t, struct cut_frame* out);
double cut_next_due(const struct cutter* c); /* the earliest waiting frame's time, -1 if none */
const char* cut_move_name(int m);
enum { CUT_NMOVES = 15 };

#endif
