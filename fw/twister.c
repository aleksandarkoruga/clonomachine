/* The Midi Fighter Twister (2580:0007): a MIDI port of its own on the USB host. Its default
 * channels (1 encoders and rings, 2 switches and their colours, 3 colour animations, 4 system:
 * banks and side buttons, 5 shifted encoders, 6 ring animations, 8 sequencer) would collide with
 * the Machinedrum's pages, so fw/usbh.c hands everything it sends here.
 *
 * The board talks back (its user guide): ch 1 CC n = encoder n's ring (0..127), ch 2 CC n = its
 * colour (1..126 the hue wheel from blue through cyan, green, yellow, orange, red, magenta back to
 * blue), ch 3 CC n its colour's animation / brightness (1..8 strobe, 17..47 brightness), ch 6 CC n
 * the ring's (65..95 brightness), ch 4 CC 0..3 = 127 its bank.
 *
 * Its encoders are relative (Enc 3FH/41H: 65 a step clockwise, 63 one back; CC n = bank * 16 +
 * encoder), so the board owns every value: an instrument's 64 controls (4 banks of 16, related ones
 * in one row, never split over two banks) act on the parameters themselves, finer than MIDI's 128
 * steps where the parameter allows it (the synth's and the reverb's knobs, the sampler voices'
 * curves interpolated; the cutter's CCs keep 128). Turning a pressed encoder takes coarse steps.
 * A continuous control stops at its detents on the way (fw/param_rules.h, from
 * include/param_info.txt as on the E16: centres, 0 and the octaves for semitones, 1 for ratios,
 * 0 dB, powers of two for bars, note lengths at the tempo for the stutter, the LFO's shapes, ...):
 * caught from 6 ticks away, held for 12 (pressed: 3). A stepped control takes 4 ticks a step (2
 * with more than 16 states, the cutter's long ones one a tick): the voices' and synth's choices,
 * the reverb's glide mode, the cutter's phrase bars, phrases per section, silences, sample
 * switch and preset (sent as the smallest CC value the ESP reads as that state). A tap on the
 * encoder (pressed and let go within 0.4 s, not turned) flips an on / off; a double tap sets the
 * default (the synth's and reverb's power-up values, a voice's centre; an LFO's destination slot:
 * the route removed). Controls without a parameter are dark. Every encoder has the instrument's colour; its brightness tells the parameter's type
 * (TYPE_* below): volume blinks (250 ms half, 125 ms at the least), time breathes (the Twister's
 * own slow pulse), pitch is dim, the others nearly full. A stepped control's ring shows its
 * steps: with n of them (up to 16) state i fills (i + 1) / n of it (two: half or full). The rings
 * follow the parameters
 * whatever moves them (Machinedrum, presets, OSC).
 *
 * The synth's LFO page: bank n is LFO n, as on the E16 (fw/e16_layout.h), with four destination
 * slots in its lower rows: the destination and the amount of the j-th of the synth's eight
 * routes whose source is that LFO. Turning an empty slot's destination up makes a route from the
 * LFO (in the first free one), turning it down to none frees the route; an empty slot is dim, its
 * amount dark. The eight routes themselves are the next instrument.
 *
 * Side buttons (CC Hold, system channel 4): left top CC 8 the next instrument, left bottom CC 10
 * the one before; the middle ones change its bank (it reports CC 0..3). After a bank or instrument
 * change the encoder with the bank's number (1..4 in the top row) blinks for two seconds. Right
 * top CC 11 keeps the synth's patch over preset A or B (the morph's side, synth_keep), right
 * bottom CC 13 undoes that (synth_undo), whatever instrument is showing. */
#include "twister.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../include/sampler_regs.h"
#include "../include/synth_params.h"
#include "engine.h"
#include "esplink.h"
#include "mapping.h"
#include "midimap.h"
#include "param_rules.h"
#include "reverb.h"
#include "slot.h"
#include "synth.h"
#include "synth_ctl.h"
#include "usbh.h"

#define NENC 64

/* ---- the controls ------------------------------------------------------------------------------ */
enum { TK_NONE, TK_SYN, TK_VOICE, TK_REV, TK_CUT, TK_SLOT };
struct ctl {
    uint8_t kind, id, voice; /* id: SP_*, MT_*, RK_*, the cutter's CC, an LFO; voice: VI = the instrument's,
                                a slot's index (+ SLOT_AMT: its amount) */
};
#define VI 0xFF
#define S(x) {TK_SYN, SP_##x, 0}
#define V(x) {TK_VOICE, MT_##x, VI}
#define VS(x, v) {TK_VOICE, MT_##x, v}
#define R(x) {TK_REV, RK_##x, 0}
#define C(n) {TK_CUT, n, 0}
#define __ {TK_NONE, 0, 0}
#define SLOT_AMT 16
#define MD(n, j) {TK_SLOT, n, j}            /* LFO n's j-th destination */
#define MA(n, j) {TK_SLOT, n, SLOT_AMT | j} /* and its amount */

/* a sampler voice (drums, melody 1, 2) */
static const struct ctl L_VOICE[NENC] = {
    /* bank 1 */
    V(BUFNUM), V(BANK), V(RATE), V(PITCH),
    V(GATE), V(VOLUME), V(AMP), V(FXSEND),
    V(REPEATS), V(INTERVAL), V(PROB), V(SEPARATION), /* stutter: repeats and their time together */
    V(OVERLAP), V(GRAINDUR), V(RANDPOS), V(RANDOMPITCH),
    /* bank 2 */
    V(ALGO), V(PVTRANSIENT), V(TEMPOLOCK), V(BGADVANCE),
    V(ENVHOLD), V(NOTEMODE), V(MAXGRAINS), V(OUT),
    V(CUTTER), /* voice 0 only */
};
/* the synth: oscillators and the voice */
static const struct ctl L_OSC[NENC] = {
    S(A_ON), S(A_TABLE), S(A_BANK), S(A_LEVEL),       /* bank 1: oscillator A */
    S(A_OCT), S(A_SEMI), S(A_FINE), S(A_POS),
    S(A_WARP), S(A_WARPAMT), S(A_WARP2), S(A_WARP2AMT),
    S(A_UNISON), S(A_DETUNE), S(A_BLEND), S(A_SMOOTH),
    S(B_ON), S(B_TABLE), S(B_BANK), S(B_LEVEL),       /* bank 2: B, in A's places */
    S(B_OCT), S(B_SEMI), S(B_FINE), S(B_POS),
    S(B_WARP), S(B_WARPAMT), S(B_WARP2), S(B_WARP2AMT),
    S(B_UNISON), S(B_DETUNE), S(B_BLEND), S(B_SMOOTH),
    S(A_PHASE), S(A_RAND), S(A_FILT), __,             /* bank 3: phases, routing, sub, noise */
    S(B_PHASE), S(B_RAND), S(B_FILT), __,
    S(SUB_ON), S(SUB_LEVEL), S(SUB_OCT), S(SUB_SHAPE),
    S(NOISE_ON), S(NOISE_LEVEL), S(SUB_FILT), S(NOISE_FILT),
    S(VOLUME), S(PITCH), S(FXSEND), S(NOTEOFFSET),    /* bank 4: the voice */
    S(MONO), S(LEGATO), S(PORTA), S(PORTAALWAYS),
    S(BENDRANGE), S(ARPRETRIG), __, __,
};
/* the synth: filter, envelopes, macros, the live controls */
static const struct ctl L_FILTER[NENC] = {
    S(CUTOFF), S(RES), S(DRIVE), S(FILTKEY),          /* bank 1: the filter */
    S(MORPHX), S(MORPHY), S(FILT_ON), __,             /* morph X and Y together */
    S(SLOT1), S(SLOT1TYPE), S(SLOT1OCT), __,
    S(SLOT2), S(SLOT2TYPE), S(SLOT2OCT), __,
    S(ENV1A), S(ENV1D), S(ENV1S), S(ENV1R),           /* bank 2: the envelopes, one a row */
    S(ENV2A), S(ENV2D), S(ENV2S), S(ENV2R),
    S(ENV3A), S(ENV3D), S(ENV3S), S(ENV3R),
    S(ENV1H), S(ENV2H), S(ENV3H), __,
    S(SLOT3), S(SLOT3TYPE), S(SLOT3OCT), __,          /* bank 3 */
    S(SLOT4), S(SLOT4TYPE), S(SLOT4OCT), __,
    S(MACRO1), S(MACRO2), S(MACRO3), S(MACRO4),
    S(SCALE), S(TUNING), S(ROOT), S(SCALEMAP),
    S(LIVEATTACK), S(LIVELENGTH), S(LIVETUNE), S(LIVECUTOFF), /* bank 4: live, presets */
    S(LIVEMOD), S(LIVEPOS), __, __,
    S(PRESETA), S(PRESETB), S(PRESETMORPH), __,
};
/* the synth's LFOs: bank n is LFO n, its controls in two rows, then its destination slots */
#define LFO(n) S(LFO##n##SHAPE), S(LFO##n##RATE), S(LFO##n##SYNC), S(LFO##n##MODE), \
               S(LFO##n##RISE), S(LFO##n##DELAY), S(LFO##n##PHASE), __,          \
               MD(n, 0), MA(n, 0), MD(n, 1), MA(n, 1), MD(n, 2), MA(n, 2), MD(n, 3), MA(n, 3)
static const struct ctl L_MOD[NENC] = {
    LFO(1), LFO(2), LFO(3), LFO(4),
};
/* the synth's eight mod routes, one a row: any source (envelopes, macros, wheel ... too) */
#define ROUTE(n) S(MOD##n##SRC), S(MOD##n##DST), S(MOD##n##AMT), __
static const struct ctl L_ROUTES[NENC] = {
    ROUTE(1), ROUTE(2), ROUTE(3), ROUTE(4), ROUTE(5), ROUTE(6), ROUTE(7), ROUTE(8),
};
static const struct ctl L_HARM[NENC] = {
    S(HARMONY), S(HARMTRIG), S(HARMBEATS), S(HARMPHRASE),
    S(HARMOCTAVE), S(HARMVOICES), S(HARMGATE), S(HARMVEL),
    S(HARMMELODY), S(HARMSEED), S(HARMLEAD), __,
    S(SCALE), S(TUNING), S(ROOT), S(SCALEMAP),
};
/* the cutter (on the ESP: its channel's CCs, README), and voice 0 handed to it */
static const struct ctl L_CUT[NENC] = {
    C(16), C(17), C(18), C(19), /* energy density syncopation anchor */
    C(20), C(21), C(22), C(23), /* build character release memory */
    C(24), C(25), C(26), C(27), /* surprise, phrase bars, phrases per section, silences */
    C(28), C(29), C(30), VS(CUTTER, 0), /* samples, arrangement, preset; the cutter on voice 0 */
};
static const struct ctl L_REV[NENC] = {
    R(SIZE), R(DECAY), R(DAMP), R(DIFFUSION),
    R(WANDER), R(RETURN), R(GLIDE), R(SPREAD),
    R(GLIDEMODE), __, __, __,
    VS(FXSEND, 0), VS(FXSEND, 1), VS(FXSEND, 2), S(FXSEND), /* the sends: drums, melody 1, 2, synth */
};

static const struct inst {
    const char* name;
    uint8_t hue;  /* the Twister's colour wheel, 1..126 */
    uint8_t voice;
    const struct ctl* layout;
} g_inst[] = {
    {"drums", 85, 0, L_VOICE},          /* red        */
    {"melody 1", 72, 1, L_VOICE},       /* orange     */
    {"melody 2", 66, 2, L_VOICE},       /* yellow (61 looked green)        */
    {"synth osc", 22, 0, L_OSC},        /* cyan                            */
    {"synth filter", 15, 0, L_FILTER},  /* light blue (8 looked dark blue) */
    {"synth mod", 108, 0, L_MOD},       /* violet (116 looked dark blue)   */
    {"synth routes", 116, 0, L_ROUTES}, /* dark blue                       */
    {"harmony", 45, 0, L_HARM},         /* green      */
    {"cutter", 100, 0, L_CUT},          /* magenta    */
    {"reverb", 33, 0, L_REV},           /* sea green  */
};
#define NINST ((int)(sizeof(g_inst) / sizeof(g_inst[0])))
static uint8_t g_hue[NINST]; /* the colours in use: g_inst's, or set from the console (twister colour) */
static uint8_t hue_of(int i) { return g_hue[i] ? g_hue[i] : g_inst[i].hue; }

/* Parameter types, shown by the encoder's brightness whatever the instrument: volume (levels,
   sends) blinks, time (lengths, envelope times, rates, glides) breathes, pitch (tuning) is
   dim (twister pitch <17..47>). host/twister_layout.py reads these. */
enum { TY_NONE, TY_VOLUME, TY_PITCH, TY_TIME, TY_NUM };
static const uint8_t TYPE_VOLUME_SYN[] = {SP_VOLUME, SP_A_LEVEL, SP_B_LEVEL, SP_SUB_LEVEL, SP_NOISE_LEVEL, SP_FXSEND,
                                          SP_HARMVEL};
static const uint8_t TYPE_VOLUME_VOICE[] = {MT_VOLUME, MT_AMP, MT_FXSEND};
static const uint8_t TYPE_VOLUME_REV[] = {RK_RETURN};
static const uint8_t TYPE_PITCH_SYN[] = {SP_PITCH, SP_NOTEOFFSET, SP_BENDRANGE, SP_A_OCT, SP_A_SEMI, SP_A_FINE, SP_B_OCT,
                                         SP_B_SEMI, SP_B_FINE, SP_SUB_OCT, SP_LIVETUNE, SP_SCALE, SP_TUNING, SP_ROOT,
                                         SP_SCALEMAP, SP_HARMOCTAVE};
static const uint8_t TYPE_PITCH_VOICE[] = {MT_PITCH, MT_RANDOMPITCH};
static const uint8_t TYPE_TIME_SYN[] = {SP_PORTA, SP_ENV1A, SP_ENV1H, SP_ENV1D, SP_ENV1R, SP_ENV2A, SP_ENV2H, SP_ENV2D,
                                        SP_ENV2R, SP_ENV3A, SP_ENV3H, SP_ENV3D, SP_ENV3R, SP_LIVEATTACK, SP_LIVELENGTH,
                                        SP_LFO1RATE, SP_LFO1RISE, SP_LFO1DELAY, SP_LFO2RATE, SP_LFO2RISE, SP_LFO2DELAY,
                                        SP_LFO3RATE, SP_LFO3RISE, SP_LFO3DELAY, SP_LFO4RATE, SP_LFO4RISE, SP_LFO4DELAY,
                                        SP_HARMBEATS, SP_HARMPHRASE, SP_HARMGATE};
static const uint8_t TYPE_TIME_VOICE[] = {MT_RATE, MT_GATE, MT_INTERVAL, MT_GRAINDUR};
static const uint8_t TYPE_TIME_REV[] = {RK_DECAY, RK_GLIDE};
static const uint8_t TYPE_TIME_CUT[] = {25, 26}; /* phrase bars, phrases per section */

static int in_list(const uint8_t* l, int n, int id) {
    for (int i = 0; i < n; ++i)
        if (l[i] == id)
            return 1;
    return 0;
}
#define IN(l, id) in_list(l, (int)sizeof(l), id)

static int type_of(int kind, int id) {
    switch (kind) {
    case TK_SYN:
        return IN(TYPE_VOLUME_SYN, id) ? TY_VOLUME : IN(TYPE_PITCH_SYN, id) ? TY_PITCH : IN(TYPE_TIME_SYN, id) ? TY_TIME : 0;
    case TK_VOICE:
        return IN(TYPE_VOLUME_VOICE, id) ? TY_VOLUME : IN(TYPE_PITCH_VOICE, id) ? TY_PITCH
               : IN(TYPE_TIME_VOICE, id) ? TY_TIME : 0;
    case TK_REV: return IN(TYPE_VOLUME_REV, id) ? TY_VOLUME : IN(TYPE_TIME_REV, id) ? TY_TIME : 0;
    case TK_CUT: return IN(TYPE_TIME_CUT, id) ? TY_TIME : 0;
    default: return 0;
    }
}



/* ---- state ---------------------------------------------------------------------------------- */
/* ch 3 values: 17..47 the colour's brightness, 1..8 strobe, 10..16 pulse; ch 6: the ring's 65..95 */
enum { BR_OFF = 17, BR_MIN = 18, BR_HALF = 32, BR_ON = 42, BREATHE = 11 /* pulse every 4 beats */,
       RING_OFF = 65, RING_ON = 95, BLINK = 6 /* strobe 1/4 beat */ };
#define PITCH_BR 23    /* pitch: dim (17 off .. 47 full; 32 was too bright) */
#define VOL_ON_MS 250  /* volume: half bright this long, */
#define VOL_OFF_MS 125 /* then at the least this long */

static struct {
    int on, inst, bank, monitor;
    int dirty;               /* the visible bank's colours, brightness, rings to send again */
    int fine, coarse;        /* ticks for the whole range: turning, turning pressed */
    int hold, snap;          /* detent: ticks it holds a centre, ticks away it catches one */
    int blink;               /* the encoder blinking, -1 none */
    int pitchbr;             /* pitch's brightness */
    uint32_t blink_until, poll_at;
    uint32_t msgs, sent;
} g_tw = {.fine = 512, .coarse = 64, .hold = 12, .snap = 6, .blink = -1, .pitchbr = PITCH_BR};

static struct {
    int8_t pressed, have;    /* have: pos / rd hold */
    int8_t turned;           /* turned while pressed (not a tap) */
    uint32_t down_at, tap_at; /* when pressed, when last tapped (0 none) */
    int16_t acc;             /* ticks not yet a step (stepped controls) / held at the detent */
    int16_t ring, bright, ringbr; /* last sent, -1 not */
    int32_t pos, rd;         /* a continuous control's exact position, and what reading it gave then:
                                while the reading stays, the position is ours (no drift through a
                                voice's curve); a new reading (the Machinedrum, a preset) replaces it */
} g_e[NENC];


static inline uint32_t now(void) { return eng_status(SMP_SG_SAMPLES); }
/* on a centre: a position read back through a voice's curve can be a few units off */
static inline int at(int32_t a, int32_t b) { return a - b <= 16 && b - a <= 16; }

static void cc_out(int ch, int cc, int v) { /* ch 1..16 */
    g_tw.sent += (uint32_t)usbh_twister_send((uint8_t)(0xB0 | ((ch - 1) & 15)), (uint8_t)(cc & 127), (uint8_t)(v & 127));
}

/* ---- the LFO banks' destination slots: the synth's eight routes by their source --------------- */
_Static_assert(SP_MOD2SRC == SP_MOD1SRC + 3 && SP_MOD8AMT == SP_MOD1SRC + 23, "the routes' parameters in a row");
#define RT(r, k) (SP_MOD1SRC + 3 * (r) + (k)) /* route r's source (k 0), destination (1), amount (2) */
static int syn_int(int p) {
    const double x = sy_natural_of(p, synth_knob_get(p));
    return (int)(x + (x < 0 ? -0.5 : 0.5));
}
static void syn_int_set(int p, int v) { synth_knob_set(p, sy_knob_of(p, v)); }
static int syn_int_hi(int p) { return (int)(sy_natural_of(p, 65536) + 0.5); }
/* the j-th route from LFO n with a destination, -1 none */
static int slot_route(int n, int j) {
    for (int r = 0; r < 8; ++r)
        if (syn_int(RT(r, 0)) == SYS_LFO1 + n - 1 && syn_int(RT(r, 1)) != 0 && j-- == 0)
            return r;
    return -1;
}
/* a route to take for a new one: an empty one, else one doing nothing (its amount 0); -1 none */
static int free_route(void) {
    for (int r = 0; r < 8; ++r)
        if (syn_int(RT(r, 0)) == 0 || syn_int(RT(r, 1)) == 0)
            return r;
    for (int r = 0; r < 8; ++r) {
        const double a = sy_natural_of(RT(r, 2), synth_knob_get(RT(r, 2)));
        if (a > -1e-4 && a < 1e-4)
            return r;
    }
    return -1;
}
static void clear_route(int r) {
    syn_int_set(RT(r, 0), 0);
    syn_int_set(RT(r, 1), 0);
    synth_knob_set(RT(r, 2), sy_default_knob(RT(r, 2)));
}

/* encoder n's control for the instrument, the voice filled in, a slot with a route as that route's
   destination or amount; NULL none */
static const struct ctl* ctl_of(int n, struct ctl* tmp) {
    const struct inst* in = &g_inst[g_tw.inst];
    const struct ctl* c = &in->layout[n];
    if (c->kind == TK_NONE)
        return 0;
    *tmp = *c;
    if (tmp->voice == VI)
        tmp->voice = in->voice;
    if (tmp->kind == TK_VOICE && tmp->id == MT_CUTTER && tmp->voice != 0)
        return 0; /* only voice 0 is the cutter's */
    if ((tmp->kind == TK_SYN || tmp->kind == TK_SLOT) && !synth_present())
        return 0;
    if (tmp->kind == TK_CUT && !mapping_cutter_channel())
        return 0;
    if (tmp->kind == TK_SLOT) {
        const int r = slot_route(tmp->id, tmp->voice & (SLOT_AMT - 1));
        if (r >= 0) {
            tmp->id = (uint8_t)RT(r, tmp->voice & SLOT_AMT ? 2 : 1);
            tmp->kind = TK_SYN;
            tmp->voice = 0;
        } else if (tmp->voice & SLOT_AMT)
            return 0; /* an empty slot's amount */
    }
    return tmp;
}

/* the cutter's CCs as the ESP reads them (esp/cutter/cutter.c; host/e16_sim.py esp_reads, tested
   against it): a state of a stepped one (25 phrase bars 1..127, 26 phrases per section 1..8, 27
   silences, 28 the sample switch, 30 the preset), else the value */
static int cut_states(int cc) { return cc == 25 ? 127 : cc == 26 ? 8 : cc == 28 ? 2 : cc == 30 ? 7 : 128; }
static int cut_reads(int cc, int v) {
    switch (cc) {
    case 25: return (v < 1 ? 1 : v) - 1;
    case 26: return v * 7 / 127;
    case 28: return v >= 64;
    case 30: return v * 7 / 128;
    default: return v;
    }
}
static int cut_value(int cc, int st) { /* the smallest CC value read as state st */
    for (int v = 0; v < 128; ++v)
        if (cut_reads(cc, v) == st)
            return v;
    return 127;
}

static int syn_lo(int p) { return (int)(sy_natural_of(p, 0) + (sy_natural_of(p, 0) < 0 ? -0.5 : 0.5)); }

/* stepped controls: their states (0: continuous) */
static int states(const struct ctl* c) {
    switch (c->kind) {
    case TK_SYN:
        if (!sy_param_is_int(c->id))
            return 0;
        {
            const double hi = sy_natural_of(c->id, 65536);
            return (int)(hi + (hi < 0 ? -0.5 : 0.5)) - syn_lo(c->id) + 1;
        }
    case TK_SLOT: return syn_int_hi(SP_MOD1DST) + 1; /* an empty slot: the destinations, none first */
    case TK_VOICE: return mapping_slot_states(c->id);
    case TK_REV: return c->id == RK_GLIDEMODE ? 2 : 0;
    case TK_CUT: return cut_states(c->id);
    default: return 0;
    }
}

/* the value: a state, or a position 0..65536 */
static int32_t get(const struct ctl* c) {
    switch (c->kind) {
    case TK_SYN:
        if (sy_param_is_int(c->id)) {
            const double x = sy_natural_of(c->id, synth_knob_get(c->id));
            return (int32_t)(x + (x < 0 ? -0.5 : 0.5)) - syn_lo(c->id);
        }
        return synth_knob_get(c->id);
    case TK_VOICE: return mapping_slot_get(c->voice, c->id);
    case TK_REV: return c->id == RK_GLIDEMODE ? reverb_knob_q16_value(c->id) >= 32768 : reverb_knob_q16_value(c->id);
    case TK_CUT: return cut_reads(c->id, esplink_cutter_cc(c->id) < 0 ? 64 : esplink_cutter_cc(c->id));
    default: return 0; /* an empty slot: none */
    }
}

static void set(const struct ctl* c, int32_t x) {
    switch (c->kind) {
    case TK_SYN:
        if (sy_param_is_int(c->id))
            synth_knob_set(c->id, sy_knob_of(c->id, syn_lo(c->id) + x));
        else
            synth_knob_set(c->id, x);
        break;
    case TK_VOICE: mapping_slot_set(c->voice, c->id, x); break;
    case TK_REV: reverb_knob_q16(c->id, c->id == RK_GLIDEMODE ? (x ? 65536 : 0) : x); break;
    case TK_CUT: {
        const int ch = mapping_cutter_channel();
        if (ch)
            esplink_forward_midi((uint8_t)(0xB0 | (ch - 1)), c->id, (uint8_t)cut_value(c->id, (int)x));
        break;
    }
    case TK_SLOT: { /* an empty slot turned up: a route from its LFO to that destination */
        const int r = x > 0 ? free_route() : -1;
        if (r >= 0) {
            syn_int_set(RT(r, 2), 0);
            syn_int_set(RT(r, 0), SYS_LFO1 + c->id - 1);
            syn_int_set(RT(r, 1), (int)x);
        }
        break;
    }
    default: break;
    }
}

/* a continuous control's detents (fw/param_rules.h) as positions inside the range, ascending */
#define MAXDET 16
static int detents(const struct ctl* c, int32_t* out) {
    const int kind = c->kind == TK_SYN ? PR_SYN : c->kind == TK_VOICE ? PR_VOICE : c->kind == TK_REV ? PR_REV : -1;
    if (kind < 0 || states(c))
        return 0;
    int n = 0;
    for (int i = 0; i < PR_NDETENTS; ++i) {
        const struct pr_detents* d = &PR_DETENTS[i];
        if (d->kind != kind || d->id != c->id)
            continue;
        int32_t tempo[sizeof(PR_TEMPO_BAR) / sizeof(PR_TEMPO_BAR[0])];
        const int32_t* v = d->v;
        int np = d->n;
        if (d->rule == PR_TEMPO) { /* note lengths at the tempo, in seconds */
            const int64_t bar = g_bpm_milli ? (int64_t)240000 * 65536 / g_bpm_milli : 2 * 65536;
            for (np = 0; np < (int)(sizeof(tempo) / sizeof(tempo[0])); ++np)
                tempo[np] = (int32_t)((bar * PR_TEMPO_BAR[np]) >> 16);
            v = tempo;
        }
        for (int k = 0; k < np; ++k) {
            const int32_t pos = d->rule == PR_POSITIONS ? v[k]
                                : kind == PR_SYN       ? sy_knob_of(c->id, v[k] / 65536.0)
                                                       : mapping_slot_pos(c->voice, c->id, v[k]);
            if (pos <= 0 || pos >= 65536 || n == MAXDET) /* none at the ends (they stop anyway) */
                continue;
            int j = n;
            while (j > 0 && out[j - 1] > pos)
                --j;
            if (j > 0 && out[j - 1] == pos)
                continue;
            memmove(out + j + 1, out + j, (size_t)(n - j) * sizeof(*out));
            out[j] = pos;
            ++n;
        }
        break;
    }
    return n;
}

/* the ring: a selector's state i of n (up to 16) fills (i + 1) / n of it, so its sections show;
   longer stepped ranges and continuous controls run from empty to full */
static int ring_of(const struct ctl* c) {
    const int n = states(c);
    const int32_t x = get(c);
    if (n > 1 && n <= 16)
        return (int)(((x + 1) * 254 + n) / (2 * n));
    if (n > 1)
        return (int)(x * 127 / (n - 1));
    return x >= 65536 ? 127 : (int)(x >> 9);
}

/* ---- turning ------------------------------------------------------------------------------- */
static void turn_ctl(int n, int d);
/* a turn, then its ring at once: the Twister moves its own ring on every tick, also when the
   value doesn't change (a step takes 2 or 4 ticks, a detent holds) */
static void turn(int n, int d) {
    if (g_e[n].pressed)
        g_e[n].turned = 1; /* not a tap */
    turn_ctl(n, d);
    struct ctl tmp;
    const struct ctl* c = ctl_of(n, &tmp);
    if (!c)
        return;
    const int r = ring_of(c);
    cc_out(1, n, r);
    g_e[n].ring = (int16_t)r;
}
static void turn_ctl(int n, int d) {
    struct ctl tmp;
    const struct ctl* c = ctl_of(n, &tmp);
    if (!c || !d)
        return;
    const int coarse = g_e[n].pressed;
    const int ns = states(c);
    if (ns) { /* stepped */
        int steps;
        if (c->kind == TK_CUT && ns > 16) /* the cutter's long ranges: one a tick, 8 pressed */
            steps = coarse ? 8 * d : d;
        else {
            const int big = ns > 16;
            const int tps = coarse ? 1 : big ? 2 : 4; /* ticks a step */
            if ((g_e[n].acc > 0) != (d > 0))
                g_e[n].acc = 0; /* turned back: start over */
            g_e[n].acc = (int16_t)(g_e[n].acc + d);
            steps = g_e[n].acc / tps;
            g_e[n].acc = (int16_t)(g_e[n].acc - steps * tps);
            if (coarse && big)
                steps *= 4;
        }
        if (!steps)
            return;
        int32_t x = get(c) + steps;
        x = x < 0 ? 0 : x >= ns ? ns - 1 : x;
        set(c, x);
        const struct ctl* lay = &g_inst[g_tw.inst].layout[n];
        if (lay->kind == TK_SLOT && c->kind == TK_SYN && x == 0)
            clear_route((c->id - SP_MOD1SRC) / 3); /* a slot's destination to none: the route is free */
        return;
    }
    const int32_t step = 65536 / (coarse ? g_tw.coarse : g_tw.fine);
    int32_t det[MAXDET];
    const int nd = detents(c, det);
    const int32_t rd = get(c);
    int32_t pos = g_e[n].have && at(rd, g_e[n].rd) ? g_e[n].pos : rd;
    int32_t cen = -1; /* the detent it sits on */
    for (int i = 0; i < nd && cen < 0; ++i)
        if (at(pos, det[i]))
            pos = cen = det[i];
    int32_t np = pos + d * (step > 0 ? step : 1);
    if (cen >= 0) {
        const int hold = coarse ? (g_tw.hold + 3) / 4 : g_tw.hold; /* ticks the detent holds (pressed: a quarter) */
        if ((g_e[n].acc > 0) != (d > 0))
            g_e[n].acc = 0;
        g_e[n].acc = (int16_t)(g_e[n].acc + d);
        if (g_e[n].acc < hold && g_e[n].acc > -hold) {
            if (!g_e[n].have || g_e[n].pos != cen) { /* on the detent exactly (a reading was near it) */
                set(c, cen);
                g_e[n].pos = cen;
                g_e[n].rd = get(c);
                g_e[n].have = 1;
            }
            return;
        }
        g_e[n].acc = 0;
    }
    if (nd) { /* the next detent on the way: across it, or near it */
        const int32_t snap = (int32_t)g_tw.snap * (step > 0 ? step : 1); /* how near it catches */
        int32_t next = -1;
        for (int i = 0; i < nd; ++i)
            if (d > 0 ? det[i] > pos : det[i] < pos) {
                next = det[i];
                if (d > 0)
                    break; /* ascending: the first above; below: the last */
            }
        if (next >= 0 && (d > 0 ? np >= next || next - np <= snap : np <= next || np - next <= snap)) {
            np = next;
            g_e[n].acc = 0;
        }
    }
    np = np < 0 ? 0 : np > 65536 ? 65536 : np;
    set(c, np);
    g_e[n].pos = np;
    g_e[n].rd = get(c);
    g_e[n].have = 1;
}

/* ---- pushes: a tap flips an on / off, a double tap sets the default ----------------------------- */
#define TAP_MAX (400 * 48)    /* samples: pressed no longer than this, not turned */
#define DOUBLE_GAP (350 * 48) /* the second tap this soon after the first (as the E16's) */
static int32_t voice_default(const struct ctl* c) { /* a voice's centre, -1 none */
    switch (c->id) {
    case MT_RATE: case MT_AMP: return mapping_slot_pos(c->voice, c->id, 65536);
    case MT_PITCH: case MT_VOLUME: case MT_RANDOMPITCH: return mapping_slot_pos(c->voice, c->id, 0);
    default: return -1;
    }
}
static void to_default(int n) {
    struct ctl tmp;
    const struct ctl* c = ctl_of(n, &tmp);
    const struct ctl* lay = &g_inst[g_tw.inst].layout[n];
    if (!c)
        return;
    if (lay->kind == TK_SLOT && c->kind == TK_SYN) {
        const int r = (c->id - SP_MOD1SRC) / 3;
        if (lay->voice & SLOT_AMT)
            synth_knob_set(RT(r, 2), sy_default_knob(RT(r, 2))); /* the amount to 0 */
        else
            clear_route(r); /* the destination: the route removed */
    } else if (c->kind == TK_SYN)
        synth_knob_set(c->id, sy_default_knob(c->id));
    else if (c->kind == TK_REV)
        reverb_knob_q16(c->id, reverb_knob_default_q16(c->id));
    else if (c->kind == TK_VOICE && voice_default(c) >= 0)
        mapping_slot_set(c->voice, c->id, voice_default(c));
    g_e[n].have = 0;
    g_e[n].acc = 0;
}
static void tap(int n) {
    const uint32_t t = now();
    if (g_e[n].tap_at && t - g_e[n].tap_at < TAP_MAX + DOUBLE_GAP) {
        g_e[n].tap_at = 0;
        to_default(n);
        return;
    }
    g_e[n].tap_at = t ? t : 1;
    struct ctl tmp;
    const struct ctl* c = ctl_of(n, &tmp);
    if (c && c->kind != TK_SLOT && states(c) == 2)
        set(c, !get(c));
}

/* ---- the encoders' look ----------------------------------------------------------------------- */
static void bank_changed(void) {
    for (int i = 0; i < 16; ++i) {
        const int n = g_tw.bank * 16 + i;
        g_e[n].ring = g_e[n].bright = g_e[n].ringbr = -1;
        cc_out(2, n, hue_of(g_tw.inst));
    }
    if (g_tw.blink >= 0)
        g_e[g_tw.blink].bright = -1; /* its brightness back */
    g_tw.blink = g_tw.bank * 16 + g_tw.bank;  /* the bank's number: its encoder in the top row */
    g_tw.blink_until = now() + 2 * 48000;
    cc_out(3, g_tw.blink, BLINK);
}

/* the visible bank: rings, brightness (dark without a control, brighter on a detent) */
static void refresh(void) {
    for (int i = 0; i < 16; ++i) {
        const int n = g_tw.bank * 16 + i;
        struct ctl tmp;
        const struct ctl* c = ctl_of(n, &tmp);
        int br = BR_OFF, rb = RING_OFF, ring = 0;
        if (c) {
            ring = ring_of(c);
            rb = RING_ON;
            const int ty = type_of(c->kind, c->id);
            if (c->kind == TK_SLOT)
                br = BR_MIN; /* an empty destination slot */
            else if (ty == TY_VOLUME)
                br = now() % ((VOL_ON_MS + VOL_OFF_MS) * 48) < VOL_ON_MS * 48 ? BR_HALF : BR_MIN;
            else if (ty == TY_TIME)
                br = BREATHE;
            else
                br = ty == TY_PITCH ? g_tw.pitchbr : BR_ON;
        }
        if (n == g_tw.blink)
            br = -2; /* blinking: left alone */
        if (br != -2 && br != g_e[n].bright) {
            cc_out(3, n, br);
            g_e[n].bright = (int16_t)br;
        }
        if (rb != g_e[n].ringbr) {
            cc_out(6, n, rb);
            g_e[n].ringbr = (int16_t)rb;
        }
        if (c && ring != g_e[n].ring) {
            cc_out(1, n, ring);
            g_e[n].ring = (int16_t)ring;
        }
    }
}

static void set_inst(int i) {
    g_tw.inst = ((i % NINST) + NINST) % NINST;
    memset(g_e, 0, sizeof(g_e));
    g_tw.dirty = 1;
    if (g_tw.monitor)
        printf("[twister] instrument %d %s\n", g_tw.inst, g_inst[g_tw.inst].name);
}

void twister_attach(int on) {
    g_tw.on = on;
    if (on) {
        cc_out(4, g_tw.bank, 127); /* its bank (1 after a power-up, or as saved: fw/state.c) */
        set_inst(g_tw.inst);
    }
}

void twister_midi(uint8_t st, uint8_t d1, uint8_t d2) {
    const int type = st & 0xF0, ch = (st & 15) + 1;
    ++g_tw.msgs;
    if (g_tw.monitor)
        printf("[twister %02x %3u %3u  ch %d]\n", st, d1, d2, ch);
    if (type != 0xB0 && type != 0x90 && type != 0x80)
        return;
    const int on = type != 0x80 && d2 != 0;
    if (ch == 4) {            /* system: banks, side buttons */
        if (d1 <= 3 && on) {
            g_tw.bank = d1;
            bank_changed();
        } else if (d1 == 8 && on)
            set_inst(g_tw.inst + 1);  /* left top: the next instrument */
        else if (d1 == 10 && on)
            set_inst(g_tw.inst - 1);  /* left bottom: the one before */
        else if (d1 == 11 && on)
            synth_keep();             /* right top: the synth's patch over its preset A or B */
        else if (d1 == 13 && on)
            synth_undo();             /* right bottom: that undone */
        return;
    }
    if (d1 >= NENC)
        return;
    if (ch == 1 && type == 0xB0) /* an encoder, relative: 65 a step on, 63 one back */
        turn(d1, (int)d2 - 64);
    else if (ch == 2) {          /* its switch: pressed and turned = coarse; a tap, a double tap */
        if (on && !g_e[d1].pressed) {
            g_e[d1].turned = 0;
            g_e[d1].down_at = now();
        }
        const int was = g_e[d1].pressed;
        g_e[d1].pressed = (int8_t)on;
        if (!on) {               /* released: its colour (it showed the switch's) */
            cc_out(2, d1, hue_of(g_tw.inst));
            g_e[d1].bright = -1;
            if (was && !g_e[d1].turned && now() - g_e[d1].down_at < TAP_MAX)
                tap(d1);
        }
    }
}

void twister_poll(void) {
    if (!g_tw.on)
        return;
    if (g_tw.dirty) {
        g_tw.dirty = 0;
        bank_changed();
    }
    if (g_tw.blink >= 0 && (int32_t)(now() - g_tw.blink_until) >= 0) {
        g_e[g_tw.blink].bright = -1; /* its brightness again (ends the strobe) */
        g_tw.blink = -1;
    }
    if (now() - g_tw.poll_at < 960) /* 20 ms */
        return;
    g_tw.poll_at = now();
    refresh();
}

void twister_state(int* inst, int* bank) {
    *inst = g_tw.inst;
    *bank = g_tw.bank;
}
void twister_state_set(int inst, int bank) {
    g_tw.bank = bank & 3;
    set_inst(inst);
}

void twister_console(int argc, char** argv) {
    const char* c = argc > 1 ? argv[1] : "";
    if (!strcmp(c, "mon") && argc > 2)
        g_tw.monitor = atoi(argv[2]);
    else if (!strcmp(c, "inst") && argc > 2)
        set_inst(atoi(argv[2]));
    else if (!strcmp(c, "colour") && argc > 3) { /* twister colour <instrument> <hue 1..126>: until a reboot */
        const int i = atoi(argv[2]);
        if (i >= 0 && i < NINST)
            g_hue[i] = (uint8_t)(atoi(argv[3]) & 127);
        g_tw.dirty = 1;
    } else if (!strcmp(c, "palette") && argc > 2) { /* the visible encoders: hues first .. first + 15 */
        const int first = atoi(argv[2]);
        for (int i = 0; i < 16; ++i) {
            const int n = g_tw.bank * 16 + i;
            cc_out(2, n, (first + i) & 127);
            cc_out(3, n, BR_ON);
        }
        printf("twister: bank %d encoders 1..16 = hues %d..%d (twister inst <n> puts the colours back)\n",
               g_tw.bank + 1, first, first + 15);
        return;
    } else if (!strcmp(c, "fine") && argc > 2 && atoi(argv[2]) > 0)
        g_tw.fine = atoi(argv[2]);
    else if (!strcmp(c, "detent") && argc > 2) { /* twister detent <hold ticks> [catch ticks] */
        g_tw.hold = atoi(argv[2]) > 0 ? atoi(argv[2]) : 1;
        if (argc > 3)
            g_tw.snap = atoi(argv[3]) < 0 ? 0 : atoi(argv[3]);
    } else if (!strcmp(c, "pitch") && argc > 2) { /* twister pitch <17..47>: pitch's brightness */
        const int b = atoi(argv[2]);
        g_tw.pitchbr = b < BR_OFF ? BR_OFF : b > 47 ? 47 : b;
    } else if (!strcmp(c, "coarse") && argc > 2 && atoi(argv[2]) > 0)
        g_tw.coarse = atoi(argv[2]);
    else if (!strcmp(c, "cc") && argc > 4) /* raw: twister cc <ch 1..16> <cc> <value> */
        cc_out(atoi(argv[2]), atoi(argv[3]), atoi(argv[4]));
    else if (!strcmp(c, "in") && argc > 4) { /* as if it sent: twister in <status> <d1> <d2> (hex) */
        twister_midi((uint8_t)strtoul(argv[2], 0, 16), (uint8_t)strtoul(argv[3], 0, 16), (uint8_t)strtoul(argv[4], 0, 16));
        return;
    }
    else if (*c) {
        printf("twister | mon <0|1> | inst <n> | colour <inst> <hue> | palette <first hue> | fine <ticks a whole range> |"
               " detent <hold ticks> [catch ticks] | pitch <brightness 17..47> |"
               " coarse <ticks, pressed> |"
               " cc <channel 1..16> <cc> <value> | in <status> <d1> <d2> (hex, as from it)\n");
        return;
    }
    printf("twister: %s  instrument %d %s (colour %u)  bank %d  messages in %lu  sent %lu"
           "  (a whole range in %d ticks, %d pressed)\n",
           usbh_twister_ok() ? "attached" : "not attached", g_tw.inst, g_inst[g_tw.inst].name,
           hue_of(g_tw.inst), g_tw.bank + 1, (unsigned long)g_tw.msgs, (unsigned long)g_tw.sent, g_tw.fine,
           g_tw.coarse);
    for (int i = 0; i < NINST; ++i)
        printf("  %d %s colour %u%s\n", i, g_inst[i].name, hue_of(i), i == g_tw.inst ? "  <" : "");
    printf("  types: volume blinks (%d ms half, %d ms least), time breathes, pitch at brightness %d (17 off, 47 full)\n",
           VOL_ON_MS, VOL_OFF_MS, g_tw.pitchbr);
    printf("  detents hold %d ticks (%d pressed), catch from %d ticks away\n", g_tw.hold, (g_tw.hold + 3) / 4, g_tw.snap);
}
