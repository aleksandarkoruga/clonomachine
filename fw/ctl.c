/* A controller's control and the board's value behind it: see ctl.h. Shared by fw/twister.c and
 * fw/e16.c. */
#include "ctl.h"

#include <string.h>

#include "../include/sampler_regs.h"
#include "../include/synth_params.h"
#include "e16_board.h"
#include "engine.h"
#include "esplink.h"
#include "mapping.h"
#include "midimap.h"
#include "param_rules.h"
#include "reverb.h"
#include "scales.h"
#include "slot.h"
#include "synth.h"
#include "synth_ctl.h"

/* ---- types ------------------------------------------------------------------------------------ */
/* volume (levels, sends), pitch (tuning), time (lengths, envelope times, rates, glides).
   host/twister_layout.py reads these lists. */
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

int ctl_type(int kind, int id) {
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

/* ---- the LFO pages' destination slots: the synth's eight routes by their source --------------- */
_Static_assert(SP_MOD2SRC == SP_MOD1SRC + 3 && SP_MOD8AMT == SP_MOD1SRC + 23, "the routes' parameters in a row");
int ctl_syn_int(int p) {
    const double x = sy_natural_of(p, synth_knob_get(p));
    return (int)(x + (x < 0 ? -0.5 : 0.5));
}
void ctl_syn_int_set(int p, int v) { synth_knob_set(p, sy_knob_of(p, v)); }
int ctl_syn_int_hi(int p) { return (int)(sy_natural_of(p, 65536) + 0.5); }
int ctl_slot_route(int n, int j) {
    for (int r = 0; r < 8; ++r)
        if (ctl_syn_int(RT(r, 0)) == SYS_LFO1 + n - 1 && ctl_syn_int(RT(r, 1)) != 0 && j-- == 0)
            return r;
    return -1;
}
int ctl_free_route(void) {
    for (int r = 0; r < 8; ++r)
        if (ctl_syn_int(RT(r, 0)) == 0 || ctl_syn_int(RT(r, 1)) == 0)
            return r;
    for (int r = 0; r < 8; ++r) {
        const double a = sy_natural_of(RT(r, 2), synth_knob_get(RT(r, 2)));
        if (a > -1e-4 && a < 1e-4)
            return r;
    }
    return -1;
}
void ctl_clear_route(int r) {
    ctl_syn_int_set(RT(r, 0), 0);
    ctl_syn_int_set(RT(r, 1), 0);
    synth_knob_set(RT(r, 2), sy_default_knob(RT(r, 2)));
}

const struct ctl* ctl_resolve(const struct ctl* lay, int voice, struct ctl* tmp) {
    if (lay->kind == TK_NONE)
        return 0;
    *tmp = *lay;
    if (tmp->voice == VI)
        tmp->voice = (uint8_t)voice;
    if ((tmp->kind == TK_SYN || tmp->kind == TK_SLOT) && !synth_present())
        return 0;
    if (tmp->kind == TK_CUT && !mapping_cutter_channel())
        return 0;
    if (tmp->kind == TK_SLOT) {
        const int r = ctl_slot_route(tmp->id, tmp->voice & (SLOT_AMT - 1));
        if (r >= 0) {
            tmp->id = (uint8_t)RT(r, tmp->voice & SLOT_AMT ? 2 : 1);
            tmp->kind = TK_SYN;
            tmp->voice = 0;
        } else if (tmp->voice & SLOT_AMT)
            return 0; /* an empty slot's amount */
    }
    return tmp;
}

/* ---- the cutter's CCs as the ESP reads them (esp/cutter/cutter.c; host/e16_sim.py esp_reads,
   tested against it): a state of a stepped one (25 phrase bars 1..127, 26 phrases per section
   1..8, 27 silences, 28 the sample switch, 30 the preset; the rhythm page's 31 complexity 0..6,
   32 the principles, 33 the cycle; the time page's 48 haunt distance, 49 memory 1..16 phrases;
   the two pages' switches 46, 62, on at 64 and up), else the value ------------------------------ */
int ctl_cut_states(int cc) {
    switch (cc) {
    case 25: return 127;
    case 26: return 8;
    case 28:
    case 46:
    case 62: return 2;
    case 30: return 7;
    case 31: return 7;
    case 32: return 9;
    case 33: return 15;
    case 48:
    case 49: return 16;
    default: return 128;
    }
}
int ctl_cut_reads(int cc, int v) {
    switch (cc) {
    case 25: return (v < 1 ? 1 : v) - 1;
    case 26: return v * 7 / 127;
    case 28:
    case 46:
    case 62: return v >= 64;
    case 30: return v * 7 / 128;
    case 31: return (v * 6 + 63) / 127; /* lrintf(v * 6 / 127) */
    case 32: return v * 9 / 128;
    case 33: return v * 15 / 128;
    case 48:
    case 49: return v * 15 / 127; /* 1 + v * 15 / 127 phrases */
    default: return v;
    }
}
int ctl_cut_value(int cc, int st) {
    for (int v = 0; v < 128; ++v)
        if (ctl_cut_reads(cc, v) == st)
            return v;
    return 127;
}
int ctl_cut_cc(int cc) { return esplink_cutter_cc_def(cc); }

/* ---- values ------------------------------------------------------------------------------------ */
static int syn_lo(int p) { return (int)(sy_natural_of(p, 0) + (sy_natural_of(p, 0) < 0 ? -0.5 : 0.5)); }

/* an LFO's mode: its choices follow its shape (a generator has its own) */
static int lfo_mode(int p) { return p >= SP_LFO1MODE && p <= SP_LFO4MODE && (p - SP_LFO1MODE) % 7 == 0; }

int ctl_states(const struct ctl* c) {
    switch (c->kind) {
    case TK_SYN:
        if (!sy_param_is_int(c->id))
            return 0;
        if (lfo_mode(c->id))
            return synth_lfo_mode_states((c->id - SP_LFO1MODE) / 7);
        {
            const double hi = sy_natural_of(c->id, 65536);
            return (int)(hi + (hi < 0 ? -0.5 : 0.5)) - syn_lo(c->id) + 1;
        }
    case TK_SLOT: return ctl_syn_int_hi(SP_MOD1DST) + 1; /* an empty slot: the destinations, none first */
    case TK_VOICE: return mapping_slot_states(c->id);
    case TK_REV: return reverb_knob_states(c->id);
    case TK_CUT: return ctl_cut_states(c->id);
    default: return 0;
    }
}

/* the synth's wavetables: the catalogue's length (file number = bank * 128 + table; the built-ins:
   one bank of theirs), its banks, and bank b's tables (a bank past the end plays the last one) */
static int table_banks(void) { return (synth_table_count() + 127) / 128; }
static int bank_tables(int b) {
    const int n = synth_table_count(), nb = table_banks();
    b = b < 0 ? 0 : b >= nb ? nb - 1 : b;
    return n - b * 128 > 128 ? 128 : n - b * 128;
}

int ctl_steps(const struct ctl* c) {
    const int n = ctl_states(c);
    int k = 0;
    if (c->kind == TK_VOICE && (c->id == MT_BANK || c->id == MT_BUFNUM))
        k = c->id == MT_BANK ? e16b_bank_count(c->voice) : e16b_sample_count(c->voice);
    else if (c->kind == TK_SYN)
        switch (c->id) {
        case SP_SCALE: k = scales_count(); break;
        case SP_TUNING: k = tunings_count(); break;
        case SP_A_BANK: case SP_B_BANK: k = synth_table_count() ? table_banks() : 0; break;
        case SP_A_TABLE: case SP_B_TABLE:
            k = synth_table_count() ? bank_tables(ctl_syn_int(c->id == SP_A_TABLE ? SP_A_BANK : SP_B_BANK)) : 0;
            break;
        default: break;
        }
    return k > 0 && k < n ? k : n;
}

int32_t ctl_get(const struct ctl* c) {
    switch (c->kind) {
    case TK_SYN:
        if (sy_param_is_int(c->id)) {
            const double x = sy_natural_of(c->id, synth_knob_get(c->id));
            const int32_t st = (int32_t)(x + (x < 0 ? -0.5 : 0.5)) - syn_lo(c->id);
            return lfo_mode(c->id) && st >= ctl_states(c) ? ctl_states(c) - 1 : st; /* a classic shape: 3.. reads free */
        }
        return synth_knob_get(c->id);
    case TK_VOICE: return mapping_slot_get(c->voice, c->id);
    case TK_REV: {
        const int n = reverb_knob_states(c->id);
        const int32_t q = reverb_knob_q16_value(c->id);
        return n ? (int32_t)(((int64_t)q * (n - 1) + 32768) >> 16) : q;
    }
    case TK_CUT: return ctl_cut_reads(c->id, ctl_cut_cc(c->id));
    default: return 0; /* an empty slot: none */
    }
}

void ctl_set(const struct ctl* c, int32_t x) {
    switch (c->kind) {
    case TK_SYN:
        if (sy_param_is_int(c->id))
            synth_knob_set(c->id, sy_knob_of(c->id, syn_lo(c->id) + x));
        else
            synth_knob_set(c->id, x);
        break;
    case TK_VOICE: mapping_slot_set(c->voice, c->id, x); break;
    case TK_REV: {
        const int n = reverb_knob_states(c->id);
        reverb_knob_q16(c->id, n ? (int32_t)(x * 65536 / (n - 1)) : x);
        break;
    }
    case TK_CUT: {
        const int ch = mapping_cutter_channel();
        if (ch)
            esplink_forward_midi((uint8_t)(0xB0 | (ch - 1)), c->id, (uint8_t)ctl_cut_value(c->id, (int)x));
        break;
    }
    case TK_SLOT: { /* an empty slot turned up: a route from its LFO to that destination */
        const int r = x > 0 ? ctl_free_route() : -1;
        if (r >= 0) {
            ctl_syn_int_set(RT(r, 2), 0);
            ctl_syn_int_set(RT(r, 0), SYS_LFO1 + c->id - 1);
            ctl_syn_int_set(RT(r, 1), (int)x);
        }
        break;
    }
    default: break;
    }
}

/* a continuous control's detents (fw/param_rules.h) as positions inside the range, ascending */
int ctl_detents(const struct ctl* c, int32_t* out) {
    const int kind = c->kind == TK_SYN ? PR_SYN : c->kind == TK_VOICE ? PR_VOICE : c->kind == TK_REV ? PR_REV : -1;
    if (kind < 0 || ctl_states(c))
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
            if (pos <= 0 || pos >= 65536 || n == CTL_MAXDET) /* none at the ends (they stop anyway) */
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

static int32_t voice_default(const struct ctl* c) { /* a voice's centre, -1 none */
    switch (c->id) {
    case MT_RATE: case MT_AMP: return mapping_slot_pos(c->voice, c->id, 65536);
    case MT_PITCH: case MT_VOLUME: case MT_RANDOMPITCH: return mapping_slot_pos(c->voice, c->id, 0);
    default: return -1;
    }
}

int ctl_default(const struct ctl* lay, const struct ctl* c) {
    if (!c)
        return 0;
    if (lay->kind == TK_SLOT && c->kind == TK_SYN) {
        const int r = (c->id - SP_MOD1SRC) / 3;
        if (lay->voice & SLOT_AMT)
            synth_knob_set(RT(r, 2), sy_default_knob(RT(r, 2))); /* the amount to 0 */
        else
            ctl_clear_route(r); /* the destination: the route removed */
    } else if (c->kind == TK_SYN)
        synth_knob_set(c->id, sy_default_knob(c->id));
    else if (c->kind == TK_REV)
        reverb_knob_q16(c->id, reverb_knob_default_q16(c->id));
    else if (c->kind == TK_VOICE && voice_default(c) >= 0)
        mapping_slot_set(c->voice, c->id, voice_default(c));
    else if (c->kind == TK_CUT && (c->id >= 31 || c->id == 25 || c->id == 26)) /* the rhythm and time
                                    pages at rest, their switches on; the phrase as the ESP starts it */
        ctl_set(c, ctl_cut_reads(c->id, esplink_cutter_default(c->id)));
    else
        return 0;
    return 1;
}
