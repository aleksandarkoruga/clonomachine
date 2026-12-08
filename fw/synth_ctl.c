/* The wavetable synth's control, see synth_ctl.h. Register map: rtl/synth_top.v (mixer),
 * rtl/synth_osc.v (oscillators, sub, noise), rtl/synth_filt.v (filter slots). */
#include "synth_ctl.h"

#include <string.h>

#include "../esp/gen/gen.h"
#include "../include/sampler_events.h"
#include "dmath.h"
#include "scales.h"

/* ---- parameters ------------------------------------------------------------------------- */
struct pdef {
    const char* name;
    uint8_t kind, mod;
    float lo, hi, def;
};
#define SY_DEF(id, name, kind, lo, hi, def, mod) {#name, kind, mod, (float)(lo), (float)(hi), (float)(def)},
static const struct pdef P[SP_NUM] = {SYNTH_PARAMS(SY_DEF)};
#undef SY_DEF
#define SYS_NAME(id, name) #name,
static const char* const g_src_names[SYS_NUM] = {SYNTH_SOURCES(SYS_NAME)};
#undef SYS_NAME

#define OSTRIDE (SP_B_ON - SP_A_ON)
#define ONE24 (1 << 24)
#define TRIM 49152 /* voice gain at full volume, Q16: the synth's level beside the samples */

static int name_eq(const char* a, const char* b) {
    for (; *a && *b; ++a, ++b)
        if ((*a | 32) != (*b | 32))
            return 0;
    return *a == *b;
}
int sy_param_of(const char* name) {
    for (int p = 0; p < SP_NUM; ++p)
        if (name_eq(name, P[p].name))
            return p;
    return -1;
}
const char* sy_param_name(int p) { return (p >= 0 && p < SP_NUM) ? P[p].name : "?"; }
const char* sy_source_name(int src) { return (src >= 0 && src < SYS_NUM) ? g_src_names[src] : "?"; }

/* ---- math ------------------------------------------------------------------------------- */
static uint32_t g_exp2[257];  /* 2^(i/256), Q30 */
static int32_t g_sinq[257];   /* sin(i/256 pi/2), Q16 */
static int32_t g_gtab[257];   /* g = tan(pi fc / fs2) at fc = 20 Hz 2^(i/16 - 4), Q24 (clamped at 0.45 fs2) */
#define GTAB_OCT0 4

static double d_sin(double x) { /* |x| <= ~2 */
    double t = x, s = x;
    for (int i = 1; i < 14; ++i) {
        t *= -x * x / ((2 * i) * (2 * i + 1));
        s += t;
    }
    return s;
}
static double d_cos(double x) {
    double t = 1, s = 1;
    for (int i = 1; i < 14; ++i) {
        t *= -x * x / ((2 * i - 1) * (2 * i));
        s += t;
    }
    return s;
}
static double nat_of(int p, double k) {
    const double lo = P[p].lo, hi = P[p].hi;
    switch (P[p].kind) {
    case SK_EXP: return lo * d_exp(d_log(hi / lo) * k);
    case SK_CUBE: return lo + (hi - lo) * k * k * k;
    default: return lo + (hi - lo) * k;
    }
}
static int32_t clampi(int32_t x, int32_t lo, int32_t hi) { return x < lo ? lo : x > hi ? hi : x; }
static int32_t mul16(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 16); }

/* 2^x for x Q16 (-16 .. 15), result Q16 */
static uint32_t exp2_q16(int32_t x) {
    const int32_t ip = x >> 16;
    const uint32_t fr = (uint32_t)x & 0xFFFF, i = fr >> 8, f = fr & 255;
    const uint32_t e = g_exp2[i] + (uint32_t)(((uint64_t)(g_exp2[i + 1] - g_exp2[i]) * f) >> 8); /* Q30 */
    const int sh = 14 - ip;                                                                     /* Q30 -> Q16 */
    if (sh >= 32) return 0;
    if (sh <= -2) return 0xFFFFFFFFu;
    return sh >= 0 ? e >> sh : e << -sh;
}
/* phase increment per sub-sample for a pitch in semitones Q16 (69 = 440 Hz) */
static uint32_t pitch_inc(const struct sy_state* s, int32_t semis) {
    const int32_t oct = (int32_t)(((int64_t)semis - (69 << 16)) / 12);
    const int32_t ip = oct >> 16;
    const uint32_t fr = (uint32_t)oct & 0xFFFF, i = fr >> 8, f = fr & 255;
    const uint32_t e = g_exp2[i] + (uint32_t)(((uint64_t)(g_exp2[i + 1] - g_exp2[i]) * f) >> 8);
    uint64_t inc = ((uint64_t)s->inc_a4 * e) >> 30;
    if (ip >= 0) inc <<= ip; else inc >>= -ip;
    return inc > 0x7FFFFFFFu ? 0x7FFFFFFFu : (uint32_t)inc;
}
static int32_t sinq(int32_t x) { /* sin(x pi/2), x Q16 in 0..1 */
    x = clampi(x, 0, 65536);
    const int i = x >> 8, f = x & 255;
    return g_sinq[i] + (((g_sinq[i + (i < 256)] - g_sinq[i]) * f) >> 8);
}
static int32_t gtab(int32_t oct_q16) { /* oct: octaves above 20 Hz */
    int32_t x = (oct_q16 + (GTAB_OCT0 << 16)) * 16; /* index Q16 */
    x = clampi(x, 0, 256 << 16);
    const int i = x >> 16, f = (x >> 8) & 255;
    if (i >= 256) return g_gtab[256];
    return g_gtab[i] + (int32_t)(((int64_t)(g_gtab[i + 1] - g_gtab[i]) * f) >> 8);
}
static uint32_t rnd32(struct sy_state* s) {
    uint32_t r = s->rng;
    r ^= r << 13, r ^= r >> 17, r ^= r << 5;
    return s->rng = r;
}

/* ---- registers ---------------------------------------------------------------------------- */
#define A_OSC(o, r) ((uint32_t)(((o) << 5) | (r)))
#define A_VOI(v, r) ((uint32_t)(0x100 | ((v) << 4) | (r)))
#define A_FIN(t, l, r) ((uint32_t)((1 << 11) | ((t) << 7) | ((l) << 5) | (r)))
#define A_FCON(r) ((uint32_t)((1 << 11) | (1 << 9) | ((r) - 32)))
#define A_FPROG(t) ((uint32_t)((1 << 11) | (2 << 9) | (t)))
#define A_W(v, t) ((uint32_t)((2 << 11) | ((v) * 4 + (t))))
#define A_AMP(v) ((uint32_t)((2 << 11) | 16 | (v)))
#define POS_SLEW 65536   /* frames per tick, Q16 */
#define LIVE_ENV 22938   /* the live attack / length range on the envelope knobs: +-0.35 */
#define POLY_GAIN 37837  /* 1/sqrt(SY_VOICES), Q16 */
#define VAC_DARK (-6 * 65536) /* the vactrol's darkest: 6 octaves under 20 Hz */

static void W(struct sy_state* s, uint32_t a, uint32_t d) {
    a &= 8191;
    if ((s->valid[a >> 3] >> (a & 7)) & 1 && s->shadow[a] == d)
        return;
    s->shadow[a] = d;
    s->valid[a >> 3] |= (uint8_t)(1 << (a & 7));
    ++s->writes;
    s->wr(a, d);
}

/* ---- parameter values ----------------------------------------------------------------------- */
static int ival(const struct sy_state* s, int p) { /* an SK_INT parameter */
    const int lo = (int)P[p].lo, hi = (int)P[p].hi;
    return lo + (int)(((int64_t)s->knob[p] * (hi - lo) + 32768) >> 16);
}
static int32_t lin_q16(int p, int32_t k) { /* an SK_LIN parameter at knob k, natural Q16 */
    const int32_t lo = (int32_t)(P[p].lo * 65536.0f), span = (int32_t)((P[p].hi - P[p].lo) * 65536.0f);
    return lo + (int32_t)(((int64_t)span * k) >> 16);
}

static void env_derive(struct sy_state* s, int e) {
    const double dt = (double)SY_TICK * 65536.0 / s->fs_q16;
    const int b = SP_ENV1A + 5 * e;
    /* the live controls move the attack and the decay + release on the knob (+-0.35: the
       default attack 0.5 ms reaches ~0.6 s, a 0.2 s release ~2 s) */
    const int32_t la = mul16(lin_q16(SP_LIVEATTACK, s->knob[SP_LIVEATTACK]), LIVE_ENV),
                  ll = mul16(lin_q16(SP_LIVELENGTH, s->knob[SP_LIVELENGTH]), LIVE_ENV);
    const double a = nat_of(b, clampi(s->knob[b] + la, 0, 65536) / 65536.0), h = nat_of(b + 1, s->knob[b + 1] / 65536.0),
                 d = nat_of(b + 2, clampi(s->knob[b + 2] + ll, 0, 65536) / 65536.0),
                 su = nat_of(b + 3, s->knob[b + 3] / 65536.0),
                 r = nat_of(b + 4, clampi(s->knob[b + 4] + ll, 0, 65536) / 65536.0);
    struct sy_envp* E = &s->envp[e];
    E->atk_step = a > dt ? (int32_t)(dt / a * ONE24) : ONE24;
    if (E->atk_step < 1) E->atk_step = 1;
    E->hold = (uint32_t)(h / dt);
    E->dec_ticks = (uint32_t)(d / dt);
    E->dec_k = d > 0 ? (int32_t)(d_exp(-6.9 * dt / d) * 1073741824.0) : 0;
    E->sus = (int32_t)(su * ONE24);
    E->rel_ticks = (uint32_t)(r / dt);
    E->rel_k = r > 0 ? (int32_t)(d_exp(-6.9 * dt / r) * 1073741824.0) : 0;
}
static void lfo_derive(struct sy_state* s, int l) {
    const int b = SP_LFO1SHAPE + 7 * l;
    double rate = nat_of(b + 1, s->knob[b + 1] / 65536.0);
    s->lfo_sync[l] = 127;
    if (ival(s, b + 2)) { /* synced: cycles per beat, the nearest power of two */
        const int e = (int)(d_log(rate) / 0.69314718 + (rate >= 1 ? 0.5 : -0.5));
        s->lfo_sync[l] = (int8_t)e;
        rate = 1;
        for (int i = 0; i < (e < 0 ? -e : e); ++i)
            rate = e < 0 ? rate * 0.5 : rate * 2;
        rate *= s->bpm_milli / 60000.0;
    }
    s->lfo_inc[l] = (uint32_t)(rate * SY_TICK * 65536.0 / s->fs_q16 * 4294967296.0);
    const double dt = (double)SY_TICK * 65536.0 / s->fs_q16;
    s->lfo_rise[l] = (uint32_t)(nat_of(b + 4, s->knob[b + 4] / 65536.0) / dt);
    s->lfo_delay[l] = (uint32_t)(nat_of(b + 5, s->knob[b + 5] / 65536.0) / dt);
}
/* the LFO's generator from its knobs: a new type, mode or seed starts its stream again (a new
   epoch); the character goes to the ESP as it moves */
static void gen_config(struct sy_state* s, int l) {
    const int b = SP_LFO1SHAPE + 7 * l;
    struct sy_gen* G = &s->gen[l];
    const int32_t shape = lin_q16(b, s->knob[b]); /* natural, Q16 */
    const int type = shape >= SY_GEN_SHAPE * 65536 - 32768 ? clampi((shape + 32768) >> 16, SY_GEN_SHAPE, SY_GEN_SHAPE + GEN_NUM - 1) - SY_GEN_SHAPE : -1;
    const int mode = type >= 0 ? clampi(ival(s, b + 3), 0, gen_nmodes(type) - 1) : 0;
    const uint32_t seed = (uint32_t)s->knob[b + 6] + 1;
    if (type != G->type || (type >= 0 && (mode != G->mode || seed != G->seed))) {
        G->type = (int8_t)type, G->mode = (uint8_t)mode, G->seed = seed;
        G->epoch = (uint8_t)((G->epoch + 1) & 63);
        G->steps = 0, G->have_nxt = 0;
        G->flags |= SYG_CONF;
        G->tn = 0, G->tpos = 0, ++G->tver; /* a new stream: its own trace */
    }
    const int32_t ch = lin_q16(SP_LFO1BOUNCE + l, s->knob[SP_LFO1BOUNCE + l]);
    if (ch != G->character) {
        G->character = ch;
        G->flags |= SYG_CHAR;
    }
}
/* the trace: a step's value (new: a place of its own; else the newest place, a late value) */
static void gen_trace(struct sy_gen* G, int fresh) {
    const uint8_t v = (uint8_t)((clampi(G->cur, 0, 65536) * 126 + 32768) >> 16);
    if (fresh || !G->tn) {
        G->trace[G->tpos] = v;
        G->tpos = (uint8_t)((G->tpos + 1) % SY_GEN_TRACE);
        G->tn = (uint8_t)(G->tn < SY_GEN_TRACE ? G->tn + 1 : SY_GEN_TRACE);
    } else
        G->trace[(G->tpos + SY_GEN_TRACE - 1) % SY_GEN_TRACE] = v;
    ++G->tver;
}
/* a step: the next value becomes the one now (if it came; else the value holds till it does) */
static void gen_advance(struct sy_state* s, int l) {
    struct sy_gen* G = &s->gen[l];
    ++G->steps;
    if (G->have_nxt)
        G->cur = G->nxt, G->have_nxt = 0;
    G->flags |= SYG_STEP;
    gen_trace(G, 1);
}
static int gen_on_grid(const struct sy_state* s, int l) { /* synced, a step at least a 32nd */
    return s->lfo_sync[l] <= 3 && s->lfo_sync[l] >= -12;
}
static int classic_mode(const struct sy_state* s, int l) { /* per note / one cycle / free */
    const int m = ival(s, SP_LFO1SHAPE + 7 * l + 3);
    return m > 2 ? 2 : m;
}

static void porta_derive(struct sy_state* s) {
    const double t = nat_of(SP_PORTA, s->knob[SP_PORTA] / 65536.0), dt = (double)SY_TICK * 65536.0 / s->fs_q16;
    s->porta_k = t > 0.0005 ? (int32_t)(d_exp(-4.6 * dt / t) * 1073741824.0) : 0;
}

/* ---- harmLead: offset mode's notes to the nearest tones of the chord ------------------------ */
#define HARM_SNAP_TICKS 3 /* ~4 ms: a note this young came with the trig, it takes the new chord */
#define LEAD_NONE INT16_MIN
static int lead_on(const struct sy_state* s) { return ival(s, SP_HARMONY) == 2 && ival(s, SP_HARMLEAD); }
static int imod(int a, int n) { return n > 0 ? ((a % n) + n) % n : 0; }
static int32_t iabs32(int32_t a) { return a < 0 ? -a : a; }
/* an interval in tempered semitones: 1 a fifth (or compound), 2 a unison or octave, 0 neither */
static int perfect_q16(int32_t a, int32_t b) {
    const int d = (int)((iabs32(a - b) + 32768) >> 16) % 12;
    return d == 7 ? 1 : d == 0 ? 2 : 0;
}

struct lead_note {
    struct sy_voice* v;
    int32_t d8, pin;  /* where the played note sits: degrees Q8, its pitch Q16 */
    int nc, c[6];     /* the chord's tones just below and above it (degrees) */
    int32_t cp[6];    /* their pitches */
    int prev, has_prev;
    int32_t pp;       /* the degree it had in the chord before, its pitch */
};

/* The notes to place (newvi's and those of its chord, the young ones; all: every held note, a new
   chord or the notes' inputs changed) take the chord's tones nearest to them. Every combination
   is priced: the motion from the played note (8 a degree; semitones break ties), from the
   note's last degree (2 a degree: a held tone stays), two notes on one degree 100, crossed 24,
   a tone of the chord missing 12 (24 over a bass), a parallel fifth or octave from the notes' last degrees 48
   (contrary 16), a held note's degree 40, at or below the bass 60; the cheapest wins (3 notes of
   3 or 4 tones each: 27..64 tries; with a bass, up to 6 each: 216). The bass: the lowest of two or
   more sounding notes takes the chord's bass (s->harm_bass) when there's one. */
static void lead_solve(struct sy_state* s, int newvi, int all) {
    if (!lead_on(s))
        return;
    const int sc = ival(s, SP_SCALE), tu = ival(s, SP_TUNING), root = ival(s, SP_ROOT);
    const int sn = scale_size(sc), off = ival(s, SP_NOTEOFFSET), map = ival(s, SP_SCALEMAP);
    if (sn < 1)
        return;
    int pcs[3], np = 0; /* the chord: the root (the offset's degree) and every other degree */
    for (int k = 0; k < 3; ++k) {
        const int pc = imod(s->harm_ofs + 2 * k, sn);
        int dup = 0;
        for (int j = 0; j < np; ++j)
            dup |= pcs[j] == pc;
        if (!dup)
            pcs[np++] = pc;
    }
    /* the bass: the lowest sounding MIDI note of two or more takes it (when it's one to place) */
    int bass_vi = -1, sounding = 0;
    int32_t low = INT32_MAX;
    if (s->harm_bass >= 0)
        for (int i = 0; i < SY_VOICES; ++i) {
            const struct sy_voice* v = &s->v[i];
            if (v->degree || !(i == newvi || (v->active && v->gate)))
                continue;
            const int note = v->note + off;
            const int32_t d8 = map ? (note - 60) * 256 : scale_degree_q16(sc, tu, root, note << 16) >> 8;
            ++sounding;
            if (d8 < low)
                low = d8, bass_vi = i;
        }
    if (sounding < 2)
        bass_vi = -1;
    struct lead_note in[SY_VOICES];
    int n = 0, held[SY_VOICES], nh = 0;
    for (int i = 0; i < SY_VOICES; ++i) {
        struct sy_voice* v = &s->v[i];
        if (v->degree)
            continue;
        const int sounding = v->active && v->gate;
        if (i != newvi && !(sounding && (all || v->age <= HARM_SNAP_TICKS))) {
            if (sounding && v->lead_ok)
                held[nh++] = v->lead;
            continue;
        }
        struct lead_note* x = &in[n++];
        x->v = v;
        const int note = v->note + off;
        if (map) {
            x->d8 = (note - 60) * 256;
            x->pin = scale_pitch_q16(sc, tu, root, note - 60);
        } else {
            x->pin = note << 16;
            x->d8 = scale_degree_q16(sc, tu, root, x->pin) >> 8;
        }
        if (i != newvi && all && v->age > HARM_SNAP_TICKS && v->lead_ok)
            x->prev = v->lead, x->has_prev = 1; /* held from the chord before */
        else
            x->prev = v->lead_prev, x->has_prev = v->prev_ok;
        x->pp = x->has_prev ? scale_pitch_q16(sc, tu, root, x->prev) : 0;
        /* the tones just below and above it, those more than 2 degrees further than the nearest
           left out (never the cheapest; fewer tries at 45 MHz) */
        const int fl = x->d8 >> 8; /* the degree at or below */
        int cand[6], nc = 0;
        int32_t near = INT32_MAX;
        int bpc = i == bass_vi ? imod(s->harm_bass, sn) : -1; /* the bass note: only its degree */
        for (int k = 0; k < np; ++k)
            bpc = bpc >= 0 && pcs[k] == bpc ? -2 - bpc : bpc; /* -2 - pc: the bass is a tone of the chord */
        bpc = bpc <= -2 ? -2 - bpc : -1;
        for (int k = 0; k < np; ++k) {
            if (bpc >= 0 && pcs[k] != bpc)
                continue;
            for (int o = 0; o < 2; ++o) {
                const int t = fl - imod(fl - pcs[k], sn) + o * sn;
                const int32_t d = iabs32(t * 256 - x->d8);
                cand[nc++] = t;
                if (d < near)
                    near = d;
            }
        }
        x->nc = 0;
        const int32_t reach = (bass_vi >= 0 && i != bass_vi ? sn : 2) * 256; /* over a bass: up to an octave, above it */
        for (int k = 0; k < nc; ++k)
            if (iabs32(cand[k] * 256 - x->d8) <= near + reach) {
                x->c[x->nc] = cand[k];
                x->cp[x->nc++] = scale_pitch_q16(sc, tu, root, cand[k]);
            }
    }
    if (!n)
        return;
    int bi = -1; /* the bass voice among them */
    for (int i = 0; i < n; ++i)
        if (bass_vi >= 0 && in[i].v == &s->v[bass_vi])
            bi = i;
    int idx[SY_VOICES] = {0}, best[SY_VOICES] = {0};
    int32_t bc = INT32_MAX;
    for (;;) {
        int32_t c = 0;
        int seen = 0, tones = 0;
        for (int i = 0; i < n; ++i) {
            const struct lead_note* x = &in[i];
            const int t = x->c[idx[i]];
            c += 8 * iabs32(t * 256 - x->d8) + (iabs32(x->cp[idx[i]] - x->pin) >> 10);
            if (x->has_prev)
                c += 512 * iabs32(t - x->prev);
            if (bi >= 0 && i != bi && t <= in[bi].c[idx[bi]])
                c += 60 * 256; /* at or below the bass */
            for (int h = 0; h < nh; ++h)
                if (held[h] == t)
                    c += 40 * 256;
            for (int j = 0; j < i; ++j) {
                const struct lead_note* y = &in[j];
                const int u = y->c[idx[j]];
                if (u == t)
                    c += 100 * 256;
                if ((x->d8 < y->d8 && t > u) || (x->d8 > y->d8 && t < u))
                    c += 24 * 256;
                if (x->has_prev && y->has_prev && t != x->prev && u != y->prev) {
                    const int pf = perfect_q16(x->pp, y->pp);
                    if (pf && pf == perfect_q16(x->cp[idx[i]], y->cp[idx[j]]))
                        c += ((t > x->prev) == (u > y->prev) ? 48 : 16) * 256;
                }
            }
            for (int k = 0; k < np; ++k)
                if (pcs[k] == imod(t, sn) && !(seen >> k & 1))
                    seen |= 1 << k, ++tones;
        }
        c += ((n < np ? n : np) - tones) * (bi >= 0 ? 24 : 12) * 256; /* with a bass: the chord complete over it */
        if (c < bc) {
            bc = c;
            memcpy(best, idx, sizeof(best));
        }
        int i = 0;
        while (i < n && ++idx[i] == in[i].nc)
            idx[i++] = 0;
        if (i == n)
            break;
    }
    for (int i = 0; i < n; ++i) {
        struct sy_voice* v = in[i].v;
        v->lead = in[i].c[best[i]];
        v->lead_ok = 1;
        s->lead_last[v->note & 127] = (int16_t)v->lead;
    }
}

/* the pitch a voice's note stands for (semitones Q16): MIDI as is, or through the scale; the
   harmony offset on MIDI notes in degrees: with scaleMap added to the degree, without it the
   MIDI note moved by that many degrees of the scale (diatonic: a line in the key stays in it,
   a note between degrees stays between the moved ones) */
static int32_t note_pitch(const struct sy_state* s, const struct sy_voice* v) {
    const int off = ival(s, SP_NOTEOFFSET);
    const int sc = ival(s, SP_SCALE), tu = ival(s, SP_TUNING), root = ival(s, SP_ROOT);
    if (v->degree)
        return scale_pitch_q16(sc, tu, root, v->note - 64 + off);
    if (v->lead_ok && lead_on(s))
        return scale_pitch_q16(sc, tu, root, v->lead + ival(s, SP_HARMOCTAVE) * scale_size(sc));
    const int n = v->note + off;
    if (ival(s, SP_SCALEMAP))
        return scale_pitch_q16(sc, tu, root, n - 60 + s->harm_ofs);
    if (s->harm_ofs)
        return scale_shift_q16(sc, tu, root, n << 16, s->harm_ofs);
    return n << 16;
}

static void env_on(struct sy_env* e) { e->st = 1, e->t = 0; }
static void env_off(struct sy_env* e) {
    if (e->st) e->st = 5, e->t = 0;
}

static void retarget(struct sy_state* s, int retrig) {
    lead_solve(s, -1, 1);
    for (int i = 0; i < SY_VOICES; ++i) {
        struct sy_voice* v = &s->v[i];
        if (!v->active || !v->gate)
            continue;
        v->target = note_pitch(s, v);
        if (!s->porta_k)
            v->pitch = v->target;
        if (retrig)
            for (int e = 0; e < 3; ++e)
                env_on(&v->env[e]);
    }
}

static void slot_models(struct sy_state* s);

static void param_changed(struct sy_state* s, int p) {
    if (p >= SP_ENV1A && p <= SP_ENV3R)
        env_derive(s, (p - SP_ENV1A) / 5);
    else if (p == SP_LIVEATTACK || p == SP_LIVELENGTH)
        for (int e = 0; e < 3; ++e)
            env_derive(s, e);
    else if (p >= SP_LFO1SHAPE && p <= SP_LFO4PHASE) {
        lfo_derive(s, (p - SP_LFO1SHAPE) / 7);
        gen_config(s, (p - SP_LFO1SHAPE) / 7);
    } else if (p >= SP_LFO1BOUNCE && p <= SP_LFO4BOUNCE)
        gen_config(s, p - SP_LFO1BOUNCE);
    else if (p == SP_PORTA)
        porta_derive(s);
    else if (p == SP_SCALE || p == SP_TUNING || p == SP_ROOT || p == SP_SCALEMAP || p == SP_HARMONY || p == SP_HARMLEAD ||
             p == SP_HARMOCTAVE)
        retarget(s, 0);
    else if (p == SP_NOTEOFFSET)
        retarget(s, ival(s, SP_ARPRETRIG));
    else if (p >= SP_SLOT1 && p <= SP_SLOT4TYPE) /* the models, and the types (the LPG's programs) */
        slot_models(s);
    else if ((p == SP_A_TABLE || p == SP_B_TABLE) && s->ntab) /* all resident: by index */
        s->osc_tab[p == SP_B_TABLE] = &s->tab[clampi(ival(s, p), 0, s->ntab - 1)];
}

void sy_set_knob(struct sy_state* s, int p, int32_t k) {
    if (p < 0 || p >= SP_NUM)
        return;
    k = clampi(k, 0, 65536);
    const int changed_int = P[p].kind == SK_INT ? 1 : 0;
    const int before = changed_int ? ival(s, p) : 0;
    s->knob[p] = k;
    if (p == SP_NOTEOFFSET && ival(s, p) == before)
        return; /* the same step: no retrigger */
    param_changed(s, p);
}
void sy_set_cc(struct sy_state* s, int p, int v) { sy_set_knob(s, p, (v & 127) * 65536 / 127); }

/* natural units -> the knob (Q16, 0..65536); integers land exactly on their step */
int32_t sy_knob_of(int p, double x) {
    if (p < 0 || p >= SP_NUM)
        return 0;
    const double lo = P[p].lo, hi = P[p].hi;
    double k;
    switch (P[p].kind) {
    case SK_EXP: k = x <= lo ? 0 : d_log(x / lo) / d_log(hi / lo); break;
    case SK_CUBE: {
        const double y = (x - lo) / (hi - lo);
        k = y <= 0 ? 0 : d_exp(d_log(y) / 3);
        break;
    }
    default: k = (x - lo) / (hi - lo); break;
    }
    if (k < 0) k = 0;
    if (k > 1) k = 1;
    if (P[p].kind == SK_INT) {
        const double steps = hi - lo;
        const int st = (int)(k * steps + 0.5);
        return (int32_t)((st * 65536.0) / steps + 0.5);
    }
    return (int32_t)(k * 65536.0 + 0.5);
}
double sy_natural_of(int p, int32_t knob) {
    if (p < 0 || p >= SP_NUM)
        return 0;
    if (P[p].kind == SK_INT)
        return (int)P[p].lo + (int)(((int64_t)knob * (int)(P[p].hi - P[p].lo) + 32768) >> 16);
    return nat_of(p, knob / 65536.0);
}
int32_t sy_default_knob(int p) { return sy_knob_of(p, P[p].def); }
int sy_param_is_int(int p) { return p >= 0 && p < SP_NUM && P[p].kind == SK_INT; }

void sy_set_natural(struct sy_state* s, int p, int32_t xq) {
    if (p < 0 || p >= SP_NUM)
        return;
    sy_set_knob(s, p, sy_knob_of(p, xq / 65536.0));
}
int32_t sy_natural_q16(const struct sy_state* s, int p) {
    if (P[p].kind == SK_INT)
        return ival(s, p) << 16;
    return (int32_t)(nat_of(p, s->knob[p] / 65536.0) * 65536.0);
}

void sy_set_bpm(struct sy_state* s, uint32_t bpm_milli) {
    s->bpm_milli = bpm_milli ? bpm_milli : 120000;
    for (int l = 0; l < 4; ++l)
        lfo_derive(s, l);
}

/* ---- filter slots ------------------------------------------------------------------------- */
static void lane_reset(struct sy_state* s, int lane) {
    uint8_t reg[32];
    int32_t val[32];
    for (int t = 0; t < 4; ++t) {
        const int n = sy_filt_state_regs(s->slot_model[t], reg, val);
        for (int i = 0; i < n; ++i) {
            const uint32_t a = A_FIN(t, lane, reg[i]);
            s->valid[a >> 3] &= (uint8_t)~(1 << (a & 7)); /* states move: always write */
            W(s, a, (uint32_t)val[i]);
        }
        for (int i = 0; i < 4; ++i)
            s->v[lane].fkey[t][i] = -1;
        s->v[lane].vac[t] = VAC_DARK;
    }
}
static void slot_models(struct sy_state* s) {
    for (int t = 0; t < 4; ++t) {
        const int m = ival(s, SP_SLOT1 + t), prog = sy_filt_start(m, ival(s, SP_SLOT1TYPE + t));
        if (prog != s->slot_prog[t]) { /* the low-pass gate's two programs share their registers */
            s->slot_prog[t] = prog;
            W(s, A_FPROG(t), (uint32_t)prog);
        }
        if (m == s->slot_model[t])
            continue;
        s->slot_model[t] = m;
        for (int l = 0; l < SY_VOICES; ++l) /* the other program's registers mean other things */
            lane_reset(s, l);
    }
}

/* The low-pass gate's vactrol: its light (here the cutoff it gives, in octaves above 20 Hz) follows
   the cutoff at a rate, quickly when it brightens and slowly when it darkens, slower still the
   darker it is (DAFx-13: a fast rise, a slow fall that quickens with the light). A rate, not an
   exponential approach: in the circuit the control voltage falls far below the LED's threshold,
   so the light runs through its range in a finite time and the gate closes instead of creeping
   shut. One step per control tick; the engine smooths between them. */
/* its light as fc / 20 kHz (Q16) from the octaves above 20 Hz, stretched by 1.1: the vactrol's
   range from open to dark (~34 M) is 11 octaves, the cutoff knob's ten, so its bottom is dark */
static uint32_t lpg_light(int32_t oct) { return exp2_q16((int32_t)(((int64_t)(oct - 653118) * 72090) >> 16)); }
#define VAC_RISE 3000       /* octaves per second */
#define VAC_FALL_DARK 12    /* at 20 Hz and below */
#define VAC_FALL_BRIGHT 40  /* at 20 kHz and above */
static int32_t vactrol(const struct sy_state* s, int32_t L, int32_t target) {
    const int64_t sx = clampi(L / 10, 0, 65536); /* the light over the ten octaves, Q16 */
    const int64_t rate = target > L ? (int64_t)VAC_RISE << 16
                                    : ((int64_t)VAC_FALL_DARK << 16) + (VAC_FALL_BRIGHT - VAC_FALL_DARK) * sx;
    const int32_t step = (int32_t)((rate * SY_TICK << 16) / s->fs_q16); /* octaves per tick, Q16 */
    const int32_t d = target - L;
    L = d > step ? L + step : d < -step ? L - step : target;
    return L < VAC_DARK ? VAC_DARK : L;
}

/* ---- init ------------------------------------------------------------------------------------ */
void sy_init(struct sy_state* s, uint32_t fs_q16, sy_write_fn wr) {
    memset(s, 0, sizeof(*s));
    s->fs_q16 = fs_q16;
    s->wr = wr;
    s->rng = 0x9E3779B9u;
    s->bpm_milli = 120000;
    for (int i = 0; i < 128; ++i)
        s->lead_last[i] = LEAD_NONE;
    s->harm_bass = -1;
    for (int i = 0; i <= 256; ++i) {
        g_exp2[i] = (uint32_t)(d_exp(0.69314718055994530942 * i / 256.0) * 1073741824.0 + 0.5);
        g_sinq[i] = (int32_t)(d_sin(1.5707963267948966 * i / 256.0) * 65536.0 + 0.5);
        const double fs2 = 2.0 * fs_q16 / 65536.0;
        double fc = 20.0 * d_exp(0.69314718055994530942 * (i / 16.0 - GTAB_OCT0));
        if (fc > 0.45 * fs2)
            fc = 0.45 * fs2;
        const double x = 3.14159265358979 * fc / fs2;
        g_gtab[i] = (int32_t)(d_sin(x) / d_cos(x) * ONE24 + 0.5);
    }
    s->inc_a4 = (uint32_t)(((uint64_t)440 << 47) / fs_q16);
    s->limit_inc = (uint32_t)((43200.0 * 65536.0 / (2.0 * fs_q16)) * 4294967296.0);
    for (int p = 0; p < SP_NUM; ++p) {
        s->knob[p] = sy_default_knob(p);
        if (P[p].mod)
            s->dst_param[++s->ndst] = (uint8_t)p;
    }
    for (int e = 0; e < 3; ++e)
        env_derive(s, e);
    for (int l = 0; l < 4; ++l) {
        s->gen[l].type = -1;
        s->gen[l].cur = s->gen[l].nxt = 32768;
        lfo_derive(s, l);
        gen_config(s, l);
        s->gen[l].flags = 0; /* nothing to tell yet: the link sends it all when it comes up */
    }
    porta_derive(s);
    for (int t = 0; t < 4; ++t)
        s->slot_model[t] = s->slot_prog[t] = -1;
}

void sy_hw_reset(struct sy_state* s) {
    memset(s->valid, 0, sizeof(s->valid));
    uint8_t reg[16];
    int32_t val[16];
    int n;
    sy_filt_constants(s->fs_q16, reg, val, &n);
    for (int i = 0; i < n; ++i)
        W(s, A_FCON(reg[i]), (uint32_t)val[i]);
    for (int t = 0; t < 4; ++t)
        s->slot_model[t] = s->slot_prog[t] = -1;
    slot_models(s);
    for (int v = 0; v < SY_VOICES; ++v) {
        s->v[v].idle_written = 0;
        s->v[v].lev[0] = s->v[v].lev[1] = 0;
        W(s, A_AMP(v), 0);
        for (int t = 0; t < 4; ++t)
            W(s, A_W(v, t), 0);
    }
}

void sy_set_tables(struct sy_state* s, const struct sy_table* t, int n) {
    if (n > SY_MAX_TABLES) n = SY_MAX_TABLES;
    memcpy(s->tab, t, sizeof(*t) * (unsigned)n);
    s->ntab = n;
    for (int o = 0; o < 2; ++o)
        s->osc_tab[o] = n ? &s->tab[clampi(ival(s, SP_A_TABLE + o * OSTRIDE), 0, n - 1)] : 0;
}
void sy_use_table(struct sy_state* s, int osc, const struct sy_table* t) { s->osc_tab[osc & 1] = t; }

/* ---- notes ------------------------------------------------------------------------------------ */
static void voice_update(struct sy_state* s, int vi, int note_on);

void sy_note_on(struct sy_state* s, int note, int vel, int degree) {
    const int mono = ival(s, SP_MONO);
    struct sy_voice* v = 0;
    if (mono)
        v = &s->v[0];
    else {
        for (int i = 0; i < SY_VOICES && !v; ++i)
            if (!s->v[i].active)
                v = &s->v[i];
        if (!v) { /* steal: a released voice first, else the oldest */
            uint32_t best = 0;
            for (int i = 0; i < SY_VOICES; ++i) {
                const uint32_t score = s->v[i].age + (s->v[i].gate ? 0 : 0x40000000u);
                if (!v || score > best)
                    best = score, v = &s->v[i];
            }
        }
    }
    const int vi = (int)(v - s->v);
    const int legato = mono && ival(s, SP_LEGATO) && v->active && v->gate;
    const int glide = s->porta_k && v->active && (legato || ival(s, SP_PORTAALWAYS) || mono);
    v->note = note;
    v->degree = (uint8_t)(degree != 0);
    v->vel = vel * 65536 / 127;
    v->lead_ok = 0;
    if (!degree && lead_on(s)) { /* among the chord's tones, with the notes that came with it */
        const int16_t last = s->lead_last[note & 127];
        v->lead_prev = last;
        v->prev_ok = last != LEAD_NONE;
        lead_solve(s, vi, 0);
        for (int i = 0; i < SY_VOICES; ++i) {
            struct sy_voice* w = &s->v[i];
            if (i != vi && w->active && w->gate && !w->degree && w->age <= HARM_SNAP_TICKS)
                w->pitch = w->target = note_pitch(s, w);
        }
    }
    v->target = note_pitch(s, v);
    if (!glide)
        v->pitch = v->target;
    if (legato) {
        v->gate = 1;
        return;
    }
    const int fresh = !v->active;
    v->active = v->gate = 1;
    v->age = 0;
    v->rnd = (int32_t)(rnd32(s) >> 16);
    for (int e = 0; e < 3; ++e)
        env_on(&v->env[e]);
    for (int l = 0; l < 4; ++l) {
        const int b = SP_LFO1SHAPE + 7 * l;
        if (s->gen[l].type >= 0) /* a generator: its stream runs on, the delay and rise per note */
            v->lfo[l].age = 0;
        else if (classic_mode(s, l) != 2) { /* not free running: from the start phase */
            v->lfo[l].ph = (uint32_t)s->knob[b + 6] << 16;
            v->lfo[l].age = 0;
            v->lfo[l].done = 0;
        }
    }
    if (fresh)
        lane_reset(s, vi);
    v->lev[0] = v->lev[1] = 0;
    v->idle_written = 0;
    voice_update(s, vi, 1);
}

void sy_note_off(struct sy_state* s, int note, int degree) {
    for (int i = 0; i < SY_VOICES; ++i) {
        struct sy_voice* v = &s->v[i];
        if (v->active && v->gate && v->note == note && v->degree == (degree != 0)) {
            v->gate = 0;
            for (int e = 0; e < 3; ++e)
                env_off(&v->env[e]);
        }
    }
}
void sy_set_harm_offset(struct sy_state* s, int degrees) { sy_set_harm_chord(s, degrees, -1); }
void sy_set_harm_chord(struct sy_state* s, int degrees, int bass) {
    if (degrees == s->harm_ofs && bass == s->harm_bass)
        return;
    s->harm_ofs = degrees;
    s->harm_bass = bass;
    lead_solve(s, -1, 1);
    const int retrig = ival(s, SP_ARPRETRIG);
    for (int i = 0; i < SY_VOICES; ++i) {
        struct sy_voice* v = &s->v[i];
        if (!v->active || !v->gate || v->degree)
            continue;
        v->target = note_pitch(s, v);
        const int young = v->age <= HARM_SNAP_TICKS;
        if (young || !s->porta_k)
            v->pitch = v->target;
        if (retrig && !young)
            for (int e = 0; e < 3; ++e)
                env_on(&v->env[e]);
    }
}

void sy_all_off(struct sy_state* s) {
    for (int i = 0; i < SY_VOICES; ++i) {
        s->v[i].gate = 0;
        for (int e = 0; e < 3; ++e)
            env_off(&s->v[i].env[e]);
    }
}
void sy_bend(struct sy_state* s, int v14) { s->bend = clampi(v14, 0, 16383) - 8192; }
void sy_patch_reese(struct sy_state* s) {
#define V(x) ((int32_t)((x) * 65536.0))
    static const struct {
        uint8_t p;
        int32_t v;
    } k[] = {
        /* mono, legato, a short glide */
        {SP_MONO, V(1)}, {SP_LEGATO, V(1)}, {SP_PORTA, V(0.04)}, {SP_VOLUME, V(0.35)},
        /* A: four saws detuned about +-1/4 semitone, free running (the beating) */
        {SP_A_UNISON, V(4)}, {SP_A_DETUNE, V(0.35)}, {SP_A_BLEND, V(0.6)}, {SP_A_LEVEL, V(0.6)}, {SP_A_RAND, V(1)},
        /* B: a table a little sharp, two voices, drifting through its frames (LFO 2) */
        {SP_B_ON, V(1)}, {SP_B_LEVEL, V(0.45)}, {SP_B_FINE, V(7)}, {SP_B_POS, V(0.3)}, {SP_B_SMOOTH, V(1)},
        {SP_B_UNISON, V(2)}, {SP_B_DETUNE, V(0.2)}, {SP_B_RAND, V(1)},
        /* a sine an octave down */
        {SP_SUB_ON, V(1)}, {SP_SUB_LEVEL, V(0.4)}, {SP_SUB_OCT, V(-1)},
        /* a Moog low-pass with a little drive, key tracked */
        {SP_SLOT1, V(1)}, {SP_CUTOFF, V(750)}, {SP_RES, V(1.2)}, {SP_DRIVE, V(0.2)}, {SP_FILTKEY, V(0.3)},
        /* envelopes: amplitude, and a bite on the cutoff */
        {SP_ENV1A, V(0.004)}, {SP_ENV1R, V(0.18)},
        {SP_ENV2A, V(0.005)}, {SP_ENV2D, V(0.4)}, {SP_ENV2S, V(0.3)}, {SP_ENV2R, V(0.3)},
        {SP_MOD1SRC, V(SYS_ENV2)}, {SP_MOD1DST, V(19)}, {SP_MOD1AMT, V(0.12)},   /* env 2 -> cutoff */
        {SP_LFO2RATE, V(0.2)}, {SP_LFO2MODE, V(2)},
        {SP_MOD3SRC, V(SYS_LFO2)}, {SP_MOD3DST, V(12)}, {SP_MOD3AMT, V(0.25)},   /* lfo 2 -> bPos */
        {SP_MOD4SRC, V(SYS_MODWHEEL)}, {SP_MOD4DST, V(19)}, {SP_MOD4AMT, V(0.4)}, /* the mod wheel opens it */
        {SP_LFO1RATE, V(0.12)}, {SP_LFO1MODE, V(2)},
        {SP_MOD5SRC, V(SYS_LFO1)}, {SP_MOD5DST, V(19)}, {SP_MOD5AMT, V(0.05)},   /* lfo 1: slow cutoff drift */
    };
#undef V
    for (unsigned i = 0; i < sizeof(k) / sizeof(k[0]); ++i)
        sy_set_natural(s, k[i].p, k[i].v);
}

int sy_active_voices(const struct sy_state* s) {
    int n = 0;
    for (int i = 0; i < SY_VOICES; ++i)
        n += s->v[i].active;
    return n;
}

/* ---- per tick ---------------------------------------------------------------------------- */
static int32_t env_step(const struct sy_envp* E, struct sy_env* e) {
    ++e->t;
    switch (e->st) {
    case 1: /* attack (linear) */
        e->v += E->atk_step;
        if (e->v >= ONE24) e->v = ONE24, e->st = 2, e->t = 0;
        break;
    case 2: /* hold */
        e->v = ONE24;
        if (e->t >= E->hold) e->st = 3, e->t = 0;
        break;
    case 3: /* decay to the sustain level: -60 dB of the distance in the decay time */
        e->v = E->sus + (int32_t)(((int64_t)(e->v - E->sus) * E->dec_k) >> 30);
        if (e->t >= E->dec_ticks) e->v = E->sus, e->st = 4;
        break;
    case 4: e->v = E->sus; break;
    case 5: /* release */
        e->v = (int32_t)(((int64_t)e->v * E->rel_k) >> 30);
        if (e->t >= E->rel_ticks || e->v < 168) e->st = 0, e->v = 0;
        break;
    default: e->v = 0; break;
    }
    return e->v;
}

static int32_t lfo_shape(int32_t shape_q16, uint32_t ph, int32_t held) { /* 0..1, Q16 */
    const int a = clampi(shape_q16 >> 16, 0, 5), b = a < 5 ? a + 1 : 5;
    const int32_t u = shape_q16 - (a << 16);
    int32_t y[2];
    for (int j = 0; j < 2; ++j) {
        const int k = j ? b : a;
        const int32_t p = (int32_t)(ph >> 16); /* 0..65535 */
        switch (k) {
        case 0: { /* 0.5 - 0.5 cos(2 pi p) */
            const int32_t q = p & 0x3FFF, quad = p >> 14;
            const int32_t sv = sinq(q * 4); /* sin of the quarter */
            const int32_t c = (quad == 0) ? sinq(65536 - q * 4) : (quad == 1) ? -sv : (quad == 2) ? -sinq(65536 - q * 4) : sv;
            y[j] = 32768 - c / 2;
            break;
        }
        case 1: y[j] = 65536 - (p < 32768 ? (32768 - p) * 2 : (p - 32768) * 2); break;
        case 2: y[j] = 65536 - p; break;
        case 3: y[j] = p; break;
        case 4: y[j] = p < 32768 ? 65536 : 0; break;
        default: y[j] = held; break;
        }
    }
    return y[0] + mul16(y[1] - y[0], clampi(u, 0, 65536));
}

/* An LFO's bounce (lfoNBounce, natural Q16 -1..1): its cycle as a dropped ball. Bounce k (from 0)
   lasts r^k (1 - r) of the cycle, r = 0.9 |bounce| (each one that fraction of the one before), and
   its height is r^k too (a ball's impact speed goes with its interval). Positive: the long bounce
   first (speeding up); negative: the short ones first (slowing down, the drop reversed), each
   bounce still running forwards. Bounces shorter than BOUNCE_MIN_TICKS control ticks are a ball at
   rest. Returns the bounce (-1 at rest) with its own phase in *wph and its height (Q16) in *amp. */
#define BOUNCE_MIN_TICKS 6
static int bounce_warp(int32_t b, uint32_t ph, uint32_t inc, uint32_t* wph, int32_t* amp) {
    if (b > -656 && b < 656) { /* under 1 %: none */
        *wph = ph, *amp = 65536;
        return 0;
    }
    const uint32_t r = (uint32_t)(b < 0 ? -b : b) * 9 / 10; /* Q16, at most 0.9 */
    const uint32_t p = ph >> 2;                              /* the cycle gone, Q30 */
    const uint32_t q = b > 0 ? (1u << 30) - p : p;           /* positive: the cycle to come */
    uint32_t rk = 1u << 30, rn = (uint32_t)(((uint64_t)rk * r) >> 16);
    int k = 0;
    while (q <= rn && rn && k < 60) { /* bounce k: q in (r^(k+1), r^k] */
        rk = rn, rn = (uint32_t)(((uint64_t)rk * r) >> 16);
        ++k;
    }
    /* its length in ticks: r^k (1 - r) of a cycle of 2^32 / inc ticks */
    const uint64_t len30 = ((uint64_t)rk * (65536 - r)) >> 16;
    if (len30 * 4 < (uint64_t)BOUNCE_MIN_TICKS * inc) {
        *wph = 0, *amp = 0;
        return -1;
    }
    const uint64_t in = b > 0 ? rk - q : q - rn, span = rk - rn;
    const uint64_t w = (in << 32) / span;
    *wph = w > 0xFFFFFFFFu ? 0xFFFFFFFFu : (uint32_t)w;
    *amp = (int32_t)(rk >> 14);
    return k;
}
static int32_t lfo_bounce(const struct sy_state* s, int l) {
    return lin_q16(SP_LFO1BOUNCE + l, s->knob[SP_LFO1BOUNCE + l]);
}

/* warp registers and the largest phase slope (for the level choice), synth_warp.h */
struct warp { uint32_t par, parb, parc; int32_t slope, pm; };
static struct warp warp_regs(int w, int32_t a, int sub_oct) {
    struct warp r = {0, 0, 0, 65536, 0};
    a = clampi(a, 0, 65536);
    switch (w) {
    case 1: case 2: { /* sync: 2^(4a), u5.12 */
        const uint32_t k = exp2_q16(4 * a);
        r.par = k >> 4;
        r.slope = (int32_t)k;
        break;
    }
    case 3: case 4: case 5: { /* bend */
        const int32_t b = w == 3 ? a : w == 4 ? -a : 2 * a - 65536;
        r.par = (uint32_t)b & 0x3FFFF;
        r.slope = 65536 + (b < 0 ? -b : b);
        break;
    }
    case 6: { /* PWM: 1 / (1 - 0.95 a) */
        const int32_t width = 65536 - (int32_t)(((int64_t)a * 62259) >> 16);
        const uint32_t inv = (uint32_t)(((uint64_t)1 << 32) / (uint32_t)width); /* Q16 */
        r.par = inv >> 4 > 262143 ? 262143 : inv >> 4;
        r.slope = (int32_t)inv;
        break;
    }
    case 7: case 8: case 9: case 11: { /* asym / mirror: the knee d */
        const int32_t m49 = (int32_t)(((int64_t)a * 32113) >> 16); /* 0.49 a */
        int32_t d = w == 7 ? 32768 - m49 : w == 8 ? 32768 + m49 : 32768 + 32113 - 2 * m49;
        d = clampi(d, 655, 64881);
        const uint32_t i0 = (uint32_t)(((uint64_t)32768 << 16) / (uint32_t)d);           /* 0.5 / d, Q16 */
        const uint32_t i1 = (uint32_t)(((uint64_t)32768 << 16) / (uint32_t)(65536 - d)); /* 0.5 / (1 - d) */
        r.par = (uint32_t)d << 16;
        r.parb = i0 >> 4;
        r.parc = i1 >> 4;
        r.slope = (int32_t)(i0 > i1 ? i0 : i1) * (w == 11 ? 2 : 1);
        break;
    }
    case 10: r.par = a >= 65536 ? 0 : (uint32_t)(65536 - a) << 16; break; /* flip */
    case 12: r.par = (uint32_t)((21 * 65536 + 10 * a + 32768) >> 16); break; /* quantize */
    case 13: { /* odd / even: e = 2a - 1, norm 1 / (1 + |e|) */
        const int32_t e = 2 * a - 65536;
        r.par = (uint32_t)e & 0x3FFFF;
        r.parb = (uint32_t)(((uint64_t)1 << 32) / (uint32_t)(65536 + (e < 0 ? -e : e)));
        if (a > 32768) r.slope = 131072;
        break;
    }
    /* FM: index 2a cycles; the instantaneous frequency rises by 2a x 2 pi x the modulator's top
       (~4 harmonics of the other oscillator, the sub's own frequency) */
    case 14: r.par = (uint32_t)(2 * a) & 0x3FFFF; r.pm = a * 50; break;
    case 15: r.par = (uint32_t)(2 * a) & 0x3FFFF; r.pm = (a * 12) >> (sub_oct < 0 ? -sub_oct : 0); break;
    case 16: r.par = (uint32_t)(2 * a) & 0x3FFFF; break;
    case 17: case 18: r.par = (uint32_t)a; break; /* AM / RM depth u1.16 */
    case 19: r.par = (uint32_t)(2 * a) & 0x3FFFF; r.slope = 65536 + 4 * a; break; /* thru-zero FM, Q3.15 */
    default: break;
    }
    return r;
}
#ifndef SY_BFIRST
#define SY_BFIRST 1
#endif
static int is_xmod(int w) { return w == 14 || w == 17 || w == 18 || w == 19; }

static const int32_t g_unorm[5] = {0, 65536, 46341, 37837, 32768}; /* 1 / sqrt(N) */

/* the mip level: the fewest harmonics' level that still covers fmax, with hysteresis */
static int choose_level(const struct sy_state* s, uint32_t fmax, int cur) {
    int ideal = 9;
    for (int k = 1; k <= 9; ++k)
        if ((uint64_t)((1024 >> k) - 1) * fmax <= s->limit_inc) {
            ideal = k;
            break;
        }
    if (cur <= 0)
        return ideal;
    if (cur < ideal) /* too many harmonics: keep them while the images stay above the band */
        return (uint64_t)((1024 >> cur) - 1) * fmax <= (uint64_t)s->limit_inc * 7 / 5 ? cur : ideal;
    if (cur > ideal) /* fewer than it could: one more only when it clearly fits */
        return (uint64_t)((1024 >> (cur - 1)) - 1) * fmax <= (uint64_t)s->limit_inc * 4 / 5 ? ideal : cur;
    return cur;
}

static void voice_idle(struct sy_state* s, int vi) {
    W(s, A_AMP(vi), 0);
    for (int o = 0; o < 2; ++o)
        W(s, A_OSC(2 * vi + o, 10), 0); /* off: no frame loads */
    s->v[vi].idle_written = 1;
}

static void voice_update(struct sy_state* s, int vi, int note_on) {
    struct sy_voice* v = &s->v[vi];
    /* modulation sources */
    int32_t src[SYS_NUM];
    src[SYS_NONE] = 0;
    for (int e = 0; e < 3; ++e)
        src[SYS_ENV1 + e] = v->env[e].v >> 8;
    for (int l = 0; l < 4; ++l) {
        const int b = SP_LFO1SHAPE + 7 * l;
        const struct sy_lfo* L = &v->lfo[l];
        int32_t y;
        if (s->gen[l].type >= 0) /* a generator: its value now (the bounce is its character) */
            y = 2 * s->gen[l].cur - 65536;
        else {
            uint32_t wph;
            int32_t amp;
            bounce_warp(lfo_bounce(s, l), L->ph, s->lfo_inc[l], &wph, &amp);
            y = 2 * mul16(lfo_shape(lin_q16(b, s->knob[b]), wph, L->held), amp) - 65536; /* bipolar */
        }
        if (L->age < s->lfo_delay[l]) /* delay, then a rise */
            y = 0;
        else if (L->age - s->lfo_delay[l] < s->lfo_rise[l])
            y = (int32_t)(((int64_t)y * (L->age - s->lfo_delay[l])) / s->lfo_rise[l]);
        src[SYS_LFO1 + l] = y;
    }
    src[SYS_VEL] = v->vel;
    src[SYS_NOTE] = v->note * 65536 / 127;
    src[SYS_RAND] = v->rnd;
    for (int m = 0; m < 4; ++m)
        src[SYS_MACRO1 + m] = s->knob[SP_MACRO1 + m];
    src[SYS_MODWHEEL] = s->knob[SP_MODWHEEL];
    src[SYS_AFTERTOUCH] = s->knob[SP_AFTERTOUCH];
    /* the mod matrix: knob deltas */
    int32_t K[SP_NUM];
    memcpy(K, s->knob, sizeof(K));
    /* the live controls: cutoff +-half the knob (5 octaves), both table positions +-half, the
       mod routes' amounts x 0..2 */
    K[SP_CUTOFF] += lin_q16(SP_LIVECUTOFF, s->knob[SP_LIVECUTOFF]) / 2;
    const int32_t lpos = lin_q16(SP_LIVEPOS, s->knob[SP_LIVEPOS]) / 2, lmod = lin_q16(SP_LIVEMOD, s->knob[SP_LIVEMOD]);
    K[SP_A_POS] += lpos;
    K[SP_B_POS] += lpos;
    for (int i = 0; i < 8; ++i) {
        const int sr = ival(s, SP_MOD1SRC + 3 * i), d = ival(s, SP_MOD1DST + 3 * i);
        if (sr <= 0 || sr >= SYS_NUM || d <= 0 || d > s->ndst)
            continue;
        const int32_t amt = mul16(lin_q16(SP_MOD1AMT + 3 * i, s->knob[SP_MOD1AMT + 3 * i]), lmod);
        K[s->dst_param[d]] += mul16(amt, src[sr]);
    }
    for (int d = 1; d <= s->ndst; ++d)
        K[s->dst_param[d]] = clampi(K[s->dst_param[d]], 0, 65536);

    /* pitch: the note (glided), bend, the pitch parameter */
    const int32_t bend = (int32_t)(((int64_t)s->bend * ival(s, SP_BENDRANGE)) << 16 >> 13);
    const int32_t pitch = v->pitch + bend + lin_q16(SP_PITCH, K[SP_PITCH]) + (ival(s, SP_LIVETUNE) << 16);
    const int filt = ival(s, SP_FILT_ON);
    int xm[2];
    for (int o = 0; o < 2; ++o)
        xm[o] = is_xmod(ival(s, SP_A_WARP + o * OSTRIDE)) || is_xmod(ival(s, SP_A_WARP2 + o * OSTRIDE));
    /* "B first" when A is modulated by B: A then takes B's value from the same sub-sample, not
       the one before. It needs the RTL that reads the flag once per voice (rtl/synth_osc.v sc_bf):
       the unit before read it twice and a change between the reads (a preset, a warp knob) hung it,
       frozen (silence) until a reset. SY_BFIRST 0 keeps it off for such a gateware. */
    const int bfirst = SY_BFIRST && xm[0] && !xm[1];
    const int sub_oct = ival(s, SP_SUB_OCT);

    for (int o = 0; o < 2; ++o) {
        const int b = o * OSTRIDE, oi = 2 * vi + o;
        const struct sy_table* T = s->osc_tab[o];
        if (!ival(s, SP_A_ON + b) || !T) {
            W(s, A_OSC(oi, 15), 0);
            W(s, A_OSC(oi, 10), 0);
            continue;
        }
        const int32_t semis = pitch + ((12 * ival(s, SP_A_OCT + b) + ival(s, SP_A_SEMI + b)) << 16) +
                              lin_q16(SP_A_FINE + b, K[SP_A_FINE + b]) / 100;
        const int uni = clampi(ival(s, SP_A_UNISON + b), 1, 4);
        const int32_t dk = K[SP_A_DETUNE + b], det = mul16(mul16(dk, dk), 2 << 16); /* semitones Q16 */
        const uint32_t inc0 = pitch_inc(s, semis);
        for (int u = 0; u < 4; ++u) {
            uint32_t inc = inc0;
            int32_t g = 0;
            if (u < uni) {
                if (uni > 1) {
                    const int32_t sp = (int32_t)((2 * u * 65536) / (uni - 1)) - 65536;
                    inc = pitch_inc(s, semis + mul16(sp, det));
                }
                const int centre = uni <= 2 || (uni == 3 ? u == 1 : (u == 1 || u == 2));
                const int32_t bl = K[SP_A_BLEND + b];
                g = uni <= 2 ? 65536 : centre ? clampi((65536 - bl) * 4, 0, 65536) : clampi(bl * 4 / 3, 0, 65536);
                g = mul16(g, g_unorm[uni]);
            }
            W(s, A_OSC(oi, u), inc);
            W(s, A_OSC(oi, 4 + u), (uint32_t)g & 0x3FFFF);
        }
        /* warps */
        const int w1 = ival(s, SP_A_WARP + b), w2 = ival(s, SP_A_WARP2 + b);
        const struct warp r1 = warp_regs(w1, K[SP_A_WARPAMT + b], sub_oct), r2 = warp_regs(w2, K[SP_A_WARP2AMT + b], sub_oct);
        W(s, A_OSC(oi, 11), r1.par);
        W(s, A_OSC(oi, 12), r2.par);
        W(s, A_OSC(oi, 13), r1.parb);
        W(s, A_OSC(oi, 14), r2.parb);
        W(s, A_OSC(oi, 17), r1.parc);
        W(s, A_OSC(oi, 18), r2.parc);
        /* level: the warps' slope, phase modulation, the unison spread */
        int64_t fmax = ((int64_t)inc0 * mul16(r1.slope, r2.slope)) >> 16;
        fmax += ((int64_t)inc0 * (r1.pm + r2.pm)) >> 16;
        if (uni > 1)
            fmax = (fmax * exp2_q16(det / 12)) >> 16;
        if (fmax > 0x7FFFFFFF) fmax = 0x7FFFFFFF;
        const int lev = choose_level(s, (uint32_t)fmax, note_on ? 0 : v->lev[o]);
        v->lev[o] = lev;
        const int logn = lev <= 2 ? 11 - lev : 8;
        W(s, A_OSC(oi, 9), T->lvl[lev] | (uint32_t)logn << 25);
        W(s, A_OSC(oi, 16), (uint32_t)(T->frames - 1));
        /* the position moves at most a frame per tick: the oscillator's two frame buffers then
           always hold one of the frames it needs (a bigger jump replaces both and it drops out
           until they are loaded: the clicks of a fast LFO on the position) */
        const int32_t want = (int32_t)((T->frames - 1) * (int64_t)K[SP_A_POS + b]);
        if (note_on || v->ptab[o] != (const void*)T)
            v->posq[o] = want;
        else
            v->posq[o] += clampi(want - v->posq[o], -POS_SLEW, POS_SLEW);
        v->ptab[o] = T;
        W(s, A_OSC(oi, 8), (uint32_t)v->posq[o] | (uint32_t)ival(s, SP_A_SMOOTH + b) << 24);
        W(s, A_OSC(oi, 15), (uint32_t)K[SP_A_LEVEL + b] & 0x3FFFF);
        uint32_t mode = (uint32_t)w1 | (uint32_t)w2 << 5 | (uint32_t)(uni - 1) << 10 |
                        (uint32_t)(filt && ival(s, SP_A_FILT + b)) << 12 | 1u << 14;
        if (note_on) {
            const int32_t rnd = s->knob[SP_A_RAND + b];
            if (rnd < 64880) { /* below ~0.99: the unison phases restart */
                for (int u = 0; u < 4; ++u) {
                    const uint32_t ph = (uint32_t)s->knob[SP_A_PHASE + b] + (uint32_t)mul16(rnd, (int32_t)(rnd32(s) >> 16));
                    s->valid[A_OSC(oi, 20 + u) >> 3] &= (uint8_t)~(1 << (A_OSC(oi, 20 + u) & 7));
                    W(s, A_OSC(oi, 20 + u), (ph << 2) & 0x3FFFF);
                }
                mode |= 1u << 15;
            }
            mode |= 1u << 13;
            s->valid[A_OSC(oi, 10) >> 3] &= (uint8_t)~(1 << (A_OSC(oi, 10) & 7)); /* always written */
        }
        W(s, A_OSC(oi, 10), mode);
    }
    /* sub and noise */
    W(s, A_VOI(vi, 0), pitch_inc(s, pitch + (sub_oct * 12 << 16)));
    W(s, A_VOI(vi, 1), (ival(s, SP_SUB_ON) ? ((uint32_t)K[SP_SUB_LEVEL] & 0x3FFFF) : 0) | (uint32_t)ival(s, SP_SUB_SHAPE) << 20);
    W(s, A_VOI(vi, 2), ival(s, SP_NOISE_ON) ? (uint32_t)K[SP_NOISE_LEVEL] & 0x3FFFF : 0);
    W(s, A_VOI(vi, 3), (uint32_t)(filt && ival(s, SP_SUB_FILT)) | (uint32_t)(filt && ival(s, SP_NOISE_FILT)) << 1 |
                           (uint32_t)bfirst << 2);
    /* filter: four slots, the XY morph's equal-power weights */
    if (filt) {
        const int32_t oct0 = (int32_t)(((int64_t)K[SP_CUTOFF] * 653118) >> 16) /* log2(1000) */ +
                             (int32_t)(((int64_t)lin_q16(SP_FILTKEY, s->knob[SP_FILTKEY]) * (pitch - (60 << 16)) / 12) >> 16);
        const int32_t res = mul16(6554, (int32_t)exp2_q16((int32_t)(((int64_t)K[SP_RES] * 435412) >> 16))); /* 0.1 x 100^k */
        const int32_t drive = 65536 + 7 * K[SP_DRIVE];
        for (int t = 0; t < 4; ++t) {
            int32_t oct = oct0 + lin_q16(SP_SLOT1OCT + t, s->knob[SP_SLOT1OCT + t]);
            if (s->slot_model[t] == 3) { /* the low-pass gate: its vactrol between the cutoff and the filter */
                if (!note_on)
                    v->vac[t] = vactrol(s, v->vac[t], oct);
                oct = v->vac[t];
            }
            const int32_t key0 = s->slot_model[t] | ival(s, SP_SLOT1TYPE + t) << 4;
            int32_t* fk = v->fkey[t];
            if (fk[0] == key0 && fk[1] == oct && fk[2] == res && fk[3] == drive)
                continue;
            fk[0] = key0, fk[1] = oct, fk[2] = res, fk[3] = drive;
            struct sy_fslot f = {s->slot_model[t], ival(s, SP_SLOT1TYPE + t), gtab(oct), res, drive,
                                 s->slot_model[t] == 3 ? lpg_light(oct) : 0};
            uint8_t reg[16];
            int32_t val[16];
            const int n = sy_filt_coefs(&f, s->fs_q16, reg, val);
            for (int i = 0; i < n; ++i)
                W(s, A_FIN(t, vi, reg[i]), (uint32_t)val[i]);
        }
        const int32_t x = K[SP_MORPHX], y = K[SP_MORPHY];
        const int32_t cx = sinq(65536 - x), sx = sinq(x), cy = sinq(65536 - y), sy = sinq(y);
        W(s, A_W(vi, 0), (uint32_t)mul16(cx, cy) & 0x3FFFF);
        W(s, A_W(vi, 1), (uint32_t)mul16(sx, cy) & 0x3FFFF);
        W(s, A_W(vi, 2), (uint32_t)mul16(cx, sy) & 0x3FFFF);
        W(s, A_W(vi, 3), (uint32_t)mul16(sx, sy) & 0x3FFFF);
    }
    /* gain: envelope 1 x velocity x volume */
    /* the volume in natural units (0..2, presets keep theirs): at most 1.5 into the s18 Q1.16 amp */
    int32_t amp = mul16(mul16(mul16(v->env[0].v >> 8, v->vel), lin_q16(SP_VOLUME, K[SP_VOLUME])), TRIM);
    if (!ival(s, SP_MONO)) /* poly: headroom for the voices together (1/sqrt(3)) */
        amp = mul16(amp, POLY_GAIN);
    W(s, A_AMP(vi), (uint32_t)amp & 0x3FFFF);
}

static uint32_t glfo_rnd(struct sy_state* s) { /* xorshift32 of its own */
    uint32_t x = s->glfo_rng ? s->glfo_rng : 0x9E3779B9u;
    x ^= x << 13, x ^= x >> 17, x ^= x << 5;
    return s->glfo_rng = x;
}
/* the system routes' copy of LFO l to phase ph: a new S&H value past a wrap or on a new bounce */
static void glfo_to(struct sy_state* s, int l, uint32_t ph) {
    const uint32_t old = s->glfo_ph[l];
    if (ph < old && (uint32_t)(ph - old) < 0x80000000u) /* forwards over the wrap */
        s->glfo_held[l] = (int32_t)(glfo_rnd(s) >> 16);
    s->glfo_ph[l] = ph;
    uint32_t wph;
    int32_t amp;
    const int bk = bounce_warp(lfo_bounce(s, l), ph, s->lfo_inc[l], &wph, &amp);
    if (bk != s->glfo_bk[l]) {
        s->glfo_bk[l] = (int8_t)bk;
        s->glfo_held[l] = (int32_t)(glfo_rnd(s) >> 16);
    }
}

void sy_tick(struct sy_state* s) {
    ++s->ticks;
    for (int l = 0; l < 4; ++l)
        if (s->gen[l].type < 0)
            glfo_to(s, l, s->glfo_ph[l] + s->lfo_inc[l]);
    for (int l = 0; l < 4; ++l) /* the generators off the grid: on their own phase */
        if (s->gen[l].type >= 0 && !gen_on_grid(s, l)) {
            const uint32_t np = s->gen[l].ph + s->lfo_inc[l];
            if (np < s->gen[l].ph)
                gen_advance(s, l);
            s->gen[l].ph = np;
        }
    for (int vi = 0; vi < SY_VOICES; ++vi) {
        struct sy_voice* v = &s->v[vi];
        if (!v->active) {
            if (!v->idle_written)
                voice_idle(s, vi);
            continue;
        }
        ++v->age;
        if (v->pitch != v->target) { /* portamento: exponential, ~99 % in the glide time */
            const int32_t d = (int32_t)(((int64_t)(v->pitch - v->target) * s->porta_k) >> 30);
            v->pitch = (d > -4 && d < 4) ? v->target : v->target + d;
        }
        for (int e = 0; e < 3; ++e)
            env_step(&s->envp[e], &v->env[e]);
        for (int l = 0; l < 4; ++l) {
            struct sy_lfo* L = &v->lfo[l];
            ++L->age;
            const int mode = classic_mode(s, l);
            if (s->gen[l].type >= 0 || L->age <= s->lfo_delay[l] || (mode == 1 && L->done))
                continue;
            const uint32_t np = L->ph + s->lfo_inc[l];
            if (np < L->ph) { /* wrapped */
                L->held = (int32_t)(rnd32(s) >> 16);
                if (mode == 1) {
                    L->done = 1;
                    L->ph = 0xFFFFFFFFu;
                    continue;
                }
            }
            L->ph = np;
            uint32_t wph;
            int32_t amp;
            const int bk = bounce_warp(lfo_bounce(s, l), np, s->lfo_inc[l], &wph, &amp);
            if (bk != L->bk) { /* a new bounce: S&H takes a new value */
                L->bk = (int8_t)bk;
                L->held = (int32_t)(rnd32(s) >> 16);
            }
        }
        voice_update(s, vi, 0);
        if (!v->gate && v->env[0].st == 0) {
            v->active = 0;
            voice_idle(s, vi);
        }
    }
}

/* ---- generator LFOs (struct sy_gen) -------------------------------------------------------- */
void sy_gen_tick32(struct sy_state* s, uint32_t step) {
    for (int l = 0; l < 4; ++l)
        if (gen_on_grid(s, l)) {
            const int e = s->lfo_sync[l]; /* 2^e cycles a beat: one every 2^(3 - e) 32nds */
            if (s->gen[l].type >= 0) {
                if ((step & ((1u << (3 - e)) - 1)) == 0)
                    gen_advance(s, l);
            } else { /* the system routes' copy: its phase from the clock, the phase knob on top */
                const int sh = 29 + e; /* 2^(e - 3) cycles a 32nd */
                glfo_to(s, l, (sh >= 32 ? 0u : step << sh) + ((uint32_t)s->knob[SP_LFO1SHAPE + 7 * l + 6] << 16));
            }
        }
}

int32_t sy_lfo_global(const struct sy_state* s, int l) {
    if (l < 0 || l > 3)
        return 0;
    if (s->gen[l].type >= 0)
        return 2 * s->gen[l].cur - 65536;
    const int b = SP_LFO1SHAPE + 7 * l;
    uint32_t wph;
    int32_t amp;
    bounce_warp(lfo_bounce(s, l), s->glfo_ph[l], s->lfo_inc[l], &wph, &amp);
    return 2 * mul16(lfo_shape(lin_q16(b, s->knob[b]), wph, s->glfo_held[l]), amp) - 65536;
}
int sy_gen_trace(const struct sy_state* s, int l, uint8_t* v, int max, uint32_t* ver) {
    const struct sy_gen* G = &s->gen[l & 3];
    *ver = G->tver;
    if (G->type < 0)
        return 0;
    const int n = G->tn < max ? G->tn : max;
    for (int j = 0; j < n; ++j)
        v[j] = G->trace[(G->tpos + SY_GEN_TRACE - n + j) % SY_GEN_TRACE];
    return n;
}
void sy_gen_in(struct sy_state* s, int chan, int seq8, int32_t v) {
    struct sy_gen* G = &s->gen[chan & 3];
    if (G->type < 0 || (chan >> 2) != G->epoch)
        return; /* a stream that's over */
    v = clampi(v, 0, 65536);
    if ((uint8_t)seq8 == (uint8_t)G->steps) { /* the value now: it came late (or it's the first) */
        G->cur = v;
        gen_trace(G, 0);
    }
    else if ((uint8_t)seq8 == (uint8_t)(G->steps + 1))
        G->nxt = v, G->have_nxt = 1;
}
int sy_gen_events(struct sy_state* s, struct smp_event* out) {
    int n = 0;
    for (int l = 0; l < 4; ++l) {
        struct sy_gen* G = &s->gen[l];
        const int f = G->flags;
        const uint8_t ch = (uint8_t)(l | G->epoch << 2);
        G->flags = 0;
        if (f & SYG_CHAR) /* before a new stream: it starts with it */
            out[n++] = (struct smp_event){EV_GEN_CHAR, ch, 0, 0, G->character};
        if (f & SYG_CONF)
            out[n++] = (struct smp_event){EV_GEN_CONF, ch, (uint8_t)(G->type < 0 ? 255 : G->type), G->mode, (int32_t)G->seed};
        if ((f & SYG_STEP) && G->type >= 0)
            out[n++] = (struct smp_event){EV_GEN_STEP, ch, 0, 0, (int32_t)G->steps};
    }
    return n;
}
void sy_gen_resend(struct sy_state* s) {
    for (int l = 0; l < 4; ++l) {
        struct sy_gen* G = &s->gen[l];
        if (G->type >= 0) {
            G->epoch = (uint8_t)((G->epoch + 1) & 63);
            G->steps = 0, G->have_nxt = 0;
        }
        G->flags |= SYG_CONF | SYG_CHAR;
    }
}
int sy_lfo_mode_states(const struct sy_state* s, int l) {
    return s->gen[l & 3].type >= 0 ? gen_nmodes(s->gen[l & 3].type) : 3;
}
