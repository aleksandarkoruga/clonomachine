/* The break cutter, see cutter.h. */
#include "cutter.h"

#include <math.h>
#include <string.h>

/* ---- random ------------------------------------------------------------------------------ */
static uint32_t xs(uint32_t* s) {
    uint32_t x = *s ? *s : 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *s = x;
}
static float uni(uint32_t* s) { return (float)(xs(s) >> 8) * (1.0f / 16777216.0f); }
static float clamp01(float x) { return x < 0 ? 0 : x > 1 ? 1 : x; }
static int clampi(int x, int lo, int hi) { return x < lo ? lo : x > hi ? hi : x; }
static int rnd(uint32_t* s, int n) { return n > 0 ? (int)(xs(s) % (uint32_t)n) : 0; }

/* every 16th takes the same number of draws from the phrase's stream, so a replayed phrase
   (memory) lines up draw for draw; each can be mutated from the fresh stream */
#define NDRAW 12

/* ---- moves -------------------------------------------------------------------------------- */
enum {
    M_STRAIGHT, M_NUDGE, M_JUMP, M_SCAN, M_REPEAT, M_STAB, M_PITCH, M_SWAP, M_RATCHET, M_HALF,
    M_REVERSE, M_FREEZE, M_TAPESTOP, M_DROP, M_ONE /* the phrase's first step: back on the one */
};
static const struct { const char* name; float dis; int fam; } k_move[CUT_NMOVES] = {
    {"straight", 0.00f, -1},        {"nudge", 0.15f, CF_REORDER},  {"jump", 0.30f, CF_REORDER},
    {"scan", 0.40f, CF_REORDER},    {"repeat", 0.45f, CF_REPEAT},  {"stab", 0.50f, CF_TEXTURE},
    {"pitch", 0.55f, CF_MANGLE},    {"swap", 0.58f, CF_TEXTURE},   {"ratchet", 0.62f, CF_REPEAT},
    {"half", 0.68f, CF_MANGLE},     {"reverse", 0.72f, CF_MANGLE}, {"freeze", 0.82f, CF_TEXTURE},
    {"tapestop", 0.88f, CF_MANGLE}, {"drop", 0.95f, CF_SILENCE},   {"one", 0.00f, -2},
};
const char* cut_move_name(int m) { return m >= 0 && m < CUT_NMOVES ? k_move[m].name : "?"; }

/* character 0 .. 1 walks these four palettes: edits, rolls, tape, texture */
static const float k_corner[4][CF_NUM] = {
    {1.0f, 0.3f, 0.1f, 0.2f, 0.1f},
    {0.4f, 1.0f, 0.3f, 0.2f, 0.1f},
    {0.3f, 0.5f, 1.0f, 0.3f, 0.2f},
    {0.2f, 0.3f, 0.4f, 1.0f, 0.4f},
};
static void palette_of(float x, float* out) {
    const float u = clamp01(x) * 3;
    const int i = u >= 3 ? 2 : (int)u;
    const float f = u - (float)i;
    for (int k = 0; k < CF_NUM; ++k)
        out[k] = k_corner[i][k] * (1 - f) + k_corner[i + 1][k] * f;
}

/* ---- presets ------------------------------------------------------------------------------ */
struct preset {
    const char* name;
    float knob[CK_NUM]; /* energy density syncopation anchor build character release memory surprise */
    int release_mode;
    float accel;
};
static const struct preset k_preset[] = {
    {"straight", {0.15f, 0.25f, 0.30f, 0.80f, 0.50f, 0.00f, 0.00f, 0.80f, 0.10f}, CR_RUN, 0.5f},
    {"edits", {0.45f, 0.40f, 0.50f, 0.60f, 0.50f, 0.05f, 0.50f, 0.60f, 0.20f}, CR_RUN, 0.5f},
    {"jungle", {0.60f, 0.55f, 0.60f, 0.50f, 0.60f, 0.30f, 0.50f, 0.50f, 0.30f}, CR_FILL, 0.8f},
    {"drill", {0.70f, 0.35f, 0.70f, 0.40f, 0.80f, 0.36f, 0.40f, 0.30f, 0.20f}, CR_RUN, 1.0f},
    {"tape", {0.75f, 0.30f, 0.50f, 0.50f, 0.70f, 0.66f, 0.60f, 0.40f, 0.30f}, CR_DROP, 0.6f},
    {"v13", {0.70f, 0.20f, 0.85f, 0.60f, 0.50f, 0.40f, 0.50f, 0.00f, 0.30f}, CR_RUN, 1.0f},
    {"texture", {0.60f, 0.30f, 0.60f, 0.50f, 0.40f, 1.00f, 0.60f, 0.50f, 0.40f}, CR_DROP, 0.5f},
};
#define NPRESETS ((int)(sizeof(k_preset) / sizeof(k_preset[0])))
int cut_npresets(void) { return NPRESETS; }
const char* cut_preset_name(int n) { return k_preset[((n % NPRESETS) + NPRESETS) % NPRESETS].name; }

static void params_default(struct cut_params* p) {
    memset(p, 0, sizeof(*p));
    p->beats_per_bar = 4;
    p->phrase_bars = 4;
    p->section_phrases = 4;
    p->accel = 1.0f;
    p->max_silences = 1;
    p->swap = 1;
    p->arrange = 1.0f;
    for (int k = 0; k < CX_NUM; ++k)
        p->x[k] = (uint8_t)CX_DEFAULT(k);
}

void cut_preset(struct cutter* c, int n) {
    const struct preset* s = &k_preset[((n % NPRESETS) + NPRESETS) % NPRESETS];
    c->preset = ((n % NPRESETS) + NPRESETS) % NPRESETS;
    memcpy(c->p.knob, s->knob, sizeof(s->knob));
    c->p.release_mode = s->release_mode;
    c->p.accel = s->accel;
    c->p.palette_fixed = 0;
}

void cut_set_knob(struct cutter* c, int k, float v) {
    if (k >= 0 && k < CK_NUM)
        c->p.knob[k] = clamp01(v);
}

void cut_set_conductor(struct cutter* c, int on) { c->conductor = !!on; }

void cut_set_phrase(struct cutter* c, int bars, int sections) {
    if (bars > 0 && bars <= CUT_MAX_BARS)
        c->p.phrase_bars = bars;
    if (sections > 0)
        c->p.section_phrases = sections;
}

void cut_set_silences(struct cutter* c, int n) { c->p.max_silences = n < 0 ? -1 : n; }

void cut_set_swap(struct cutter* c, int on) { c->p.swap = !!on; }

void cut_set_arrange(struct cutter* c, float v) { c->p.arrange = clamp01(v); }

static void x_effective(struct cutter* c);
static void rebar(struct cutter* c, int messiaen_on);

/* the rhythm and time pages: the Messiaen knobs from the next phrase, the time page's at the next
   16th. The rhythm page's switch acts from the current bar: off, the phrase's own bars come back
   (as they were before the tala); on, a tala grows from the current bar. */
void cut_set_x(struct cutter* c, int k, int v) {
    if (k < 0 || k >= CX_NUM)
        return;
    const int was = c->p.x[CX_RHYTHM_ON] >= 64;
    c->p.x[k] = (uint8_t)clampi(v, 0, 127);
    if (k == CX_RHYTHM_ON && (v >= 64) != was) {
        x_effective(c);
        rebar(c, v >= 64);
    }
}

static const char* const k_principle[MP_NUM] = {"all",       "dots",    "added values",       "expansion",
                                               "augmentation", "inexact", "chromatic durations", "dissociation",
                                               "greek metres"};
const char* cut_principle_name(int p) { return p >= 0 && p < MP_NUM ? k_principle[p] : "?"; }

static uint16_t bar_pattern(struct cutter* c, float density, float sync);
static void messiaen(struct cutter* c, int b0);
static float wrap01(float x);
static int bar16(const struct cutter* c);
static int phrase16(const struct cutter* c);

/* the rhythmic intensity (the syncopation knob: the bar pattern's intensity number), from the
   current bar on: the phrase's remaining bars get new patterns at once */
void cut_set_intensity(struct cutter* c, float v) {
    v = clamp01(v);
    c->p.knob[CK_SYNCOPATION] = v;
    c->e.knob[CK_SYNCOPATION] = v; /* the conductor leaves it alone */
    if (!c->have_step)
        return;
    const int pos = (int)((c->step / 2) % (uint32_t)phrase16(c));
    for (int b = pos / bar16(c); b < c->e.phrase_bars && b < CUT_MAX_BARS; ++b)
        c->bar_pattern[b] = c->plain_pattern[b] = bar_pattern(c, c->e.knob[CK_DENSITY], v);
    messiaen(c, pos / bar16(c));
}

/* the rhythm page's switch: from the current bar on, the phrase's own bars (off) or a tala grown
   from the current bar (on) */
static void rebar(struct cutter* c, int messiaen_on) {
    if (!c->have_step)
        return;
    const int pos = (int)((c->step / 2) % (uint32_t)phrase16(c));
    for (int b = pos / bar16(c); b < c->e.phrase_bars && b < CUT_MAX_BARS; ++b)
        c->bar_pattern[b] = c->plain_pattern[b];
    if (messiaen_on)
        messiaen(c, pos / bar16(c));
    else
        c->tala_n = c->tala_seed_n = c->tala_nops = 0;
}

void cut_init(struct cutter* c, uint32_t seed) {
    memset(c, 0, sizeof(*c));
    params_default(&c->p);
    cut_preset(c, 1);
    c->e = c->p;
    c->rng_fresh = seed ? seed : 1;
    c->rng_time = (seed ^ 0x5BD1E995u) | 1;
    c->presence_at = c->absence_at = -1;
    c->bpm = 120;
    c->n16 = 16;
    c->last_buf = -1;
    c->last_rate = 1;
    c->held = -1;
}

/* ---- the conductor ------------------------------------------------------------------------ */
enum { CS_GROOVE, CS_BUILD, CS_PEAK, CS_BREAK, CS_NUM };
static const float k_trans[CS_NUM][CS_NUM] = {
    {0.50f, 0.40f, 0.00f, 0.10f}, /* groove -> */
    {0.20f, 0.00f, 0.70f, 0.10f}, /* build  -> */
    {0.50f, 0.00f, 0.10f, 0.40f}, /* peak   -> */
    {0.50f, 0.50f, 0.00f, 0.00f}, /* break  -> */
};

static void conductor_next(struct cutter* c) {
    const float s = c->p.knob[CK_SURPRISE];
    float r = uni(&c->rng_fresh), acc = 0;
    int next = c->cond_state;
    for (int k = 0; k < CS_NUM; ++k) {
        acc += (1 - s) * k_trans[c->cond_state][k] + s * (1.0f / CS_NUM);
        if (r < acc) {
            next = k;
            break;
        }
    }
    c->cond_state = next;
}

/* the rhythm and time pages as they act: a page switched off is at rest, its knobs kept */
static void x_effective(struct cutter* c) {
    memcpy(c->e.x, c->p.x, sizeof(c->e.x));
    for (int k = 0; k < CX_NUM; ++k)
        if (k != CX_RHYTHM_ON && k != CX_TIME_ON && c->p.x[k < 16 ? CX_RHYTHM_ON : CX_TIME_ON] < 64)
            c->e.x[k] = (uint8_t)CX_REST(k);
}

/* what plays: the knobs, through the conductor's section state (q: progress in the section).
   The phrase geometry only changes at a phrase start (geometry = 1). */
static void effective(struct cutter* c, float q, int geometry) {
    const int bpb = c->e.beats_per_bar, pb = c->e.phrase_bars, sp = c->e.section_phrases;
    c->e = c->p;
    x_effective(c);
    if (!geometry && pb > 0) {
        c->e.beats_per_bar = bpb;
        c->e.phrase_bars = pb;
        c->e.section_phrases = sp;
    }
    if (!c->p.palette_fixed)
        palette_of(c->p.knob[CK_CHARACTER], c->e.palette);
    if (!c->conductor)
        return;
    float* k = c->e.knob;
    switch (c->cond_state) {
    case CS_GROOVE:
        k[CK_ENERGY] *= 0.5f;
        k[CK_DENSITY] *= 0.8f;
        break;
    case CS_BUILD:
        k[CK_ENERGY] *= 0.4f + 0.9f * q;
        k[CK_DENSITY] *= 0.8f + 0.6f * q;
        k[CK_BUILD] = 0.8f;
        break;
    case CS_PEAK:
        k[CK_ENERGY] *= 1.3f;
        k[CK_DENSITY] *= 1.2f;
        k[CK_CHARACTER] += 0.25f;
        break;
    case CS_BREAK:
        k[CK_ENERGY] *= 0.6f;
        k[CK_DENSITY] *= 0.4f;
        k[CK_CHARACTER] = 0.5f * k[CK_CHARACTER] + 0.5f;
        c->e.release_mode = CR_DROP;
        break;
    }
    for (int i = 0; i < CK_NUM; ++i)
        k[i] = clamp01(k[i]);
    if (!c->p.palette_fixed)
        palette_of(k[CK_CHARACTER], c->e.palette);
}

/* ---- meter --------------------------------------------------------------------------------- */
static int bar16(const struct cutter* c) { return 4 * c->e.beats_per_bar; }
static int phrase16(const struct cutter* c) { return bar16(c) * c->e.phrase_bars; }

/* Metric stability: sum over the 8th, beat, bar and phrase containing 16th n of how early in the
   unit it sits, weighted by the unit's length; levels: 3 = up to the bar, 4 = up to the phrase */
static float metric(const struct cutter* c, int n, int levels) {
    const int per[4] = {2, 4, bar16(c), phrase16(c)};
    float num = 0, den = 0;
    for (int i = 0; i < levels; ++i) {
        num += (float)(per[i] - n % per[i]);
        den += (float)per[i];
    }
    return den > 0 ? num / den : 1;
}

/* a bar's hits, as the SC pattern generator: an intensity
   number of n bits, randomised within the syncopation knob's step (each of the 128 knob values
   holds 2^n / 128 numbers), its count of ones moved to the density from the low end (the nearest
   number with that many hits), and bit r on the position of metric rank r. The rank of a
   position is its bit reversal (the downbeat 0, the half bar 1, the quarters 2 3,
   then the 8ths, then the 16ths), so low numbers hit the strong positions, high ones the weak. */
static uint16_t bar_pattern(struct cutter* c, float density, float sync) {
    const int n = bar16(c) > 16 ? 16 : bar16(c);
    int nb = 1, mask[16], order[16], rank[16];
    while ((1 << nb) < n)
        ++nb;
    for (int i = 0; i < n; ++i) {
        int m = 0;
        for (int b = 0; b < nb; ++b)
            if ((i >> b) & 1)
                m |= 1 << (nb - 1 - b);
        mask[i] = m;
        order[i] = i;
    }
    for (int i = 1; i < n; ++i) { /* positions by bit reversal (insertion sort) */
        const int v = order[i];
        int j = i;
        for (; j > 0 && mask[order[j - 1]] > mask[v]; --j)
            order[j] = order[j - 1];
        order[j] = v;
    }
    for (int j = 0; j < n; ++j)
        rank[order[j]] = j;
    const float d = clamp01(density * (0.6f + 0.8f * uni(&c->rng_phrase)));
    const int k = (int)(d * (float)n + 0.5f);
    const int step = (int)lrintf(clamp01(sync) * 127.0f);
    uint32_t I = (uint32_t)(((float)step + uni(&c->rng_phrase)) / 128.0f * (float)(1u << n));
    if (I >= (1u << n))
        I = (1u << n) - 1;
    int count = 0;
    for (int b = 0; b < n; ++b)
        count += (int)((I >> b) & 1);
    for (int b = 0; b < n && count != k; ++b) { /* to the density, from the low end */
        const uint32_t bit = 1u << b;
        if (count < k && !(I & bit)) {
            I |= bit;
            ++count;
        } else if (count > k && (I & bit)) {
            I &= ~bit;
            --count;
        }
    }
    uint16_t pat = 0;
    for (int pos = 0; pos < n; ++pos)
        if ((I >> rank[pos]) & 1)
            pat |= (uint16_t)(1u << pos);
    return pat;
}

/* ---- Messiaen's principles (the rhythm page) ------------------------------------------------
 * A tala is a list of durations in 16ths. Its principles of rhythm, as operations on it:
 *   dots             a value gains half of itself (a dot), or a dotted value loses its dot
 *   added values     a short value (one 16th) is added
 *   expansion        one value grows by a 16th and back over four statements (|1,3| |2,3| |3,3| |2,3|)
 *   augmentation     the tala followed by its augmentation (x2) or diminution (/2)
 *   inexact          the same, a 16th too long or too short here and there
 *   chromatic        a run of durations rising or falling by a 16th (|1,2,3,4,5| or back)
 *   dissociation     a value split in two a little too long or short, or values coagulated in one
 *   greek metres     two or three values replaced by a Greek foot (short = u, long = 2u)
 * then non-retrogradable (a palindrome around its central value) and a prime length (the
 * principle of prime numbers: added values or shortened ones until the length is prime). */
struct tala {
    int n;
    uint8_t d[CUT_TALA_MAX];
};
static int tala_len(const struct tala* t) {
    int L = 0;
    for (int i = 0; i < t->n; ++i)
        L += t->d[i];
    return L;
}
static int tala_insert(struct tala* t, int at, int v) {
    if (t->n >= CUT_TALA_MAX)
        return 0;
    for (int i = t->n; i > at; --i)
        t->d[i] = t->d[i - 1];
    t->d[at] = (uint8_t)clampi(v, 1, 48);
    ++t->n;
    return 1;
}
static void tala_remove(struct tala* t, int at) {
    for (int i = at; i + 1 < t->n; ++i)
        t->d[i] = t->d[i + 1];
    --t->n;
}
static int tala_append(struct tala* t, const struct tala* u, int mul, int div, int jitter, uint32_t* r) {
    if (t->n + u->n > CUT_TALA_MAX)
        return 0;
    for (int i = 0; i < u->n; ++i) {
        int v = u->d[i] * mul / div;
        if (jitter && rnd(r, 3) == 0)
            v += rnd(r, 2) ? 1 : -1;
        t->d[t->n++] = (uint8_t)clampi(v, 1, 48);
    }
    return 1;
}

static const uint8_t k_feet[][5] = { /* {count, values}: short 1, long 2 */
    {2, 1, 2},       {2, 2, 1},       {2, 2, 2},       {3, 1, 1, 1},    {3, 2, 1, 1},    {3, 1, 1, 2},
    {3, 1, 2, 1},    {3, 2, 1, 2},    {3, 1, 2, 2},    {3, 2, 2, 1},    {3, 2, 2, 2},    {4, 2, 1, 1, 2},
    {4, 1, 1, 2, 2}, {4, 2, 2, 1, 1}, {4, 2, 1, 1, 1}, {4, 1, 2, 1, 1}, {4, 1, 1, 2, 1}, {4, 1, 1, 1, 2},
    {4, 1, 2, 2, 2},
}; /* iamb, trochee, spondee, tribrach, dactyl, anapest, amphibrach, cretic, bacchius, antibacchius,
      molossus, choriamb, ionics minor and major, the four paeons, an epitrite */
#define NFEET ((int)(sizeof(k_feet) / sizeof(k_feet[0])))

static int principle(struct tala* t, int p, uint32_t* r) {
    struct tala u = *t;
    switch (p) {
    case MP_DOTS: {
        int dotted[CUT_TALA_MAX], nd = 0, plain[CUT_TALA_MAX], np = 0;
        for (int i = 0; i < t->n; ++i) {
            if (t->d[i] % 3 == 0)
                dotted[nd++] = i;
            if (t->d[i] >= 2)
                plain[np++] = i;
        }
        if (nd && (!np || rnd(r, 2))) { /* subtract a dot */
            const int i = dotted[rnd(r, nd)];
            t->d[i] = (uint8_t)(t->d[i] * 2 / 3);
            return 1;
        }
        if (!np)
            return 0;
        const int i = plain[rnd(r, np)]; /* add a dot */
        t->d[i] = (uint8_t)clampi(t->d[i] + t->d[i] / 2, 1, 48);
        return 1;
    }
    case MP_ADDED:
        return tala_insert(t, rnd(r, t->n + 1), 1);
    case MP_EXPAND: { /* t, t with value i + 1, + 2, + 1 */
        const int i = rnd(r, t->n);
        for (int k = 1; k <= 3; ++k) {
            struct tala w = u;
            w.d[i] = (uint8_t)clampi(w.d[i] + (k == 2 ? 2 : 1), 1, 48);
            if (!tala_append(t, &w, 1, 1, 0, r)) {
                *t = u;
                return 0;
            }
        }
        return 1;
    }
    case MP_AUGMENT:
    case MP_INEXACT: {
        int even = 1;
        for (int i = 0; i < t->n; ++i)
            even &= t->d[i] % 2 == 0;
        const int dim = even && rnd(r, 2);
        if (!tala_append(t, &u, dim ? 1 : 2, dim ? 2 : 1, p == MP_INEXACT, r)) {
            *t = u;
            return 0;
        }
        return 1;
    }
    case MP_CHROMATIC: { /* 1, 2, .. k (or back) as long as the tala, the rest on the longest */
        const int L = tala_len(t);
        int k = 1;
        while ((k + 1) * (k + 2) / 2 <= L && k + 1 < CUT_TALA_MAX)
            ++k;
        const int down = rnd(r, 2);
        t->n = k;
        for (int i = 0; i < k; ++i)
            t->d[i] = (uint8_t)(down ? k - i : i + 1);
        t->d[down ? 0 : k - 1] = (uint8_t)clampi(t->d[down ? 0 : k - 1] + L - k * (k + 1) / 2, 1, 48);
        return 1;
    }
    case MP_DISSOCIATE: {
        if (t->n >= 3 && rnd(r, 2)) { /* coagulation: two or three values in one */
            const int m = 2 + rnd(r, 2), i = rnd(r, t->n - m + 1);
            int s = 0;
            for (int k = 0; k < m; ++k)
                s += t->d[i + k];
            for (int k = 1; k < m; ++k)
                tala_remove(t, i + 1);
            t->d[i] = (uint8_t)clampi(s, 1, 48);
            return 1;
        }
        int big[CUT_TALA_MAX], nb = 0;
        for (int i = 0; i < t->n; ++i)
            if (t->d[i] >= 3)
                big[nb++] = i;
        if (!nb || t->n >= CUT_TALA_MAX)
            return 0;
        const int i = big[rnd(r, nb)], v = t->d[i]; /* dissociation: halves, a 16th off */
        const int a = v / 2, b = v - a + (rnd(r, 2) ? 1 : -1);
        t->d[i] = (uint8_t)a;
        return tala_insert(t, i + 1, b < 1 ? 1 : b);
    }
    case MP_GREEK: {
        const int m = t->n >= 3 ? 2 + rnd(r, 2) : t->n, i = rnd(r, t->n - m + 1);
        int s = 0;
        for (int k = 0; k < m; ++k)
            s += t->d[i + k];
        const uint8_t* f = k_feet[rnd(r, NFEET)];
        int fs = 0;
        for (int k = 1; k <= f[0]; ++k)
            fs += f[k];
        const int unit = clampi((s + fs / 2) / fs, 1, 8);
        if (t->n - m + f[0] > CUT_TALA_MAX)
            return 0;
        for (int k = 0; k < m; ++k)
            tala_remove(t, i);
        for (int k = 0; k < f[0]; ++k)
            tala_insert(t, i + k, f[1 + k] * unit);
        return 1;
    }
    default:
        return 0;
    }
}

static const uint8_t k_primes[] = {5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47};
static int is_prime(int n) {
    if (n < 2)
        return 0;
    for (int k = 2; k * k <= n; ++k)
        if (n % k == 0)
            return 0;
    return 1;
}

/* the phrase's rhythm from bar b0 on: the tala grown from bar b0's hits, laid over the phrase */
static void messiaen(struct cutter* c, int b0) {
    const int ops = (int)lrintf((float)c->e.x[CX_COMPLEXITY] * 6.0f / 127.0f);
    c->tala_n = c->tala_seed_n = c->tala_nops = 0;
    if (ops <= 0)
        return;
    const int B = bar16(c), P = phrase16(c);
    if (B > 16 || b0 >= c->e.phrase_bars || b0 >= CUT_MAX_BARS)
        return;
    /* the seed: the bar's durations, the last one wrapping to its first hit */
    const uint16_t pat = c->bar_pattern[b0];
    int on[16], no = 0;
    for (int i = 0; i < B; ++i)
        if ((pat >> i) & 1)
            on[no++] = i;
    struct tala t = {0, {0}};
    if (!no) {
        on[no++] = 0;
        t.d[t.n++] = (uint8_t)B;
    } else
        for (int k = 0; k < no; ++k)
            t.d[t.n++] = (uint8_t)(k + 1 < no ? on[k + 1] - on[k] : B - on[k] + on[0]);
    c->tala_seed_n = t.n;
    memcpy(c->tala_seed, t.d, (size_t)t.n);
    uint32_t* r = &c->rng_phrase;
    const int set = clampi(c->e.x[CX_PRINCIPLES] * MP_NUM / 128, 0, MP_NUM - 1);
    for (int k = 0; k < ops; ++k) {
        const int p = set == MP_ALL ? 1 + rnd(r, MP_NUM - 1) : set;
        if (principle(&t, p, r) && c->tala_nops < 8)
            c->tala_ops[c->tala_nops++] = p;
    }
    int mirrored = 0;
    if (uni(r) * 127.0f < (float)c->e.x[CX_MIRROR]) { /* non-retrogradable: t + its retrograde */
        if (2 * t.n - 1 > CUT_TALA_MAX)
            t.n = (CUT_TALA_MAX + 1) / 2;
        for (int i = t.n - 2; i >= 0; --i)
            t.d[t.n++] = t.d[i];
        mirrored = 1;
    }
    const int cyc = clampi(c->e.x[CX_CYCLE] * 15 / 128, 0, 14);
    if (cyc) { /* prime numbers: the next prime, or the one asked for */
        int target = cyc == 1 ? tala_len(&t) : k_primes[cyc - 2];
        while (cyc == 1 && !is_prime(target))
            ++target;
        int L = tala_len(&t);
        if (mirrored) { /* the central value and the mirrored pairs: still non-retrogradable */
            const int m = t.n / 2;
            for (int i = 0; L < target && i < 4 * CUT_TALA_MAX; ++i) {
                if (target - L >= 2 && t.d[m] >= 48 && m > 0) { /* a pair a 16th longer */
                    const int k = rnd(r, m);
                    ++t.d[k], ++t.d[t.n - 1 - k];
                    L += 2;
                } else {
                    const int add = clampi(target - L, 0, 48 - t.d[m]);
                    if (!add)
                        break;
                    t.d[m] = (uint8_t)(t.d[m] + add);
                    L += add;
                }
            }
            for (int i = 0; L > target && i < 8 * CUT_TALA_MAX; ++i) {
                const int mm = t.n / 2;
                int k = -1;
                for (int j = 0; j < mm; ++j)
                    if (t.d[j] > 1 && (k < 0 || t.d[j] > t.d[k]))
                        k = j;
                if (L - target >= 2 && k >= 0) { /* a pair a 16th shorter */
                    --t.d[k], --t.d[t.n - 1 - k];
                    L -= 2;
                } else if (L - target >= 2 && t.n >= 3) { /* only 1s around: the pair by the centre out */
                    tala_remove(&t, mm + 1);
                    tala_remove(&t, mm - 1);
                    L -= 2;
                } else if (t.d[mm] > 1) {
                    --t.d[mm];
                    --L;
                } else if (k >= 0) { /* one over, the centre at 1: a pair shorter, the centre longer */
                    --t.d[k], --t.d[t.n - 1 - k];
                    ++t.d[mm];
                    --L;
                } else if (t.n >= 3) {
                    tala_remove(&t, mm + 1);
                    tala_remove(&t, mm - 1);
                    ++t.d[(t.n) / 2];
                    --L;
                } else
                    break;
            }
        } else {
            while (L < target) { /* added values (or a value lengthened when the tala is full) */
                if (!tala_insert(&t, rnd(r, t.n + 1), 1)) {
                    const int k = rnd(r, t.n);
                    if (t.d[k] >= 48)
                        break;
                    ++t.d[k];
                }
                ++L;
            }
            while (L > target) { /* the longest value shortened, or a 16th taken out */
                int m = 0;
                for (int i = 1; i < t.n; ++i)
                    if (t.d[i] > t.d[m])
                        m = i;
                if (t.d[m] > 1)
                    --t.d[m];
                else if (t.n > 1)
                    tala_remove(&t, m);
                else
                    break;
                --L;
            }
        }
    }
    c->tala_n = t.n;
    memcpy(c->tala, t.d, (size_t)t.n);
    /* laid over the phrase from the seed's first hit, across the bar lines */
    for (int b = b0; b < c->e.phrase_bars && b < CUT_MAX_BARS; ++b)
        c->bar_pattern[b] = 0;
    int pos = b0 * B + on[0], i = 0;
    c->tala_at = pos;
    if (tala_len(&t) <= 0)
        return;
    while (pos < P) {
        const int b = pos / B;
        if (b < CUT_MAX_BARS)
            c->bar_pattern[b] |= (uint16_t)(1u << (pos % B));
        pos += t.d[i];
        i = (i + 1) % t.n;
    }
}

/* ---- heard time (the time page) ------------------------------------------------------------
 * What was heard, 16th by 16th, in a ring: per 16th heard or not, a cut (a hit) or not, a faint
 * event, the move, where it read. A take is a phrase as it was played. The page reads it back:
 *   haunt     the take d phrases back pulls this one's choices to its own (hit or not, the move,
 *             where it read), silently: no sound of its own
 *   forecast  p(a hit) per 16th from the history: a long-term model (the same 16th in the kept
 *             takes) and a short-term one (this take's bars so far), each a KT estimate, combined
 *             by their certainty as IDyOM does; 0..63 betrays it, 65..127 fulfils it, each 16th as
 *             likely as the model is sure of its side (|2p - 1|). 16ths a move ran over (busy)
 *             aren't choices: the models skip them, the haunt too
 *   ghosts    the old take's hits where this one has none, faint
 *   pre-echo  a hit the forecast expects, faint, on the 16th before it
 *   eerie     presence: the phrase's surest hit left out; absence: a faint event where it is
 *             surest of none (the sound of the surest hit)
 *   weird     rarely a hit from a sample further away in the bank
 *   agent     a rule (one move every k 16ths, k = 3 5 6 7) that visits for 1 .. 4 phrases, leaves
 * Everything stays on the 16th grid, at rate 1 where the moves don't say otherwise. At rest (all 0,
 * the memory and the forecast 64) none of it acts and the time page's dice aren't drawn. */
#define FAINT 0.4f /* the faint events' level */

static float xk(const struct cutter* c, int k) { return (float)c->e.x[k] / 127.0f; }
static int kept(const struct cutter* c) { return 1 + c->e.x[CX_HEARD] * 15 / 127; }
static int take_len_now(const struct cutter* c) { return c->take_live ? c->take_len[(c->takes - 1) % CUT_TAKES] : 0; }

static void take_begin(struct cutter* c) {
    if (c->take_live)
        c->h_at += c->take_len[(c->takes - 1) % CUT_TAKES];
    c->take_live = c->owner && c->playing;
    if (!c->take_live)
        return;
    const int P = phrase16(c), L = P < CUT_HEARD ? P : CUT_HEARD;
    for (int i = 0; i < L; ++i)
        c->h_kind[(c->h_at + (uint32_t)i) % CUT_HEARD] = 0;
    c->take_at[c->takes % CUT_TAKES] = c->h_at;
    c->take_len[c->takes % CUT_TAKES] = (uint16_t)L;
    ++c->takes;
}

/* the take d phrases back (1: the last one): where it starts in the ring and its length; 0 when
   there is none or the ring has written over it */
static int take_back(const struct cutter* c, int d, uint32_t* at, int* len) {
    if (!c->take_live || d < 1 || d >= CUT_TAKES || (uint32_t)d >= c->takes)
        return 0;
    const uint32_t t = c->takes - 1 - (uint32_t)d;
    *at = c->take_at[t % CUT_TAKES];
    *len = c->take_len[t % CUT_TAKES];
    return *len > 0 && c->h_at + (uint32_t)take_len_now(c) - *at <= CUT_HEARD;
}
static int heard_at(const struct cutter* c, uint32_t at, int len, int n) {
    return c->h_kind[(at + (uint32_t)(n % len)) % CUT_HEARD];
}
static float heard_pos(const struct cutter* c, uint32_t at, int len, int n) {
    return (float)c->h_pos[(at + (uint32_t)(n % len)) % CUT_HEARD] * (1.0f / 65536.0f);
}

/* 16th n of this take as heard: CH_* | the move, where it read; the ring index, -1 if not kept */
static int mark(struct cutter* c, int n, int kind, float pos) {
    if (!c->take_live)
        take_begin(c); /* the cutter came in mid-phrase: a take from here */
    if (!c->take_live || n < 0 || n >= take_len_now(c))
        return -1;
    const int i = (int)((c->h_at + (uint32_t)n) % CUT_HEARD);
    c->h_kind[i] = (uint8_t)(CH_HEARD | kind);
    c->h_pos[i] = (uint16_t)((uint32_t)lrintf(wrap01(pos) * 65536.0f) & 0xFFFFu);
    return i;
}

static float entropy2(float p) { return p <= 0 || p >= 1 ? 0 : -(p * log2f(p) + (1 - p) * log2f(1 - p)); }

/* p(a hit on the 16th n of this phrase) and its certainty (1 - its entropy) */
static float forecast(const struct cutter* c, int n, int long_only, float* cert) {
    float hl = 0, tl = 0, hs = 0, ts = 0;
    const int K = kept(c);
    for (int d = 1; d <= K; ++d) {
        uint32_t at;
        int len;
        if (!take_back(c, d, &at, &len))
            break;
        const int k = heard_at(c, at, len, n);
        if ((k & (CH_HEARD | CH_BUSY)) == CH_HEARD)
            tl += 1, hl += (k & CH_HIT) ? 1.0f : 0.0f;
    }
    if (!long_only && c->take_live) /* this take's bars so far, at the same place in the bar */
        for (int m = n - bar16(c); m >= 0; m -= bar16(c))
            if (m < take_len_now(c)) {
                const int k = c->h_kind[(c->h_at + (uint32_t)m) % CUT_HEARD];
                if ((k & (CH_HEARD | CH_BUSY)) == CH_HEARD)
                    ts += 1, hs += (k & CH_HIT) ? 1.0f : 0.0f;
            }
    const float pl = (hl + 0.5f) / (tl + 1), ps = (hs + 0.5f) / (ts + 1);
    const float wl = tl > 0 ? 1 / (entropy2(pl) + 0.05f) : 0, ws = ts > 0 ? 1 / (entropy2(ps) + 0.05f) : 0;
    const float p = wl + ws > 0 ? (wl * pl + ws * ps) / (wl + ws) : 0.5f;
    if (cert)
        *cert = 1 - entropy2(p);
    return p;
}

static int in_release_at(const struct cutter* c, int n) {
    const float rel = c->e.knob[CK_RELEASE] * 0.5f;
    return rel > 0 && (float)n / (float)phrase16(c) >= 1 - rel;
}

/* at the phrase's start: where the eerie acts (from the long-term model: this take has no bars
   yet). Presence: the planned hit the history is surest of; absence: the 16th it is surest has none. */
static void plan_eerie(struct cutter* c) {
    c->presence_at = c->absence_at = -1;
    if (!c->take_live || (!c->e.x[CX_PRESENCE] && !c->e.x[CX_ABSENCE]))
        return;
    const int P = phrase16(c) < CUT_HEARD ? phrase16(c) : CUT_HEARD, B = bar16(c);
    int hit_n = -1, none_n = -1, hit_ties = 0, none_ties = 0;
    float hit_c = 0, none_c = 0;
    for (int n = 0; n < P; ++n) {
        if (in_release_at(c, n))
            break;
        float cert;
        const float p = forecast(c, n, 1, &cert);
        const int planned = n == 0 || ((c->bar_pattern[(n / B) % CUT_MAX_BARS] >> ((n % B) & 15)) & 1);
        if (planned && p > 0.5f) {
            if (cert > hit_c + 1e-4f)
                hit_c = cert, hit_n = n, hit_ties = 1;
            else if (cert > hit_c - 1e-4f && rnd(&c->rng_time, ++hit_ties) == 0)
                hit_n = n;
        } else if (!planned && p < 0.5f) {
            if (cert > none_c + 1e-4f)
                none_c = cert, none_n = n, none_ties = 1;
            else if (cert > none_c - 1e-4f && rnd(&c->rng_time, ++none_ties) == 0)
                none_n = n;
        }
    }
    if (c->e.x[CX_PRESENCE] && hit_n >= 0 && uni(&c->rng_time) < xk(c, CX_PRESENCE) * hit_c)
        c->presence_at = hit_n;
    if (c->e.x[CX_ABSENCE] && none_n >= 0 && uni(&c->rng_time) < xk(c, CX_ABSENCE) * none_c) {
        c->absence_at = none_n;
        uint32_t at;
        int len;
        const int L = c->n16 > 0 ? c->n16 : 16, src = hit_n >= 0 ? hit_n : 0;
        c->absence_pos = take_back(c, 1, &at, &len) && (heard_at(c, at, len, src) & CH_HEARD)
                             ? heard_pos(c, at, len, src)
                             : (float)(src % L) / (float)L;
    }
}

/* the departed agent: a rule (one move every k 16ths) arrives now and then, stays 1 .. 4 phrases
   and leaves; a phrase at least goes by before the next one */
static void agent_phrase(struct cutter* c) {
    if (c->agent.on) {
        if (--c->agent.phrases <= 0)
            c->agent.on = 0;
        return;
    }
    if (!c->e.x[CX_AGENT] || uni(&c->rng_time) >= 0.5f * xk(c, CX_AGENT))
        return;
    static const uint8_t periods[] = {3, 5, 6, 7};
    static const uint8_t moves[] = {M_NUDGE, M_JUMP, M_SCAN, M_REPEAT, M_STAB, M_SWAP, M_DROP};
    c->agent.on = 1;
    c->agent.period = periods[rnd(&c->rng_time, 4)];
    c->agent.phase = rnd(&c->rng_time, c->agent.period);
    c->agent.move = moves[rnd(&c->rng_time, 7)];
    c->agent.phrases = 1 + rnd(&c->rng_time, 4);
    c->agent.r4 = uni(&c->rng_time);
    c->agent.r5 = uni(&c->rng_time);
    ++c->stats_time[CT_ARRIVE];
}

static const char* const k_time_stat[CT_NUM] = {"haunted", "fulfilled", "betrayed", "ghosts", "pre-echoes",
                                                "presence", "absence", "weird", "agent", "arrivals"};
const char* cut_time_stat_name(int k) { return k >= 0 && k < CT_NUM ? k_time_stat[k] : "?"; }

static void new_phrase(struct cutter* c) {
    const int sp = c->e.section_phrases > 0 ? c->e.section_phrases : 4;
    const int section_start = c->phrase_idx % (uint32_t)sp == 0;
    if (section_start && c->conductor)
        conductor_next(c);
    effective(c, 0, 1);
    const float m = c->e.knob[CK_MEMORY];
    const float keep = section_start ? m * m : m;
    if (!c->phrase_seed || uni(&c->rng_fresh) >= keep)
        c->phrase_seed = xs(&c->rng_fresh) | 1;
    c->rng_phrase = c->phrase_seed;
    for (int b = 0; b < c->e.phrase_bars && b < CUT_MAX_BARS; ++b)
        c->bar_pattern[b] = c->plain_pattern[b] = bar_pattern(c, c->e.knob[CK_DENSITY], c->e.knob[CK_SYNCOPATION]);
    messiaen(c, 0);
    c->silences = 0;
    take_begin(c);
    agent_phrase(c);
    plan_eerie(c);
}

/* one more silence (drop, staccato gap) in this phrase? The release's drop keeps one for itself. */
static int silence_ok(const struct cutter* c, int at_release) {
    const int max = c->e.max_silences, P = phrase16(c);
    const int reserve = !at_release && c->e.release_mode == CR_DROP &&
                        (float)(P - 1) / (float)P >= 1 - c->e.knob[CK_RELEASE] * 0.5f; /* a release step */
    return max < 0 || c->silences + reserve < max;
}

/* ---- the base arrangement ------------------------------------------------------------------
 * The SC cutters' arrangement: every hit reads from
 *   pos = (progress + bar offset + stability) rounded to 1/16 of the buffer
 * instead of where the loop would be, so the loop's own pieces come in a new order and the cuts
 * act on that. s counts 32nds from the start; the SC step index is s mod 512 (16 bars).
 * progress = index / 128 sweeps the buffer once every 4 bars; the offset (cycle / 8, rounded to
 * quarters) moves on by a quarter of the buffer about every second 16-bar cycle; stability =
 * stability(index, 7) * stability(cycle mod 2, 4), how early the step sits in each unit
 * from the 16th to the 4 bars: a sum of saws at those scales. */
static float wrap01(float x) { return x - floorf(x); }

static float stability_sc(uint32_t num, int max_pow) { /* the SC metric stability */
    uint32_t v = 0;
    for (int i = 0; i < max_pow; ++i) {
        const uint32_t pw = 2u << i;
        v += pw - num % pw;
    }
    return (float)v / (float)(2u << max_pow);
}

static float arranged(uint32_t s) {
    const uint32_t index = s % 512u, cycle = s / 512u;
    const float progress = (float)index / 128.0f;
    const float offset = floorf((float)cycle * 0.5f + 0.5f) * 0.25f; /* (cycle / 8).round(0.25) */
    const float st = stability_sc(index, 7) * stability_sc(cycle % 2u, 4);
    return wrap01(floorf((progress + offset + st) * 16.0f + 0.5f) / 16.0f);
}

/* ---- output -------------------------------------------------------------------------------- */
static struct cut_frame* frame_at(struct cutter* c, float delay) {
    if (c->nq >= CUT_QUEUE)
        return 0;
    struct cut_frame* f = &c->q[c->nq++];
    f->due = c->now + delay;
    f->seq = c->seq++;
    f->slot = (uint8_t)c->slot;
    f->n = 0;
    return f;
}
static void ev(struct cut_frame* f, int pid, int32_t v) {
    if (f && f->n < CUT_MAX_EV) {
        const struct smp_event e = {EV_RAW_PARAM, 0, f->slot, (uint8_t)pid, v};
        f->ev[f->n++] = e;
    }
}
static int32_t q16(float x) { return (int32_t)lrintf(x * 65536.0f); }
static void trig_at(struct cut_frame* f, float pos) {
    ev(f, P_POS, (int32_t)(wrap01(pos) * 1073741824.0f));
    ev(f, P_TRIG, 0);
    ev(f, P_POS, -1); /* Latch(pos, trig): the playhead runs on from there */
}

#define AMP 1.0f   /* unity, every hit */
/* one hit: buffer, volume, speeds, stutter, gate hold, then the position + trigger. The gate
   length is the drum page's (MIDI): it sets how long each cut sounds. hold 1 keeps the gate open
   through a move that runs for a while without new triggers (a stutter's retriggers, a freeze,
   a tape stop); the next hit (its return) lets it go again. */
static struct cut_frame* hit(struct cutter* c, float delay, int buf, float amp, float rate, float pitch, int repeats,
                             float interval, float pos, int hold) {
    struct cut_frame* f = frame_at(c, delay);
    if (!f)
        return 0;
    if (buf != c->last_buf) {
        ev(f, P_BUFNUM, buf);
        c->last_buf = buf;
    }
    ev(f, P_AMP, q16(amp));
    ev(f, P_RATE, q16(rate));
    ev(f, P_PITCH, q16(pitch));
    ev(f, P_REPEATS, repeats);
    if (repeats)
        ev(f, P_INTERVAL, q16(interval > 0.25f ? 0.25f : interval));
    if (hold != c->held) {
        ev(f, P_ENVHOLD, hold);
        c->held = hold;
    }
    trig_at(f, pos);
    c->last_rate = rate;
    return f;
}

static int choose_move(const struct cutter* c, float d, float r) {
    const float sigma = 0.15f + 0.20f * c->e.knob[CK_SURPRISE];
    const int quiet_ok = silence_ok(c, 0);
    float w[CUT_NMOVES], sum = 0;
    for (int m = 0; m < M_ONE; ++m) {
        const float x = (k_move[m].dis - d) / sigma;
        const float fam = k_move[m].fam < 0 ? 1.0f : c->e.palette[k_move[m].fam];
        const int off = ((m == M_DROP || m == M_STAB) && !quiet_ok) || (m == M_SWAP && !c->e.swap);
        sum += w[m] = off ? 0 : fam * expf(-x * x);
    }
    float acc = 0;
    for (int m = 0; m < M_ONE; ++m) {
        acc += w[m];
        if (r * sum < acc)
            return m;
    }
    return M_STRAIGHT;
}

/* the 16th n of the phrase (with its 32nd step for timing) */
static void sixteenth(struct cutter* c, uint32_t s, int n, int emit) {
    float r[NDRAW];
    const float mut = 0.15f * (1 - c->e.knob[CK_MEMORY]);
    const int P = phrase16(c);
    const float p = (float)n / (float)P;
    const int sp = c->e.section_phrases > 0 ? c->e.section_phrases : 4;
    const float q = ((float)(c->phrase_idx % (uint32_t)sp) + p) / (float)sp;
    effective(c, q, 0);
    const float ex = powf(2.0f, (c->e.knob[CK_BUILD] - 0.5f) * 4.0f);
    const float T = clamp01(0.75f * powf(p, ex) + 0.25f * powf(q, ex));
    for (int i = 0; i < NDRAW; ++i) { /* same count every 16th */
        float v = uni(&c->rng_phrase);
        if (uni(&c->rng_fresh) < mut * (0.5f + T))
            v = uni(&c->rng_fresh);
        r[i] = v;
    }
    if (!emit || !c->owner || !c->playing)
        return;
    const float beat = 60.0f / (c->bpm > 1 ? c->bpm : 120);
    const float s16 = beat / 4;
    const int L = c->n16 > 0 ? c->n16 : 16;
    const float natural = (float)(n % L) / (float)L;
    const float g16 = 1.0f / (float)L;
    /* the base: the arrangement for this step, or (arrange below 1) the loop's own position */
    const int arr = r[9] < c->e.arrange;
    float base = arr ? arranged(s) : natural;
    mark(c, n, 0, base); /* heard: no cut, unless one follows */
    const float w = metric(c, n, 4);
    const float rel = c->e.knob[CK_RELEASE] * 0.5f;
    const int in_release = rel > 0 && p >= 1 - rel;
    const int release_start = in_release && (n == 0 || (float)(n - 1) / (float)P < 1 - rel);
    int buf = c->e.base_buf;

    if (n == 0) { /* the phrase starts: on the base again, everything reset */
        c->busy_until = 0;
        c->resume = 0;
        if (c->presence_at == 0 && c->e.x[CX_PRESENCE] && silence_ok(c, 0)) { /* eerie: the one left out */
            ev(frame_at(c, 0), P_GATEOFF, 0);
            ++c->silences;
            ++c->stats_time[CT_PRESENCE];
            c->busy_until = c->now + 0.5f * s16;
            c->resume = 1;
            return;
        }
        hit(c, 0, buf, AMP, 1, 1, 0, 0, base, 0);
        mark(c, n, CH_HIT | M_ONE, base);
        ++c->stats_hits[M_ONE];
        return;
    }
    if (c->now < c->busy_until) {
        mark(c, n, CH_BUSY, base); /* not a choice: the move runs on */
        return;
    }
    const int resume = c->resume; /* after a stutter or a silence: the base again */
    c->resume = 0;
    if (in_release) {
        if (c->e.release_mode == CR_DROP && release_start && silence_ok(c, 1)) {
            ev(frame_at(c, 0), P_GATEOFF, 0);
            ++c->silences;
            ++c->stats_hits[M_DROP];
            return; /* drop: silence till the one */
        }
        if (c->e.release_mode != CR_FILL) { /* run (or no drop): the loop plays on from here, its
                                               gate held open till the phrase's one (the drum
                                               page's gate would close it after the last hit) */
            if (resume || c->held != 1)
                hit(c, 0, buf, AMP, 1, 1, 0, 0, base, 1);
            return;
        }
        if (c->e.swap)
            buf += 1; /* fill: the next sample, rolled */
    }
    const int bar = (n / bar16(c)) % CUT_MAX_BARS;
    const int in_bar = n % bar16(c);
    int is_hit = (c->bar_pattern[bar] >> (in_bar & 15)) & 1;
    if (in_release && c->e.release_mode == CR_FILL)
        is_hit = is_hit || r[1] < 0.5f;

    /* the time page: the old take's pull, the forecast's, a visiting rule, the eerie */
    int forced = -1, agent = 0;
    float old_pos = -1;
    uint32_t oat = 0;
    int olen = 0;
    const int have_old =
        !in_release && take_back(c, clampi(1 + c->e.x[CX_DISTANCE] * 15 / 127, 1, kept(c)), &oat, &olen);
    const int old = have_old ? heard_at(c, oat, olen, n) : 0;
    if (!in_release) {
        if ((old & (CH_HEARD | CH_BUSY)) == CH_HEARD && c->e.x[CX_HAUNT] && uni(&c->rng_time) < xk(c, CX_HAUNT)) {
            is_hit = (old & CH_HIT) != 0;
            if (is_hit) {
                forced = old & CH_MOVE;
                old_pos = heard_pos(c, oat, olen, n);
            }
            ++c->stats_time[CT_HAUNT];
        }
        const float f = clampi(c->e.x[CX_FORECAST] - 64, -63, 63) / 63.0f;
        if (f != 0) {
            float cert;
            const float pf = forecast(c, n, 0, &cert);
            c->fc_p = pf, c->fc_c = cert;
            if (uni(&c->rng_time) < fabsf(f) * fabsf(2 * pf - 1)) { /* as sure as it is of the side */
                const int want = f > 0 ? pf > 0.5f : pf < 0.5f;
                if (want != is_hit) {
                    is_hit = want;
                    forced = -1, old_pos = -1;
                    ++c->stats_time[f > 0 ? CT_FULFIL : CT_BETRAY];
                }
            }
        }
        if (c->agent.on && !c->e.x[CX_AGENT]) /* knob 0 or the page off: it leaves at once */
            c->agent.on = 0;
        if (c->agent.on && (n - c->agent.phase) % c->agent.period == 0 && n >= c->agent.phase) {
            is_hit = 1, agent = 1;
            forced = c->agent.move, old_pos = -1;
            ++c->stats_time[CT_AGENT];
        }
        if (n == c->presence_at && c->e.x[CX_PRESENCE] && is_hit && silence_ok(c, 0)) { /* eerie: the surest hit left out */
            ev(frame_at(c, 0), P_GATEOFF, 0);
            ++c->silences;
            ++c->stats_time[CT_PRESENCE];
            c->busy_until = c->now + 0.5f * s16;
            c->resume = 1;
            return;
        }
    }
    if (!is_hit) {
        if (!in_release) { /* faint events: eerie absence, a ghost, a pre-echo */
            float at = -1;
            int what = -1;
            if (n == c->absence_at && c->e.x[CX_ABSENCE])
                at = c->absence_pos, what = CT_ABSENCE;
            else if ((old & CH_HIT) && c->e.x[CX_GHOSTS] && uni(&c->rng_time) < xk(c, CX_GHOSTS))
                at = heard_pos(c, oat, olen, n), what = CT_GHOST;
            else if (c->e.x[CX_PREECHO] && n + 1 < P && !in_release_at(c, n + 1)) {
                float cert;
                const float pn = forecast(c, n + 1, 0, &cert);
                if (pn > 0.5f && uni(&c->rng_time) < xk(c, CX_PREECHO) * (2 * pn - 1))
                    at = arr ? arranged(s + 2) : natural + g16, what = CT_PREECHO;
            }
            if (what >= 0) {
                hit(c, 0, buf, FAINT, 1, 1, 0, 0, at, 0);
                mark(c, n, CH_FAINT, at);
                ++c->stats_time[what];
                c->resume = 1; /* the loop again, at its level, on the next 16th */
                return;
            }
        }
        if (resume)
            hit(c, 0, buf, AMP, 1, 1, 0, 0, base, 0);
        return;
    }

    /* tension and metric weakness both in [0, 1] and multiplied: the square root keeps a weak
       position late in the phrase in the upper half; anchor 0.5 = (1 - w) as it is */
    float d = powf(c->e.knob[CK_ENERGY], 0.7f) * sqrtf(T * powf(1 - w, c->e.knob[CK_ANCHOR] * 2.0f));
    if (in_release && c->e.release_mode == CR_FILL && d < 0.5f)
        d = 0.5f;
    d = clamp01(d);
    int m = choose_move(c, d, r[2]);
    if (forced >= 0) { /* the haunting take's move, or the agent's, where it may */
        m = forced;
        if (m == M_ONE || ((m == M_DROP || m == M_STAB) && !silence_ok(c, 0)) || (m == M_SWAP && !c->e.swap))
            m = agent ? M_JUMP : M_STRAIGHT;
    }
    if (agent) /* the rule's shape stays the same on each visit */
        r[4] = c->agent.r4, r[5] = c->agent.r5;
    if (in_release && c->e.release_mode == CR_FILL && (m < M_REPEAT || m == M_DROP))
        m = r[3] < 0.5f ? M_REPEAT : M_RATCHET;
    ++c->stats_hits[m];
    if (old_pos >= 0) /* the moves act on where the old take read */
        base = old_pos;
    const int hi = mark(c, n, CH_HIT | m, base);
    if (!in_release && c->e.x[CX_WEIRD] && uni(&c->rng_time) < 0.125f * xk(c, CX_WEIRD)) {
        const int k = 3 + rnd(&c->rng_time, 6); /* a sample from elsewhere in the bank, once */
        buf = c->e.base_buf + (uni(&c->rng_time) < 0.5f ? -k : k);
        if (buf < 0)
            buf = -buf;
        c->resume = 1;
        ++c->stats_time[CT_WEIRD];
    }
    float pos = base, rate = 1, pitch = 1, stab = 0;

    switch (m) {
    case M_STRAIGHT:
        break;
    case M_NUDGE: {
        const int k = 1 + (int)(r[4] * 2);
        pos = base + (float)(r[5] < 0.5f ? -k : k) * g16;
        break;
    }
    case M_JUMP: {
        const int grid = w > 0.5f ? 4 : w > 0.25f ? 2 : 1;
        const int span = 1 + (int)(d * (float)L / (float)(2 * grid));
        const int k = 1 + (int)(r[4] * (float)span);
        pos = base + (float)((r[5] < 0.5f ? -k : k) * grid) * g16;
        break;
    }
    case M_SCAN: { /* a bigger jump within the arrangement: where it reads 1 .. 4 beats away */
        const int k = (1 + (int)(r[4] * (1 + d * 3))) * (r[5] < 0.5f ? -1 : 1);
        const int64_t at = (int64_t)s + 8 * k;
        pos = arranged(at < 0 ? 0u : (uint32_t)at);
        break;
    }
    case M_REPEAT: {
        static const float divs[] = {4, 6, 8, 3, 12};
        const float interval = beat / divs[(int)(r[4] * 5) % 5];
        const int reps = 1 + (int)(d * 6);
        hit(c, 0, buf, AMP, 1, 1, reps, interval, base, 1); /* the retriggers don't reopen the gate */
        c->busy_until = c->now + (float)reps * interval;
        c->resume = 1;
        return;
    }
    case M_STAB: /* staccato: the gate closes early this time */
        stab = s16 * (0.5f + r[4]);
        break;
    case M_PITCH: {
        static const float ratios[] = {1.335f, 0.75f, 1.5f, 0.667f, 2.0f, 0.5f};
        const int span = 1 + (int)(d * 5);
        pitch = ratios[(int)(r[4] * (float)span) % 6];
        break;
    }
    case M_SWAP:
        buf += (r[4] < 0.5f ? -1 : 1) * (1 + (int)(r[5] * 2));
        if (buf < 0)
            buf = -buf;
        break;
    case M_RATCHET: { /* the SC cutters: n = 6..36 retriggers at repeatDur / (1 + k), tape tail */
        static const float divs[] = {18, 24, 16, 16, 8, 6, 3, 9, 12};
        const float rd = beat / divs[(int)(r[4] * 9) % 9];
        int n_rep = 6 * (1 + (int)(r[5] * (1 + d * 5)));
        float t = 0;
        const float slow = r[6] < (1 - w) * 0.6f ? (r[7] < 0.5f ? 0.1f : 0.01f + 0.05f * r[8]) : 1;
        for (int k = 0; k < n_rep && t < 2 * beat; ++k) {
            hit(c, t, buf, AMP, k > 10 ? slow : 1, 1, 0, 0, base, 0);
            t += rd / (1 + c->e.accel * (float)k);
        }
        c->busy_until = c->now + t;
        c->resume = 1;
        return;
    }
    case M_HALF:
        rate = 0.5f;
        break;
    case M_REVERSE:
        rate = -1;
        pos = base + g16;
        break;
    case M_FREEZE:
    case M_TAPESTOP: {
        const int len = 1 + (int)(r[4] * (1 + d * 3)); /* 16ths */
        if (m == M_FREEZE) /* both hold the gate open until they return */
            hit(c, 0, buf, AMP, 0, 1, 0, 0, base, 1);
        else
            for (int k = 0; k < 8; ++k) {
                const float x = 1 - (float)k / 8;
                struct cut_frame* f = k ? frame_at(c, (float)k * (float)len * s16 / 8) : 0;
                if (!k)
                    hit(c, 0, buf, AMP, 1, 1, 0, 0, base, 1);
                else
                    ev(f, P_RATE, q16(0.02f + 0.98f * x * x));
            }
        /* back on the base, where it is for that step */
        hit(c, (float)len * s16, buf, AMP, 1, 1, 0, 0, arr ? arranged(s + 2u * (uint32_t)len) : natural + (float)len * g16, 0);
        c->busy_until = c->now + (float)len * s16;
        return;
    }
    case M_DROP: { /* 1 .. 4 16ths of silence, then the loop again */
        const int len = 1 + (int)(r[4] * (1 + d * 3));
        ev(frame_at(c, 0), P_GATEOFF, 0);
        ++c->silences;
        c->busy_until = c->now + ((float)len - 0.5f) * s16;
        c->resume = 1;
        return;
    }
    }
    if (old_pos >= 0 && m <= M_SCAN) /* straight, nudge, jump, scan: exactly where it read */
        pos = old_pos;
    if (hi >= 0 && m <= M_SCAN)
        c->h_pos[hi] = (uint16_t)((uint32_t)lrintf(wrap01(pos) * 65536.0f) & 0xFFFFu);
    hit(c, 0, buf, AMP, rate, pitch, 0, 0, pos, 0);
    if (stab > 0) {
        ev(frame_at(c, stab), P_GATEOFF, 0);
        ++c->silences;
        c->busy_until = c->now + stab;
        c->resume = 1;
    }
}

static void step32(struct cutter* c, uint32_t s, int emit) {
    const uint32_t P32 = (uint32_t)phrase16(c) * 2;
    if (s % P32 == 0 || !c->have_step) {
        c->phrase_idx = s / P32;
        new_phrase(c);
    }
    c->have_step = 1;
    if (s & 1)
        return;
    sixteenth(c, s, (int)((s % P32) / 2), emit);
}

/* ---- from the FPGA ------------------------------------------------------------------------- */
static void owner_base(struct cutter* c) {
    struct cut_frame* f = frame_at(c, 0);
    ev(f, P_AMP, 65536); /* unity */
    ev(f, P_ENVHOLD, 0);
    c->held = 0;
    ev(f, P_BGADVANCE, 0);
    ev(f, P_REPEATS, 0);
    c->last_buf = -1;
}

void cut_rx(struct cutter* c, const struct smp_event* e) {
    switch (e->type) {
    case EV_TICK: {
        const uint32_t s = (uint32_t)e->value;
        c->playing = e->a & 1;
        if (c->have_step && s > c->step + 1 && s - c->step < 64) /* lost ticks: catch up quietly */
            for (uint32_t k = c->step + 1; k < s; ++k)
                step32(c, k, 0);
        else if (c->have_step && (s <= c->step || s - c->step >= 64))
            c->have_step = 0; /* restarted */
        c->step = s;
        step32(c, s, 1);
        break;
    }
    case EV_BPM:
        if (e->value > 1000)
            c->bpm = (float)e->value / 1000.0f;
        break;
    case EV_START:
        c->have_step = 0;
        c->playing = 1;
        c->busy_until = 0;
        c->nq = 0;
        c->held = -1; /* a cleared queue may have held the return: the next hit says it again */
        break;
    case EV_STOP:
        c->playing = 0;
        c->nq = 0;
        c->held = -1;
        break;
    case EV_OWNER: /* its voice: played by the cutter (b) or MIDI, its loop's 16ths (value) */
        if (e->a == c->slot) {
            if (e->value > 0)
                c->n16 = e->value;
            if (e->b && !c->owner)
                owner_base(c);
            if (!e->b) {
                c->nq = 0;
                c->held = -1;
            }
            c->owner = e->b;
        }
        break;
    case EV_LOAD_BUF: /* its voice's sample knob: the cutter's base sample */
        if (e->a == c->slot)
            c->p.base_buf = e->b;
        break;
    case EV_CC: /* the cutter channel: CC 16.. = the knobs, then phrase bars, section phrases,
                   silences per phrase, sample switching, the arrangement and the preset; mod wheel
                   = release */
        if (e->a >= 16 && e->a < 16 + CK_NUM)
            cut_set_knob(c, e->a - 16, (float)e->b / 127.0f);
        else if (e->a == 16 + CK_NUM)
            cut_set_phrase(c, e->b < 1 ? 1 : e->b, 0);
        else if (e->a == 17 + CK_NUM)
            cut_set_phrase(c, 0, 1 + e->b * 7 / 127);
        else if (e->a == 18 + CK_NUM)
            cut_set_silences(c, e->b >= 127 ? -1 : e->b);
        else if (e->a == 19 + CK_NUM)
            cut_set_swap(c, e->b >= 64);
        else if (e->a == 20 + CK_NUM)
            cut_set_arrange(c, (float)e->b / 127.0f);
        else if (e->a == 21 + CK_NUM) { /* the preset: a change of range only */
            const int n = e->b * NPRESETS / 128;
            if (n != c->preset)
                cut_preset(c, n);
        }
        else if (e->a >= CUT_XCC && e->a < CUT_XCC + CX_NUM)
            cut_set_x(c, e->a - CUT_XCC, e->b);
        else if (e->a == 1)
            cut_set_knob(c, CK_RELEASE, (float)e->b / 127.0f);
        break;
    case EV_NOTE_ON: /* a note sets the rhythmic intensity: its number 0..127 (from this bar on) */
        if (e->b)
            cut_set_intensity(c, (float)e->a / 127.0f);
        break;
    case EV_BEND: /* above the centre: the conductor plays the form */
        cut_set_conductor(c, e->value > 8192 + 512);
        break;
    default:
        break;
    }
}

void cut_clock(struct cutter* c, double t) { c->now = t; }

void cut_set_slot(struct cutter* c, int slot) { c->slot = slot < 0 ? 0 : slot > 2 ? 2 : slot; }

double cut_next_due(const struct cutter* c) {
    double t = -1;
    for (int i = 0; i < c->nq; ++i)
        if (t < 0 || c->q[i].due < t)
            t = c->q[i].due;
    return t;
}

int cut_pop(struct cutter* c, double t, struct cut_frame* out) {
    c->now = t;
    int best = -1;
    for (int i = 0; i < c->nq; ++i)
        if (c->q[i].due <= t && (best < 0 || c->q[i].due < c->q[best].due ||
                                 (c->q[i].due == c->q[best].due && c->q[i].seq < c->q[best].seq)))
            best = i;
    if (best < 0)
        return 0;
    *out = c->q[best];
    c->q[best] = c->q[--c->nq];
    return 1;
}
