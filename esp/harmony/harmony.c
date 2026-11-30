/* The harmony generator, see harmony.h. */
#include "harmony.h"

#include <string.h>

#include "../../fw/scales.h"
#include "../../include/synth_params.h"

/* the function chain: weights of the steps from each degree (the SC version's Pfsm, as counts) */
static const uint8_t W[8][8] = {
    {0},
    /*        1   2   3   4   5   6  7 */
    [1] = {0, 18, 4,  3,  6,  2,  3, 1},
    [2] = {0, 0,  20, 0,  6,  4,  0, 1},
    [3] = {0, 0,  6,  17, 5,  3,  3, 2},
    [4] = {0, 0,  0,  0,  17, 5,  0, 1},
    [5] = {0, 12, 0,  0,  0,  25, 5, 9},
    [6] = {0, 0,  10, 0,  11, 1,  13, 1},
    [7] = {0, 18, 0,  4,  0,  0,  4, 0},
};

static uint32_t rnd(struct harmony* h) {
    uint32_t x = h->rng;
    x ^= x << 13, x ^= x >> 17, x ^= x << 5;
    return h->rng = x;
}
static int rndn(struct harmony* h, int n) { return n > 0 ? (int)(rnd(h) % (uint32_t)n) : 0; }

/* ---- melody --------------------------------------------------------------------------------- */
/* a piece of a[0..n) transformed, appended at a[n..]; returns the new length */
static int grow(struct harmony* h, int16_t* a, int n, int maxd) {
    if (n < 2)
        return n;
    int i0 = 1 + rndn(h, n - 1), i1 = (i0 + 1 + rndn(h, n - 1)) % n;
    i0 %= n;
    if (i0 > i1) {
        const int t = i0;
        i0 = i1;
        i1 = t;
    }
    const int len = i1 - i0 + 1;
    if (n + len > HARM_MAX_MELODY)
        return n;
    int16_t* s = a + i0;
    int16_t* r = a + n;
    switch (rndn(h, 7)) {
    case 0: /* inversion around the first note */
        for (int k = 0; k < len; ++k)
            r[k] = (int16_t)(((2 * s[0] - s[k]) % maxd + maxd) % maxd);
        break;
    case 1: { /* the second differences inverted (differentiate twice, negate, integrate twice) */
        int i1 = 0, i2 = 0, pd1 = 0;
        for (int k = 0; k < len; ++k) {
            const int d1 = k ? s[k] - s[k - 1] : s[0];
            const int d2 = k ? d1 - pd1 : d1;
            pd1 = d1;
            i1 += k ? -d2 : d2;
            i2 += i1;
            r[k] = (int16_t)((i2 % maxd + maxd) % maxd);
        }
        break;
    }
    case 2: { /* transposed */
        const int t = 1 + rndn(h, maxd - 1);
        for (int k = 0; k < len; ++k)
            r[k] = (int16_t)((s[k] + t) % maxd);
        break;
    }
    case 3: /* retrograde */
        for (int k = 0; k < len; ++k)
            r[k] = s[len - 1 - k];
        break;
    case 4: { /* perfect shuffle: the halves interleaved */
        const int half = (len + 1) / 2;
        for (int k = 0, a2 = 0, b2 = half; k < len; ++k)
            r[k] = (k & 1) ? s[b2++] : s[a2++];
        break;
    }
    case 5: { /* rotated */
        const int rot = rndn(h, len);
        for (int k = 0; k < len; ++k)
            r[k] = s[(k + rot) % len];
        break;
    }
    default: memmove(r, s, (size_t)len * sizeof(*s)); break;
    }
    return n + len;
}

void harm_new_melody(struct harmony* h, uint32_t seed) {
    h->rng = seed ? seed : 0x2545F491u;
    for (int k = 0; k < 7; ++k) /* a seed of seven degrees */
        h->melody[k] = (int16_t)rndn(h, h->scale_n);
    int n = 7;
    for (int it = 0; it < 10; ++it)
        n = grow(h, h->melody, n, 4 * h->scale_n);
    h->mlen = n;
    h->midx = 0;
}

/* ---- functions and chords ------------------------------------------------------------------- */
static int pick(struct harmony* h, int from) {
    int sum = 0;
    for (int t = 1; t <= 7; ++t)
        sum += W[from][t];
    int r = rndn(h, sum);
    for (int t = 1; t <= 7; ++t) {
        if (r < W[from][t])
            return t;
        r -= W[from][t];
    }
    return from;
}

static int mod(int a, int n) { return n > 0 ? ((a % n) + n) % n : 0; }
static int iabs(int a) { return a < 0 ? -a : a; }
static int sn_of(const struct harmony* h) { return h->scale_n > 0 ? h->scale_n : 7; }
/* function t's chord tone k (0 root, 1 third, 2 fifth) as a degree within the octave */
static int tone(const struct harmony* h, int t, int k) { return mod(t - 1 + 2 * k, sn_of(h)); }
/* which tone of function t's chord the degree pc is (0 root, 1 third, 2 fifth), -1 none */
static int tone_of(const struct harmony* h, int t, int pc) {
    for (int k = 0; k < 3; ++k)
        if (tone(h, t, k) == pc)
            return k;
    return -1;
}

/* the cadence the phrase's last steps force: 0 none */
static int cadence(struct harmony* h, int prev) {
    const int P = h->phrase, at = h->pos;
    if (P >= 3 && at == P - 2 && W[prev][5]) /* the penultimate: the dominant */
        return 5;
    if (P >= 2 && at == P - 1) {             /* the last step */
        if (prev == 5 || prev == 7) {
            const int r = rndn(h, 100);
            ++h->cadences;
            if (r < 20 && W[prev][6])
                return 6;                    /* deceptive */
            if (r < 35 && prev == 5)
                return 5;                    /* half: rest on the dominant */
            return 1;                        /* authentic */
        }
        if (W[prev][5]) {
            ++h->cadences;
            return 5;                        /* half cadence */
        }
    }
    return 0;
}

/* the next function and the bass note (a degree within the octave) under it */
static int next_function(struct harmony* h, int* bass) {
    const int prev = h->func;
    const int m = h->melody_on && h->mlen ? mod(h->melody[h->midx], sn_of(h)) : -1;
    h->bent = h->cad = 0;
    if (h->fresh) {
        *bass = tone(h, 1, 0);
        return 1;
    }
    const int c = cadence(h, prev);
    if (c) { /* the cadence on its roots */
        *bass = tone(h, c, 0);
        h->cad = 1;
        return c;
    }
    if (m < 0) {
        const int f = pick(h, prev);
        *bass = tone(h, f, 0);
        return f;
    }
    /* the chain's moves whose chord has the bass note: root position preferred, then the first
       inversion; the second (6/4) only as the same chord with the bass moving through it */
    static const int inv_w[3] = {6, 4, 2};
    int w[8] = {0}, sum = 0;
    for (int t = 1; t <= 7; ++t) {
        const int k = W[prev][t] ? tone_of(h, t, m) : -1;
        if (k >= 0 && (k < 2 || t == prev))
            sum += w[t] = W[prev][t] * inv_w[k];
    }
    if (sum) {
        int r = rndn(h, sum);
        for (int t = 1; t <= 7; ++t) {
            if (r < w[t]) {
                *bass = m;
                return t;
            }
            r -= w[t];
        }
    }
    /* no move fits: the chain decides, the bass bends to its nearest root or third (the fifth
       too when the chord stays: the bass moving through it) */
    const int f = pick(h, prev), sn = sn_of(h);
    int best = tone(h, f, 0), bd = 1 << 30;
    for (int k = 0; k < (f == prev ? 3 : 2); ++k) {
        const int pc = tone(h, f, k);
        int d = iabs(pc - m) % sn;
        d = d > sn - d ? sn - d : d;
        if (d < bd)
            bd = d, best = pc;
    }
    *bass = best;
    h->bent = 1;
    return f;
}

/* an interval between two degrees, in the scale's semitones whatever its size: 1 a perfect
   fifth (or compound), 2 a unison or octave, 0 neither */
static int perfect(const struct harmony* h, int a, int b) {
    const int d = iabs(scale_semis12(h->scale, a) - scale_semis12(h->scale, b)) % 12;
    return d == 7 ? 1 : d == 0 ? 2 : 0;
}

/* the cost of moving the voices from o[] to v[] (n voices, v[0] the bass): motion plus the rules */
static int cost(const struct harmony* h, const int* o, const int* v, int n, int lead_from) {
    int c = 0;
    for (int i = 1; i < n; ++i) {
        c += 2 * iabs(v[i] - o[i]);
        if (v[i] <= v[0])
            c += 60; /* below the bass */
        if (i > 1 && v[i] <= v[i - 1])
            c += 30; /* upper voices crossed or doubled in unison */
        if (i > 1 && v[i] - v[i - 1] > sn_of(h))
            c += 8;  /* more than an octave between upper voices */
    }
    if (n > 1 && v[1] - v[0] > 2 * sn_of(h))
        c += 8;      /* far above the bass */
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j) {
            const int mi = v[i] - o[i], mj = v[j] - o[j];
            if (!mi || !mj)
                continue; /* a held voice: oblique motion is fine */
            const int p = perfect(h, o[i], o[j]);
            if (p && p == perfect(h, v[i], v[j]))
                c += (mi > 0) == (mj > 0) ? 400 : 120; /* parallel, contrary fifths / octaves */
        }
    /* the leading tone (degree 7 of a seven-note scale) up to the tonic after the dominant */
    if (lead_from >= 0)
        for (int i = 1; i < n; ++i)
            if (mod(o[i], 7) == 6 && v[i] != o[i] + 1)
                c += 40;
    return c;
}

/* the voices for function f over the bass note bass_pc */
static void voice_chord(struct harmony* h, int f, int bass_pc) {
    const int n = h->voices, sn = sn_of(h);
    int v[HARM_VOICES], best[HARM_VOICES];
    h->root = tone(h, f, 0);
    h->bass_pc = bass_pc;
    /* the bass: the octave nearest the last bass note, within its range (from a fourth and an
       octave below the key's root to a fourth above it), drawn to the octave below the root */
    const int lo = -sn - sn / 2, hi = sn / 2;
    int b = bass_pc - sn;
    if (!h->fresh) {
        int bd = 1 << 30;
        for (int k = -3; k <= 1; ++k) {
            const int c = bass_pc + k * sn;
            if (c < lo || c > hi)
                continue;
            const int d = 3 * iabs(c - h->chord[0]) + iabs(c + sn);
            if (d < bd)
                bd = d, b = c;
        }
    }
    v[0] = b;
    /* the upper voices' notes: the chord's other tones (the bass's tone once less) */
    int pcs[3], np = 0, skipped = 0;
    for (int k = 0; k < 3; ++k) {
        const int pc = tone(h, f, k);
        if (pc == bass_pc && !skipped) {
            skipped = 1;
            continue;
        }
        pcs[np++] = pc;
    }
    if (h->fresh || n < 2) { /* the upper voices from a sixth above the bass, close */
        int at = v[0] + sn - 2;
        for (int i = 1; i < n; ++i) {
            const int pc = pcs[(i - 1) % np];
            int c = pc + ((at - pc) / sn) * sn;
            while (c <= at)
                c += sn;
            v[i] = at = c;
        }
        memcpy(h->chord, v, sizeof(v));
        return;
    }
    const int lead = (h->func == 5 || h->func == 7) && (f == 1 || f == 6) && sn == 7 ? 1 : -1;
    /* every order of the notes over the upper voices, each note in the octave just below or
       above the voice's last note: the cheapest */
    int bc = 1 << 30;
    const int nu = n - 1;
    const int orders = nu == 2 ? 2 : np; /* two voices: both orders; one: either note */
    for (int o = 0; o < orders; ++o) {
        int note[2];
        if (nu == 2)
            note[0] = pcs[o], note[1] = pcs[1 - o];
        else
            note[0] = pcs[o];
        for (int oc = 0; oc < (1 << nu) * (1 << nu); ++oc) {
            int ok = 1;
            for (int i = 0; i < nu; ++i) {
                const int last = h->chord[i + 1], pc = note[i];
                int below = pc + ((last - pc) / sn) * sn;
                while (below > last)
                    below -= sn;
                while (below + sn <= last)
                    below += sn;
                const int sel = (oc >> (2 * i)) & 3; /* 0 below, 1 above, 2 two below, 3 two above */
                v[i + 1] = sel == 0 ? below : sel == 1 ? below + sn : sel == 2 ? below - sn : below + 2 * sn;
                if (v[i + 1] < lo || v[i + 1] > 2 * sn + sn / 2)
                    ok = 0;
            }
            if (!ok)
                continue;
            const int c = cost(h, h->chord, v, n, lead);
            if (c < bc)
                bc = c, memcpy(best, v, sizeof(v));
        }
    }
    memcpy(h->chord, best, sizeof(best));
}

void harm_step(struct harmony* h) {
    int bass;
    const int f = next_function(h, &bass);
    /* the same chord again: without the melody the bass walks on from the last one to the chord's
       next tone up (root, third, fifth: the next inversion); with it, only when the melody gives
       the same bass again. Not on a cadence (it stands on its roots). */
    if (!h->fresh && !h->cad && f == h->func && (!h->melody_on || bass == h->bass_pc)) {
        const int k = tone_of(h, f, h->bass_pc);
        if (k >= 0 && tone(h, f, (k + 1) % 3) != h->bass_pc)
            bass = tone(h, f, (k + 1) % 3), ++h->turns;
    }
    voice_chord(h, f, bass);
    /* the offset: the root in the octave nearest the last offset, within one of the key's root */
    const int sn = sn_of(h);
    if (h->fresh)
        h->ofs = h->root > sn / 2 ? h->root - sn : h->root;
    else {
        int bo = h->root, bd = 1 << 30;
        for (int k = -2; k <= 1; ++k) {
            const int c = h->root + k * sn;
            if (c <= -sn || c >= sn)
                continue;
            const int d = 2 * iabs(c - h->ofs) + iabs(c);
            if (d < bd)
                bd = d, bo = c;
        }
        h->ofs = bo;
    }
    h->func = f;
    h->fresh = 0;
    h->pos = (h->pos + 1) % (h->phrase > 0 ? h->phrase : 1);
    if (h->mlen)
        h->midx = (h->midx + 1) % h->mlen;
    ++h->chords;
}

/* ---- output -------------------------------------------------------------------------------- */
static struct harm_frame* frame(struct harmony* h) {
    if (h->nout >= 4)
        return 0;
    struct harm_frame* f = &h->out[h->nout++];
    f->n = 0;
    return f;
}
static void put(struct harm_frame* f, int degree_note, int vel) {
    if (!f || f->n >= HARM_MAX_EV)
        return;
    struct smp_event* e = &f->ev[f->n++];
    e->type = EV_SYN_NOTE;
    e->chan = 0;
    e->a = (uint8_t)(degree_note < 0 ? 0 : degree_note > 127 ? 127 : degree_note);
    e->b = (uint8_t)vel;
    e->value = 0;
}
static void all_off(struct harmony* h) {
    struct harm_frame* f = 0;
    for (int i = 0; i < HARM_VOICES; ++i)
        if (h->sounding[i] >= 0) {
            if (!f)
                f = frame(h);
            put(f, h->sounding[i], 0);
            h->sounding[i] = -1;
        }
}
/* a voice's degree as the synth's degree note (64 = the key's root), moved by harmOctave */
static int note_of(const struct harmony* h, int c) { return 64 + c + h->octave * h->scale_n; }

static void play_chord(struct harmony* h) {
    struct harm_frame* f = frame(h);
    for (int i = 0; i < HARM_VOICES; ++i) { /* offs first: the voices come free */
        const int want = i < h->voices ? note_of(h, h->chord[i]) : -1;
        if (h->sounding[i] >= 0 && h->sounding[i] != want) {
            put(f, h->sounding[i], 0);
            h->sounding[i] = -1;
        }
    }
    for (int i = 0; i < h->voices; ++i) {
        const int want = note_of(h, h->chord[i]);
        if (h->sounding[i] != want) {
            put(f, want, h->vel);
            h->sounding[i] = want;
        }
    }
}

/* offset mode: the chord's root in the octave nearest the last offset (harm_step), + harmOctave */
int harm_offset(const struct harmony* h) { return h->ofs + h->octave * sn_of(h); }
/* when: 0 now, 1 on the next step (at = its 32nd with harmTrig 0) */
static void put_offset(struct harmony* h, int when, uint32_t at) {
    struct harm_frame* f = frame(h);
    if (!f)
        return;
    struct smp_event* e = &f->ev[f->n++];
    const int o = 64 + harm_offset(h);
    e->type = EV_SYN_HOFS;
    e->chan = (uint8_t)(1 + h->bass_pc); /* the chord's bass (its inversion), a degree in the octave */
    e->a = (uint8_t)(o < 0 ? 0 : o > 127 ? 127 : o);
    e->b = (uint8_t)when;
    e->value = (int32_t)at;
}

static uint32_t step_len(const struct harmony* h) { return (uint32_t)(h->beats > 0 ? h->beats : 1) * 8; }
#define NEVER 0xFFFFFFFFu

static void restart(struct harmony* h) {
    h->fresh = 1;
    h->pos = 0;
    h->func = 1;
    h->midx = 0; /* the melody from its start too */
    h->have_step = 0;
    h->ahead = 0;
    h->have_trig = 0;
    h->off_at = NEVER;
    for (int i = 0; i < HARM_VOICES; ++i)
        h->chord[i] = i ? 2 * i : -sn_of(h);
    h->ofs = 0;
}

/* offset mode on trigs: the first chord waits for the first trig */
static void prime(struct harmony* h) {
    if (h->mode == 2 && h->trig && !h->ahead) {
        harm_step(h);
        put_offset(h, 1, 0);
        h->ahead = 1;
    }
}

void harm_init(struct harmony* h, uint32_t seed) {
    memset(h, 0, sizeof(*h));
    h->beats = 4;
    h->phrase = 8;
    h->voices = 3;
    h->melody_on = 1;
    h->vel = 100;
    h->gate = 1.0f;
    h->scale_n = 7;
    h->seed = (int)(seed & 127);
    for (int i = 0; i < HARM_VOICES; ++i)
        h->sounding[i] = -1;
    harm_new_melody(h, seed);
    restart(h);
}

/* offset mode on the beat: the first chord now, then each one a step ahead with its 32nd */
static void offset_tick(struct harmony* h, uint32_t step, uint32_t L) {
    if (!h->ahead) {
        harm_step(h);
        put_offset(h, 0, 0);
        h->next_at = (step / L + 1) * L;
        harm_step(h);
        put_offset(h, 1, h->next_at);
        h->ahead = 1;
        return;
    }
    if ((int32_t)(step - h->next_at) >= 0) { /* the FPGA has applied it on this 32nd */
        h->next_at += L;
        if ((int32_t)(step - h->next_at) >= 0)
            h->next_at = (step / L + 1) * L;
        harm_step(h);
        put_offset(h, 1, h->next_at);
    }
}

/* a step trig from the FPGA (harmTrig): it has applied the pending offset already */
static void trig(struct harmony* h) {
    if (!h->mode || !h->trig)
        return;
    if (h->have_trig) {
        const uint32_t d = h->step - h->last_trig;
        if (d > 0 && d < 32 * 64)
            h->trig_len = d;
    }
    h->have_trig = 1;
    h->last_trig = h->step;
    if (h->mode == 2) {
        if (!h->ahead) { /* nothing was out: this one now, the next ahead */
            harm_step(h);
            put_offset(h, 0, 0);
        }
        h->ahead = 0;
        prime(h);
        return;
    }
    harm_step(h);
    if (h->gate < 0.999f)
        all_off(h);
    play_chord(h);
    h->off_at = NEVER;
    if (h->gate < 0.999f) {
        const uint32_t L = h->trig_len ? h->trig_len : step_len(h);
        const uint32_t g = (uint32_t)(h->gate * (float)L);
        h->off_at = h->step + (g < 1 ? 1 : g);
    }
}

static void tick(struct harmony* h, uint32_t step, int playing) {
    h->step = step;
    if (h->trig) { /* the trigs step it: the ticks only time the gate */
        if (h->off_at != NEVER && (int32_t)(step - h->off_at) >= 0) {
            all_off(h);
            h->off_at = NEVER;
        }
        return;
    }
    if (!h->mode || !playing) {
        if (h->playing || !h->mode)
            all_off(h);
        h->playing = playing;
        h->ahead = 0;
        return;
    }
    h->playing = 1;
    const uint32_t L = step_len(h);
    if (h->mode == 2) {
        offset_tick(h, step, L);
        return;
    }
    if (!h->have_step) { /* the first chord on the next step boundary (now if on one) */
        h->have_step = 1;
        h->next_at = (step + L - 1) / L * L;
        h->off_at = NEVER;
    }
    if (h->off_at != NEVER && (int32_t)(step - h->off_at) >= 0) {
        all_off(h);
        h->off_at = NEVER;
    }
    if ((int32_t)(step - h->next_at) >= 0) {
        harm_step(h);
        if (h->gate < 0.999f)
            all_off(h); /* a gate: every chord struck again */
        play_chord(h);
        if (h->gate < 0.999f) {
            uint32_t g = (uint32_t)(h->gate * (float)L);
            h->off_at = h->next_at + (g < 1 ? 1 : g);
        }
        h->next_at += L;
        if ((int32_t)(step - h->next_at) >= 0) /* ticks lost: the grid from here */
            h->next_at = (step / L + 1) * L;
    }
}

static int nat_int(int32_t v) { return (v + (v >= 0 ? 32768 : -32768)) >> 16; }

void harm_rx(struct harmony* h, const struct smp_event* e) {
    switch (e->type) {
    case EV_TICK: tick(h, (uint32_t)e->value, e->a & 1); break;
    case EV_SYN_TRIG: trig(h); break;
    case EV_START:
        restart(h);
        prime(h);
        break;
    case EV_STOP:
        all_off(h);
        h->playing = 0;
        restart(h);
        prime(h);
        break;
    case EV_SYN_PARAM: {
        const int v = nat_int(e->value);
        switch (e->a) {
        case SP_HARMONY: {
            const int m = v < 0 ? 0 : v > 2 ? 2 : v;
            if (m != h->mode) {
                all_off(h); /* the notes it played */
                restart(h);
                h->mode = m;
                prime(h);
            }
            break;
        }
        case SP_HARMTRIG: {
            const int t = v != 0;
            if (t != h->trig) {
                all_off(h);
                restart(h);
                h->trig = t;
                prime(h);
            }
            break;
        }
        case SP_HARMBEATS: h->beats = v < 1 ? 1 : v; break;
        case SP_HARMPHRASE:
            h->phrase = v < 1 ? 1 : v;
            h->pos %= h->phrase;
            break;
        case SP_HARMOCTAVE: h->octave = v; break;
        case SP_HARMVOICES:
            h->voices = v < 1 ? 1 : v > HARM_VOICES ? HARM_VOICES : v;
            break;
        case SP_HARMGATE: h->gate = (float)e->value / 65536.0f; break;
        case SP_HARMVEL: h->vel = v < 1 ? 1 : v > 127 ? 127 : v; break;
        case SP_HARMMELODY: h->melody_on = v != 0; break;
        case SP_HARMSEED:
            if (v != h->seed) {
                h->seed = v;
                harm_new_melody(h, 0x9E3779B9u * (uint32_t)(v + 1));
            }
            break;
        case SP_SCALE: {
            const int n = scale_size(v);
            h->scale = v;
            if (n != h->scale_n && n > 0) {
                h->scale_n = n;
                harm_new_melody(h, 0x9E3779B9u * (uint32_t)(h->seed + 1));
            }
            break;
        }
        default: break;
        }
        break;
    }
    default: break;
    }
}

int harm_pop(struct harmony* h, struct harm_frame* f) {
    if (!h->nout)
        return 0;
    *f = h->out[0];
    memmove(h->out, h->out + 1, (size_t)(h->nout - 1) * sizeof(h->out[0]));
    --h->nout;
    return 1;
}
