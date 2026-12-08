/* Generators, see gen.h. */
#include "gen.h"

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
static float rr(uint32_t* s) { return 2.0f * uni(s) - 1.0f; } /* -1 .. 1 */
static float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
static int clampi(int x, int lo, int hi) { return x < lo ? lo : x > hi ? hi : x; }

static const char* const k_names[GEN_NUM] = {"markov", "walk", "chaos", "net", "1/f", "sieve"};
_Static_assert(GEN_MARKOV_MAX - 1 == 15 && GEN_PINK_MAX - 3 == 9, "gen_nmodes in gen.h");
const char* gen_name(int type) { return type >= 0 && type < GEN_NUM ? k_names[type] : "?"; }

/* ---- markov: the feedback chain ------------------------------------------------------------- */
static void mk_matrix(struct gen* g) {
    const int n = g->s.mk.n;
    for (int i = 0; i < n; ++i) {
        float sum = 0;
        for (int j = 0; j < n; ++j)
            sum += g->s.mk.w[i][j] = uni(&g->rng);
        for (int j = 0; j < n; ++j)
            g->s.mk.w[i][j] = sum > 0 ? g->s.mk.w[i][j] / sum : 1.0f / (float)n;
    }
    g->s.mk.state = (int)(xs(&g->rng) % (uint32_t)n);
}
static float mk_step(struct gen* g) {
    const int n = g->s.mk.n;
    float* row = g->s.mk.w[g->s.mk.state];
    float r = uni(&g->rng), acc = 0;
    int k = n - 1;
    for (int j = 0; j < n; ++j) { /* windex */
        acc += row[j];
        if (r < acc) {
            k = j;
            break;
        }
    }
    const float p = row[k];
    /* the chain as it is: p + 1 / (n max(p, 0.001)) * bilinrand(p), abs (a triangular step of at
       most 1 / n); the character trades that noise for a drift: punish (+) or reward (-) */
    const float tri = (uni(&g->rng) - uni(&g->rng)) * p;
    const float noise = tri / ((float)n * (p > 0.001f ? p : 0.001f));
    const float c = g->character, a = fabsf(c);
    const float drift = c > 0 ? -c * p * 0.5f : a * (1 - p) * 0.5f;
    row[k] = fabsf(p + (1 - a) * noise + drift);
    float sum = 0;
    for (int j = 0; j < n; ++j)
        sum += row[j];
    for (int j = 0; j < n; ++j)
        row[j] = sum > 0 ? row[j] / sum : 1.0f / (float)n;
    g->s.mk.state = k;
    return (float)k / (float)(n - 1);
}

/* ---- walk: GENDY-style, Cauchy steps between barriers ----------------------------------- */
static float mirror01(float x, float lo, float hi) {
    for (int i = 0; i < 8 && (x < lo || x > hi); ++i)
        x = x < lo ? 2 * lo - x : 2 * hi - x;
    return clampf(x, lo, hi);
}
static float wk_step(struct gen* g) {
    const float a = fabsf(g->character);
    const float width = 0.004f * powf(62.5f, a); /* 0.004 .. 0.25 */
    const float cauchy = clampf(tanf(3.14159265f * (uni(&g->rng) - 0.5f)), -4, 4);
    const float step = width * cauchy * 0.5f;
    const int elastic = g->character >= 0;
    float x = g->s.wk.x;
    if (g->mode == 0) {
        x += step;
    } else { /* second order: the step walks (its own mirror barriers), then the value */
        const float vmax = 2 * width;
        g->s.wk.v = mirror01(g->s.wk.v + step * 0.5f, -vmax, vmax);
        x += g->s.wk.v;
    }
    if (elastic) {
        if (x < 0 || x > 1)
            g->s.wk.v = -g->s.wk.v;
        x = mirror01(x, 0, 1);
    } else {
        x = clampf(x, 0, 1); /* sticky: it rests at the edge until the walk turns */
    }
    g->s.wk.x = x;
    return x;
}

/* ---- chaos: one-dimensional maps ----------------------------------------------------------- */
static float ch_step(struct gen* g) {
    const float k = (g->character + 1) * 0.5f; /* 0 .. 1 */
    float x = g->s.ch.x, top;
    switch (g->mode) {
    default:
    case 0: { /* logistic: 2.8 (a fixed point) .. 3.57 (doubling) .. 4 (chaos) */
        const float mu = 2.8f + 1.2f * k;
        x = mu * x * (1 - x);
        top = mu * 0.25f;
        break;
    }
    case 1: { /* sine map: 0.65 (fixed) .. 0.87 (onset) .. 1 */
        const float a = 0.65f + 0.35f * k;
        x = a * sinf(3.14159265f * x);
        top = a;
        break;
    }
    case 2: { /* tent: 1 (still) .. 2 (full) */
        const float mu = 1.0f + k;
        x = mu * (x < 0.5f ? x : 1 - x);
        top = mu * 0.5f;
        break;
    }
    }
    if (!(x > 1e-6f && x < 1 - 1e-6f)) /* fell on 0 or 1 (or NaN): a fresh start */
        x = 0.05f + 0.9f * uni(&g->rng);
    g->s.ch.x = x;
    return clampf(x / top, 0, 1);
}

/* ---- net: the feedback neural net ---------------------------------------------------------- */
static void nt_init(struct gen* g) {
    /* as NeuralNetFb's matrices: one random row of each, copied to every neuron and layer */
    const int n = g->s.nt.n;
    float b[GEN_NET_MAX], w[GEN_NET_MAX], x[GEN_NET_MAX];
    for (int j = 0; j < n; ++j)
        b[j] = rr(&g->rng);
    for (int j = 0; j < n; ++j)
        w[j] = rr(&g->rng);
    for (int j = 0; j < n; ++j)
        x[j] = rr(&g->rng);
    for (int l = 0; l < GEN_NET_LAYERS; ++l)
        for (int j = 0; j < n; ++j) {
            g->s.nt.b[l][j] = b[j];
            g->s.nt.x[l][j] = x[j];
            for (int k = 0; k < n; ++k)
                g->s.nt.w[l][j][k] = w[k];
        }
    g->s.nt.row_at = n; /* a fresh row on the first step */
}
static void nt_next(struct gen* g) {
    const int n = g->s.nt.n, L = GEN_NET_LAYERS;
    const float thr = (1 - g->character) * 0.505f; /* -1: above 1, never nudged (fixed weights) */
    float old[GEN_NET_LAYERS][GEN_NET_MAX];
    memcpy(old, g->s.nt.x, sizeof(old));
    for (int l = 0; l < L; ++l) {
        const float* in = old[(l + L - 1) % L]; /* rotate(1): each layer reads the one before */
        for (int j = 0; j < n; ++j) {
            float* w = g->s.nt.w[l][j];
            float sum = g->s.nt.b[l][j];
            for (int k = 0; k < n; ++k)
                sum += w[k] * in[k];
            const float y = tanhf(sum);
            const float inv = 1 - fabsf(y - old[l][j]) * 0.5f;
            if (inv >= thr) { /* stagnating: nudge the bias and the weights */
                g->s.nt.b[l][j] = clampf(g->s.nt.b[l][j] + inv / (float)n * rr(&g->rng), -1, 1);
                float v[GEN_NET_MAX], vs = 0;
                for (int k = 0; k < n; ++k)
                    vs += v[k] = rr(&g->rng);
                if (fabsf(vs) < 1e-6f) /* normalizeSum of a vector summing to ~0 */
                    vs = vs < 0 ? -1e-6f : 1e-6f;
                for (int k = 0; k < n; ++k)
                    w[k] = clampf(w[k] + v[k] * inv / vs, -1, 1);
            }
            g->s.nt.x[l][j] = y;
        }
    }
    memcpy(g->s.nt.row, g->s.nt.x[L - 1], sizeof(g->s.nt.row));
}
static float nt_step(struct gen* g) {
    if (g->s.nt.row_at >= g->s.nt.n) {
        nt_next(g);
        g->s.nt.row_at = 0;
    }
    return clampf((g->s.nt.row[g->s.nt.row_at++] + 1) * 0.5f, 0, 1);
}

/* ---- 1/f: octave sources (Voss-McCartney), weighted for 1/f^a ------------------------------- */
static float pk_step(struct gen* g) {
    const int n = g->s.pk.n;
    const uint32_t t = g->step;
    int k = 0;
    if (t)
        while (k < 31 && !((t >> k) & 1))
            ++k;
    if (k < n)
        g->s.pk.src[k] = uni(&g->rng);
    const float e = g->character * 0.5f; /* (a - 1) / 2 */
    float sum = 0, wsum = 0;
    for (int i = 0; i < n; ++i) {
        const float w = powf(2.0f, e * (float)i);
        sum += w * g->s.pk.src[i];
        wsum += w;
    }
    return wsum > 0 ? sum / wsum : 0.5f;
}

/* ---- sieve: residue classes on the step counter --------------------------------------------- */
static const uint8_t k_moduli[5][GEN_SIEVE_MAX] = {
    {3, 5, 7, 2, 11, 13},   /* small primes */
    {4, 8, 3, 16, 6, 12},   /* metric */
    {3, 5, 9, 7, 15, 11},   /* odd */
    {7, 11, 13, 17, 19, 23}, /* large primes: long periods */
    {5, 8, 13, 3, 21, 2},   /* Fibonacci */
};
static void sv_init(struct gen* g) {
    const int f = clampi(g->mode, 0, 4);
    uint32_t r = g->seed ^ 0x5EEDu;
    for (int i = 0; i < GEN_SIEVE_MAX; ++i) {
        g->s.sv.m[i] = k_moduli[f][i];
        g->s.sv.r[i] = (uint8_t)(xs(&r) % k_moduli[f][i]);
    }
}
static float sv_step(struct gen* g) {
    const int k = 1 + (int)lrintf((g->character + 1) * 0.5f * (GEN_SIEVE_MAX - 1));
    int hit = 0;
    for (int i = 0; i < k; ++i)
        hit += g->step % g->s.sv.m[i] == g->s.sv.r[i];
    return (float)hit / (float)k;
}

/* ---- the common part ---------------------------------------------------------------------- */
static float raw(struct gen* g) {
    float v;
    switch (g->type) {
    case GEN_MARKOV: v = mk_step(g); break;
    case GEN_WALK: v = wk_step(g); break;
    case GEN_CHAOS: v = ch_step(g); break;
    case GEN_NET: v = nt_step(g); break;
    case GEN_PINK: v = pk_step(g); break;
    default: v = sv_step(g); break;
    }
    ++g->step;
    return v;
}

static void build(struct gen* g) { /* the structure for the mode, from the generator's stream */
    switch (g->type) {
    case GEN_MARKOV:
        g->s.mk.n = clampi(g->mode + 2, 2, GEN_MARKOV_MAX);
        mk_matrix(g);
        break;
    case GEN_WALK:
        g->s.wk.x = uni(&g->rng);
        g->s.wk.v = 0;
        break;
    case GEN_CHAOS:
        g->s.ch.x = 0.05f + 0.9f * uni(&g->rng);
        break;
    case GEN_NET:
        g->s.nt.n = 4 << clampi(g->mode, 0, 2);
        nt_init(g);
        break;
    case GEN_PINK:
        g->s.pk.n = clampi(g->mode + 4, 4, GEN_PINK_MAX);
        for (int i = 0; i < GEN_PINK_MAX; ++i)
            g->s.pk.src[i] = uni(&g->rng);
        break;
    default:
        sv_init(g);
        break;
    }
}

void gen_init(struct gen* g, int type, int mode, float character, uint32_t seed) {
    memset(g, 0, sizeof(*g));
    g->type = clampi(type, 0, GEN_NUM - 1);
    g->mode = clampi(mode, 0, gen_nmodes(g->type) - 1);
    g->character = clampf(character, -1, 1);
    g->seed = seed;
    g->rng = seed ? seed * 2654435761u + 1 : 0x2545F491u;
    build(g);
    g->cur = raw(g);
    g->next = raw(g);
}

void gen_set_character(struct gen* g, float character) { g->character = clampf(character, -1, 1); }

void gen_set_mode(struct gen* g, int mode) {
    mode = clampi(mode, 0, gen_nmodes(g->type) - 1);
    if (mode == g->mode)
        return;
    g->mode = mode;
    switch (g->type) {
    case GEN_MARKOV: { /* a new matrix; the state carried over where it fits */
        const int st = g->s.mk.state;
        build(g);
        if (st < g->s.mk.n)
            g->s.mk.state = st;
        break;
    }
    case GEN_NET:
    case GEN_SIEVE:
        build(g);
        break;
    case GEN_PINK:
        g->s.pk.n = clampi(g->mode + 4, 4, GEN_PINK_MAX);
        break;
    default:
        break; /* walk, chaos: the state goes on under the new variant */
    }
    g->next = raw(g); /* the held value was the old mode's */
}

void gen_reseed(struct gen* g, uint32_t seed) { gen_init(g, g->type, g->mode, g->character, seed); }

float gen_step(struct gen* g) {
    g->cur = g->next;
    g->next = raw(g);
    return g->cur;
}
