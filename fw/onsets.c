/* Onsets by spectral flux: see onsets.h.
 *
 * Each frame: the 1024 samples times a Hann window (Q15, kept with 3 more fractional bits),
 * a 1024-point real FFT as a 512-point complex one (even samples real, odd imaginary, Q30
 * twiddles, no scaling: at most 2^28) and the split into 513 bins (twice their value: the scale
 * doesn't matter, the sample's largest flux sets the threshold), each magnitude an integer
 * square root. The flux is the sum of the magnitudes' rises over the frame before. */
#include "onsets.h"

#include <string.h>

#define WIN 1024
#define HOP 256
#define NC (WIN / 2) /* the complex FFT's points */
#define NB (NC + 1)  /* bins */
#define FILT 9
#define GAP_MS 35
#define ATK_B 44     /* the attack's 1 ms block (at 44.1 kHz, as the reference) */

static int32_t s_cos[WIN / 4 + 1]; /* cos(2 pi j / 1024), j = 0..256, Q30 */
static int32_t s_twc[NC / 2], s_tws[NC / 2]; /* the FFT's twiddles: cos, sin of 2 pi k / 512 */
static int32_t s_bc[NB], s_bs[NB];           /* the split's: cos, sin of 2 pi b / 1024 */
static int16_t s_win[WIN];         /* Hann, Q15 */
static int32_t s_re[NC], s_im[NC];
static uint32_t s_mag[NB], s_prev[NB];
static int s_ready;

/* cos of x in [0, pi / 2] by its series (doubles, once) */
static double cos_q(double x) {
    double t = 1, s = 1;
    for (int k = 1; k < 14; ++k) {
        t *= -x * x / ((2 * k - 1) * (2 * k));
        s += t;
    }
    return s;
}

/* cos of 2 pi a / b, any a in [0, b) */
static double cos_frac(uint32_t a, uint32_t b) {
    const double pi = 3.14159265358979323846;
    const uint32_t q = 4 * a; /* in quarter turns of b */
    if (q <= b)
        return cos_q(2 * pi * a / b);
    if (q <= 2 * b)
        return -cos_q(2 * pi * (b - 2 * a) / (2 * b));
    if (q <= 3 * b)
        return -cos_q(2 * pi * (2 * a - b) / (2 * b));
    return cos_q(2 * pi * (b - a) / b);
}

static int32_t cosj(uint32_t j);
static int32_t sinj(uint32_t j);

static void init(void) {
    for (int j = 0; j <= WIN / 4; ++j)
        s_cos[j] = (int32_t)(cos_frac((uint32_t)j, WIN) * 1073741824.0 + (j < WIN / 4 ? 0.5 : 0));
    for (int k = 0; k < NC / 2; ++k)
        s_twc[k] = cosj((uint32_t)(2 * k)), s_tws[k] = sinj((uint32_t)(2 * k));
    for (int b = 0; b < NB; ++b)
        s_bc[b] = cosj((uint32_t)b), s_bs[b] = sinj((uint32_t)b);
    for (int m = 0; m < WIN; ++m) { /* numpy's hanning(1026) without its zero ends */
        const double w = 0.5 - 0.5 * cos_frac((uint32_t)(m + 1), WIN + 1);
        const int32_t q = (int32_t)(w * 32768.0 + 0.5);
        s_win[m] = (int16_t)(q > 32767 ? 32767 : q);
    }
    s_ready = 1;
}

/* cos and sin of 2 pi j / 1024, Q30 */
static int32_t cosj(uint32_t j) {
    j &= WIN - 1;
    if (j <= 256)
        return s_cos[j];
    if (j <= 512)
        return -s_cos[512 - j];
    if (j <= 768)
        return -s_cos[j - 512];
    return s_cos[1024 - j];
}
static int32_t sinj(uint32_t j) { return cosj(j + 768); } /* sin x = cos(x - pi / 2) */

static int32_t mulq30(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b + (1 << 29)) >> 30); }

/* in place, forward (e^-i), no scaling */
static void fft(int32_t* re, int32_t* im) {
    for (int i = 1, j = 0; i < NC; ++i) {
        int bit = NC >> 1;
        for (; j & bit; bit >>= 1)
            j ^= bit;
        j ^= bit;
        if (i < j) {
            int32_t t = re[i];
            re[i] = re[j], re[j] = t;
            t = im[i], im[i] = im[j], im[j] = t;
        }
    }
    for (int len = 2; len <= NC; len <<= 1) {
        const int step = NC / len; /* twiddle 2 pi k step / 512 = 2 pi k / len */
        for (int i = 0; i < NC; i += len)
            for (int k = 0; k < len / 2; ++k) {
                const int32_t c = s_twc[k * step], s = s_tws[k * step];
                const int a = i + k, b = a + len / 2;
                /* (re + i im)(c - i s) */
                const int32_t tr = mulq30(re[b], c) + mulq30(im[b], s), ti = mulq30(im[b], c) - mulq30(re[b], s);
                re[b] = re[a] - tr, im[b] = im[a] - ti;
                re[a] += tr, im[a] += ti;
            }
    }
}

static uint32_t isqrt32(uint32_t v) {
    uint32_t r = 0, b = 1u << 30;
    while (b > v)
        b >>= 2;
    while (b) {
        if (v >= r + b)
            v -= r + b, r = (r >> 1) + b;
        else
            r >>= 1;
        b >>= 2;
    }
    return r;
}

static uint32_t isqrt64(uint64_t v) {
    int sh = 0;
    while (v >> 32)
        v >>= 2, ++sh;
    return isqrt32((uint32_t)v) << sh;
}

/* one frame's flux (the rises over the frame before), from sample k * HOP; sh: a quiet sample
   scaled up by 2^sh, so its spectrum keeps its precision (the flux's scale doesn't matter) */
static uint64_t frame_flux(tr_get_fn get, void* ctx, uint32_t n, uint32_t k, int first, int sh) {
    const uint32_t at = k * HOP;
    for (int m = 0; m < NC; ++m) {
        const uint32_t i0 = at + 2u * (uint32_t)m, i1 = i0 + 1;
        const int32_t x0 = i0 < n ? get(ctx, i0) : 0, x1 = i1 < n ? get(ctx, i1) : 0;
        s_re[m] = ((x0 << sh) * s_win[2 * m]) >> 12; /* Q3 */
        s_im[m] = ((x1 << sh) * s_win[2 * m + 1]) >> 12;
    }
    fft(s_re, s_im);
    for (int b = 0; b < NB; ++b) {
        const int ia = b % NC, ib = (NC - b) % NC; /* Z[b], Z[N - b] (Z[N] = Z[0]) */
        /* every term fits 32 bits (|Z| < 2^28): 32 x 32 -> 64 multiplies only */
        const int32_t ar = s_re[ia], ai = s_im[ia], br = s_re[ib], bi = s_im[ib];
        const int32_t er = ar + br, ei = ai - bi;  /* Z[b] + conj Z[N - b]           */
        const int32_t or_ = ai + bi, oi = br - ar; /* (Z[b] - conj Z[N - b]) / i     */
        const int32_t c = s_bc[b], s = s_bs[b];
        const int32_t xr = er + (int32_t)(((int64_t)c * or_ + (int64_t)s * oi + (1 << 29)) >> 30);
        const int32_t xi = ei + (int32_t)(((int64_t)c * oi - (int64_t)s * or_ + (1 << 29)) >> 30);
        s_mag[b] = isqrt64((uint64_t)((int64_t)xr * xr) + (uint64_t)((int64_t)xi * xi));
    }
    if (first)
        memcpy(s_prev, s_mag, sizeof(s_mag));
    uint64_t sum = 0;
    for (int b = 0; b < NB; ++b) {
        if (s_mag[b] > s_prev[b])
            sum += s_mag[b] - s_prev[b];
        s_prev[b] = s_mag[b];
    }
    return sum;
}

/* f minus the median of its last FILT values (the start padded with the first) */
static int64_t detrended(const uint32_t* f, uint32_t k) {
    uint32_t w[FILT];
    for (int j = 0; j < FILT; ++j) {
        const int32_t i = (int32_t)k - (FILT - 1) + j;
        w[j] = f[i < 0 ? 0 : i];
    }
    for (int a = 1; a < FILT; ++a) /* insertion sort, nine values */
        for (int b = a; b > 0 && w[b - 1] > w[b]; --b) {
            const uint32_t t = w[b];
            w[b] = w[b - 1], w[b - 1] = t;
        }
    return (int64_t)f[k] - (int64_t)w[FILT / 2];
}

/* a 64-bit count as a double, by its 32-bit halves (the board's runtime converts only those) */
static double u64d(uint64_t v) { return (double)(uint32_t)(v >> 32) * 4294967296.0 + (double)(uint32_t)v; }

/* the attack's first sample near `around` (exact sums, compared in doubles as the reference) */
static uint32_t attack_start(tr_get_fn get, void* ctx, uint32_t n, int32_t around, int32_t span) {
    const int32_t b = ATK_B, nn = (int32_t)n;
    const int32_t lo = around - span > 3 * b ? around - span : 3 * b, hi = around + span < nn - b ? around + span : nn - b;
    if (hi <= lo)
        return (uint32_t)(around < 0 ? 0 : around > nn - 1 ? nn - 1 : around);
    /* energies of b/2 blocks from lo - 3b: s = lo + (b/2) m covers blocks 6 + m, 7 + m; before it 6 */
    static uint64_t blk[(2 * (HOP + WIN / 4)) / (ATK_B / 2) + 16];
    const int32_t h = b / 2, nblk = (hi - lo + h - 1) / h + 8;
    if (nblk > (int32_t)(sizeof(blk) / sizeof(blk[0])))
        return (uint32_t)around;
    for (int32_t j = 0; j < nblk; ++j) {
        uint64_t e = 0;
        for (int32_t i = lo - 3 * b + j * h; i < lo - 3 * b + (j + 1) * h; ++i)
            if (i >= 0 && i < nn) {
                const int32_t v = get(ctx, (uint32_t)i);
                e += (uint64_t)((int64_t)v * v);
            }
        blk[j] = e;
    }
    int32_t s0 = lo;
    double best = 0;
    int first = 1;
    for (int32_t s = lo, m = 0; s < hi; s += h, ++m) {
        const double e = u64d(blk[6 + m] + blk[7 + m]) + 1.0;
        uint64_t sb = 0;
        for (int j = 0; j < 6; ++j)
            sb += blk[m + j];
        const double before = u64d(sb) / 3 > 1.0 ? u64d(sb) / 3 : 1.0, r = e / before;
        if (first || r > best)
            best = r, s0 = s, first = 0;
    }
    int32_t pk = 0;
    for (int32_t i = s0; i < s0 + 2 * b && i < nn; ++i) {
        const int32_t v = get(ctx, (uint32_t)i), a = v < 0 ? -v : v;
        if (a > pk)
            pk = a;
    }
    if (!pk)
        pk = 1;
    int32_t i = s0 - b > 0 ? s0 - b : 0;
    const int32_t end = s0 + 2 * b < nn - 1 ? s0 + 2 * b : nn - 1;
    while (i < end) {
        const int32_t v = get(ctx, (uint32_t)i);
        if (4 * (v < 0 ? -v : v) >= pk)
            break;
        ++i;
    }
    for (int k = 0; k < 2 * 64; ++k) { /* back to a zero crossing */
        if (i <= 0)
            break;
        const int32_t v = get(ctx, (uint32_t)i), p = get(ctx, (uint32_t)(i - 1));
        if (v == 0 || (v < 0) != (p < 0))
            break;
        --i;
    }
    return (uint32_t)i;
}

uint32_t on_scratch_words(uint32_t frames) { return frames ? 1 + (frames - 1) / HOP : 1; }

struct cand {
    uint32_t pos;
    int64_t st;
};

/* by position (then strength), the strongest per 1/bins (the first of equals); at most `limit` */
static int thin(struct cand* c, int nc, uint32_t bins, uint32_t n, int limit) {
    for (int a = 1; a < nc; ++a)
        for (int b = a; b > 0 && (c[b - 1].pos > c[b].pos || (c[b - 1].pos == c[b].pos && c[b - 1].st > c[b].st)); --b) {
            const struct cand t = c[b];
            c[b] = c[b - 1], c[b - 1] = t;
        }
    int out = 0;
    uint64_t kprev = 0;
    for (int i = 0; i < nc; ++i) {
        const uint64_t k = bins ? (uint64_t)c[i].pos * bins / n : (uint64_t)i;
        if (out && k == kprev) {
            if (c[i].st > c[out - 1].st)
                c[out - 1] = c[i];
            continue;
        }
        if (out >= limit)
            break;
        c[out++] = c[i];
        kprev = k;
    }
    return out;
}

int on_flux(tr_get_fn get, void* ctx, uint32_t n, uint32_t sr, uint32_t bins, uint32_t* pos, uint32_t* f,
            void (*idle)(void)) {
    if (n < 2)
        return 0;
    if (!s_ready)
        init();
    /* the peak and the first 64 samples' energy (the start's test below) */
    uint64_t e0 = 0;
    uint32_t amax = 0;
    for (uint32_t i = 0; i < n; ++i) {
        const int32_t v = get(ctx, i);
        const uint32_t a = (uint32_t)(v < 0 ? -v : v);
        if (i < 64)
            e0 += (uint64_t)a * a;
        if (a > amax)
            amax = a;
    }
    int sh = 0;
    while (sh < 15 && amax && (amax << (sh + 1)) <= 32767u)
        ++sh;
    const uint32_t nf = on_scratch_words(n);
    uint32_t fmax = 0;
    for (uint32_t k = 0; k < nf; ++k) {
        if (idle && !(k & 31))
            idle();
        const uint64_t s = frame_flux(get, ctx, n, k, k == 0, sh) >> 8; /* at most 2^31 */
        f[k] = (uint32_t)(s > 0xFFFFFFFFu ? 0xFFFFFFFFu : s);
        if (f[k] > fmax)
            fmax = f[k];
    }
    /* upward crossings of 0.12 of the largest (3/25), GAP_MS apart, each on its attack; the list
       thinned whenever it fills (only the strongest per 1/bins stays anyway) */
    static struct cand c[TR_MAX * 8];
    const int cap = (int)(sizeof(c) / sizeof(c[0]));
    int nc = 0, early = 0;
    const int64_t thr25 = 3 * (int64_t)fmax; /* g > 0.12 fmax  <=>  25 g > 3 fmax */
    int32_t gap = (int32_t)((uint64_t)GAP_MS * sr / (1000u * HOP));
    gap = gap > 1 ? gap : 1;
    int32_t last = -1000000000;
    int64_t gprev = detrended(f, 0);
    for (uint32_t k = 1; k < nf; ++k) {
        const int64_t g = detrended(f, k);
        if (fmax && 25 * g > thr25 && 25 * gprev <= thr25 && (int32_t)k - last >= gap) {
            int64_t st = g;
            for (uint32_t j = k + 1; j < k + 3 && j < nf; ++j) {
                const int64_t gj = detrended(f, j);
                if (gj > st)
                    st = gj;
            }
            if (nc == cap - 1)
                nc = thin(c, nc, bins, n, cap - 1);
            if (nc < cap - 1) {
                c[nc].pos = attack_start(get, ctx, n, (int32_t)(k * HOP + WIN / 2), HOP + WIN / 4);
                early |= c[nc].pos < 1323; /* 0.03 s at 44.1 kHz, as the reference */
                c[nc++].st = st;
            }
            last = (int32_t)k;
        }
        gprev = g;
    }
    if (64 * e0 > (uint64_t)amax * amax && !early) { /* the start counts when the sample begins loud */
        c[nc].pos = 0, c[nc].st = INT64_MAX;
        ++nc;
    }
    const int out = thin(c, nc, bins, n, TR_MAX);
    for (int i = 0; i < out; ++i)
        pos[i] = c[i].pos;
    return out;
}
