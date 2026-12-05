// Bit-exact model of rtl/reverb_unit.v, see reverb_model.h. Shifts of negative values are
// arithmetic (floor), as Verilog's >>> on signed values.
#include "reverb_model.h"

namespace {
inline int32_t sat18(int64_t v) { return v > 131071 ? 131071 : v < -131072 ? -131072 : (int32_t)v; }
inline int32_t sat24(int64_t v) { return v > 8388607 ? 8388607 : v < -8388608 ? -8388608 : (int32_t)v; }
inline int64_t rnd(int64_t v, int n) { return (v + ((int64_t)1 << (n - 1))) >> n; } /* to nearest */
}  // namespace

// 4-point Lagrange through delays d-1 .. d+2 (PMWave's _updateLengths), f in Q15:
//   a = f(f-1), c = (f+1)(f-2), t0 = -a(f-2)/6, t1 = c(f-1)/2   (t2 t3: the mirror images)
int32_t ReverbModel::tap_table(int which, int k) {
    const int64_t f = (int64_t)k << 5, fm1 = f - 32768, fm2 = f - 65536;
    if (which == 0) {
        const int64_t a = (f * fm1) >> 15;
        return (int32_t)((((a * fm2) >> 15) * -21845) >> 17);
    }
    const int64_t c = ((f + 32768) * fm2) >> 15;
    return (int32_t)(((c * fm1) >> 15) >> 1);
}

void ReverbModel::taps(uint32_t D, int32_t t[4]) {
    static int32_t T[2][1024];
    static bool built = false;
    if (!built) {
        for (int k = 0; k < 1024; ++k)
            T[0][k] = tap_table(0, k), T[1][k] = tap_table(1, k);
        built = true;
    }
    const int k = (int)((D >> 10) & 1023);
    t[0] = T[0][k];
    t[1] = T[1][k];
    t[2] = k ? T[1][1024 - k] : 0;
    t[3] = k ? T[0][1024 - k] : 0;
}

inline int32_t sat18_(int64_t v) { return v > 131071 ? 131071 : v < -131072 ? -131072 : (int32_t)v; }

void ReverbModel::shimmer(int32_t x24) {
    shd[sh_w] = sat18_((x24 + 32) >> 6);
    auto tap = [&](uint32_t p) { // delay 2048 (1 - p / 2^32): D whole samples, fr Q16
        const uint64_t u = (uint64_t(1) << 32) - p;
        const int D = int(u >> 21), fr = int((u >> 5) & 0xFFFF);
        const int32_t a0 = shd[(sh_w - D) & 2047], a1 = shd[(sh_w - D - 1) & 2047];
        return a0 + (int32_t)(((int64_t)sat18_((int64_t)a1 - a0) * fr) >> 16);
    };
    int32_t y[2] = {0, 0};
    for (int s = 0; s < (sh_dual ? 2 : 1); ++s) {
        const uint32_t p = sh_p[s];
        const int32_t A = tap(p), B = tap(p ^ 0x80000000u);
        const uint32_t t = p >> 16;
        const int64_t x = t < 32768 ? 2 * int64_t(t) : 2 * (65536 - int64_t(t)); /* A's triangle, Q16 */
        const int64_t x2 = (x * x) >> 16, x3 = (x2 * x) >> 16;
        const int32_t ga = int32_t(3 * x2 - 2 * x3); /* smoothed: 3x^2 - 2x^3 (close to sin^2) */
        y[s] = B + (int32_t)(((int64_t)sat18_((int64_t)A - B) * ga) >> 16);
    }
    for (int s = 0; s < 2; ++s) /* both phases run (the second unheard unless dual) */
        sh_p[s] += (uint32_t)sh_inc[s];
    const int32_t v = sh_dual ? (y[0] + y[1]) >> 1 : y[0];
    sh_lp += (int32_t)(((int64_t)sat18_((int64_t)v - sh_lp) * 62889) >> 17); /* ~5 kHz */
    const int32_t d = sh_lp - sh_hx;                                           /* ~240 Hz high-pass */
    sh_hx = sh_lp;
    sh_hy = sh_hy - (sh_hy >> 5) + d * 256;
    const int32_t h = sat18_(sh_hy >> 8);
    int32_t c;
    if (h >= 75674 || h <= -75674) /* x - x^3/4 is flat at 2/sqrt(3): 0.7698 */
        c = h > 0 ? 50449 : -50449;
    else {
        const int32_t c2 = (int32_t)(((int64_t)h * h) >> 16);
        const int32_t c3 = (int32_t)(((int64_t)c2 * h) >> 16);
        c = h - (c3 >> 2);
    }
    sh_f = sat18_(((int64_t)c * sh_fb) >> 15);
    sh_w = (sh_w + 1) & 2047;
}

int32_t ReverbModel::step(int32_t in) {
    /* at the start: the input the plate takes is last sample's, high-passed; the output is the
       one before, high-passed (rtl: three cycles after start, long before busy drops) */
    const int32_t xin = hp_in;
    in = sat24((int64_t)in + ((int64_t)sh_f << 6)); /* the shimmer's feedback joins the send */
    {
        const int64_t d = (int64_t)in - hx_in;
        hx_in = in;
        hy_in = hy_in - (hy_in >> 10) + d * 256;
        hp_in = sat24(hy_in >> 8);
    }
    {
        const int64_t d = (int64_t)out_raw - hx_out;
        hx_out = out_raw;
        hy_out = hy_out - (hy_out >> 10) + d * 256;
        out_hp = sat24(hy_out >> 8);
    }
    shimmer(out_hp); /* from this output: the feedback for the next sample */
    if (cnt == 0) { /* block start: the soft core's registers */
        for (int r = 0; r < NR; ++r) {
            gain[r] = next.gain[r];
            pole[r] = next.pole[r];
            inc[r] = (int32_t)(((int64_t)next.target[r] - (int64_t)len[r]) >> RV_BLOCK_LOG2);
        }
    }
    for (int r = 0; r < NR; ++r) {
        const uint32_t D = len[r];
        const int d = (int)(D >> 20);
        int32_t t[4];
        taps(D, t);
        const int s0 = w - d;
        int64_t acc = 0; /* Q15 x Q2.16 */
        for (int k = 0; k < 4; ++k)
            acc += (int64_t)t[k] * ram[r][(s0 - k) & MASK];
        const int32_t x = sat24(rnd(acc, 9)); /* Q2.22 */
        const int32_t y = sat24(rnd((int64_t)gain[r] * x + (int64_t)pole[r] * lp[r], 17));
        lp[r] = wave[r] = y;
    }
    /* junctions J = i*2 + j: E = east, S = south (on a 2x2 torus also west and north) */
    for (int J = 0; J < 4; ++J) {
        const int E = J ^ 1, S = J ^ 2;
        p[J] = sat24(rnd((int64_t)wave[J * 4 + 0] + wave[J * 4 + 1] + wave[E * 4 + 2] + wave[S * 4 + 3], 1));
    }
    p[0] = sat24(p[0] + rnd((int64_t)xin * 52429, 17)); /* 0.4 in */
    const int slot = (w - 1) & MASK;
    for (int J = 0; J < 4; ++J) {
        const int W = J ^ 1, N = J ^ 2;
        const int64_t out[4] = {(int64_t)p[W] - wave[J * 4 + 2], (int64_t)p[N] - wave[J * 4 + 3],
                                (int64_t)p[J] - wave[J * 4 + 0], (int64_t)p[J] - wave[J * 4 + 1]};
        for (int k = 0; k < 4; ++k) { /* stochastic rounding 24 -> 18 bits */
            rng ^= rng << 13;
            rng ^= rng >> 17;
            rng ^= rng << 5;
            ram[J * 4 + k][slot] = sat18((out[k] + (rng >> 26)) >> 6);
        }
    }
    w = (w + 1) & MASK;
    for (int r = 0; r < NR; ++r)
        len[r] += (uint32_t)inc[r];
    cnt = (cnt + 1) & ((1 << RV_BLOCK_LOG2) - 1);
    out_raw = sat24(rnd((int64_t)p[3] + p[1], 1));
    return out_hp;
}
