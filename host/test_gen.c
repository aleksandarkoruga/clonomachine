/* The generators (esp/gen/gen.c) on the PC: every type, mode and character stays in 0..1 and is
 * repeatable from its seed; the step is the value peeked before it; and each character knob does
 * what gen.h says (habits vs punishment, sticky vs elastic, order -> chaos, 1/f colour, sieve
 * periods).
 *
 *   gcc -O2 -Wall -Wextra host/test_gen.c esp/gen/gen.c -lm -o build/host/test_gen && build/host/test_gen
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "../esp/gen/gen.h"

static int fails;
static void check(int ok, const char* what) {
    printf("  %-66s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok)
        ++fails;
}

static float entropy_states(int type, int mode, float c, uint32_t seed, int nstates) {
    static struct gen g;
    gen_init(&g, type, mode, c, seed);
    int hist[64] = {0};
    for (int i = 0; i < 4000; ++i) {
        const float v = gen_step(&g);
        if (i >= 2000)
            ++hist[(int)lrintf(v * (float)(nstates - 1))];
    }
    float h = 0;
    for (int i = 0; i < nstates; ++i)
        if (hist[i]) {
            const float p = (float)hist[i] / 2000.0f;
            h -= p * log2f(p);
        }
    return h;
}

static void stats(int type, int mode, float c, uint32_t seed, int skip, int n, float* mean, float* sd, float* ac1,
                  float* edge, float* dabs) {
    static struct gen g;
    gen_init(&g, type, mode, c, seed);
    for (int i = 0; i < skip; ++i)
        gen_step(&g);
    double s = 0, s2 = 0, sxy = 0, e = 0, d = 0;
    float prev = gen_step(&g);
    for (int i = 0; i < n; ++i) {
        const float v = gen_step(&g);
        s += v, s2 += (double)v * v, sxy += (double)v * prev;
        e += v < 0.02f || v > 0.98f;
        d += fabsf(v - prev);
        prev = v;
    }
    const double m = s / n, var = s2 / n - m * m;
    *mean = (float)m;
    *sd = (float)sqrt(var > 0 ? var : 0);
    *ac1 = var > 1e-12 ? (float)((sxy / n - m * m) / var) : 1;
    *edge = (float)(e / n);
    *dabs = (float)(d / n);
}

int main(void) {
    static struct gen a, b;
    char what[128];

    printf("ranges, repeatability, peek:\n");
    const float chars[] = {-1, -0.5f, 0, 0.5f, 1};
    for (int t = 0; t < GEN_NUM; ++t) {
        int bad = 0, nonrep = 0, peek = 0, flat = 0;
        for (int m = 0; m < gen_nmodes(t); ++m)
            for (int ci = 0; ci < 5; ++ci) {
                gen_init(&a, t, m, chars[ci], 1234);
                gen_init(&b, t, m, chars[ci], 1234);
                float lo = 2, hi = -1;
                for (int i = 0; i < 5000; ++i) {
                    const float pk = gen_peek(&a);
                    const float v = gen_step(&a);
                    if (!(v >= 0 && v <= 1))
                        ++bad;
                    if (v != pk)
                        ++peek;
                    if (v != gen_step(&b))
                        ++nonrep;
                    lo = v < lo ? v : lo, hi = v > hi ? v : hi;
                }
                flat += hi - lo < 1e-4f && !(t == GEN_CHAOS && ci == 0) && !(t == GEN_NET && ci == 0);
            }
        snprintf(what, sizeof(what), "%-6s %d modes x 5 characters: in 0..1, repeatable, peek = step", gen_name(t),
                 gen_nmodes(t));
        check(!bad && !nonrep && !peek, what);
        snprintf(what, sizeof(what), "%-6s never stuck on one value (but where it should)", gen_name(t));
        check(!flat, what);
    }
    gen_init(&a, GEN_WALK, 0, 0.3f, 1);
    gen_init(&b, GEN_WALK, 0, 0.3f, 2);
    int same = 0;
    for (int i = 0; i < 100; ++i)
        same += gen_step(&a) == gen_step(&b);
    check(same < 5, "another seed, another stream");

    float m, sd, ac, edge, d, m2, sd2, ac2, edge2, d2;

    printf("markov (8 states): the character from habits to punishment\n");
    const float hm = entropy_states(GEN_MARKOV, 6, -1, 7, 8), h0 = entropy_states(GEN_MARKOV, 6, 0, 7, 8),
                hp = entropy_states(GEN_MARKOV, 6, 1, 7, 8);
    printf("    state entropy (bits, max 3): habits %.2f  as is %.2f  punish %.2f\n", hm, h0, hp);
    check(hp > h0 && h0 > hm, "punishing spreads the states, rewarding narrows them");
    check(hp > 2.8f, "punish: close to uniform (the rare ones come out)");

    printf("walk: step size and barriers\n");
    stats(GEN_WALK, 0, 0.05f, 3, 100, 20000, &m, &sd, &ac, &edge, &d);
    stats(GEN_WALK, 0, 1.0f, 3, 100, 20000, &m2, &sd2, &ac2, &edge2, &d2);
    printf("    mean |step|: small %.4f  large %.4f\n", d, d2);
    check(d2 > 10 * d, "|character| sets the step size");
    stats(GEN_WALK, 0, -1.0f, 3, 100, 20000, &m, &sd, &ac, &edge, &d);
    printf("    time at the edges: sticky %.2f  elastic %.2f\n", edge, edge2);
    check(edge > 2 * edge2, "negative: sticky barriers (rests at the edges)");
    {
        float sac[2];
        for (int mode = 0; mode < 2; ++mode) {
            static struct gen g;
            gen_init(&g, GEN_WALK, mode, 0.4f, 3);
            float p = gen_step(&g), pd = 0;
            double s = 0, s2 = 0, sxy = 0;
            const int N = 20000;
            for (int i = 0; i < N; ++i) {
                const float v = gen_step(&g), dd = v - p;
                s += dd, s2 += (double)dd * dd, sxy += (double)dd * pd;
                pd = dd, p = v;
            }
            const double mm = s / N, var = s2 / N - mm * mm;
            sac[mode] = (float)((sxy / N - mm * mm) / var);
        }
        printf("    lag-1 autocorrelation of the steps: 1st order %.3f  2nd order %.3f\n", sac[0], sac[1]);
        check(fabsf(sac[0]) < 0.1f && sac[1] > 0.5f, "second order: momentum (steps carry on)");
    }

    printf("chaos (logistic): order -> doubling -> chaos\n");
    {
        static struct gen g;
        for (int ci = 0; ci < 3; ++ci) {
            const float c = ci == 0 ? -1 : ci == 1 ? -0.1f : 1;
            gen_init(&g, GEN_CHAOS, 0, c, 9);
            for (int i = 0; i < 2000; ++i)
                gen_step(&g);
            float vals[64];
            int nd = 0;
            for (int i = 0; i < 64; ++i) {
                const float v = gen_step(&g);
                int dup = 0;
                for (int j = 0; j < nd; ++j)
                    dup |= fabsf(vals[j] - v) < 1e-3f;
                if (!dup)
                    vals[nd++] = v;
            }
            printf("    character %+.1f: %d distinct values in 64 steps\n", c, nd);
            if (ci == 0)
                check(nd == 1, "-1: a fixed point");
            else if (ci == 1)
                check(nd == 2, "-0.1 (mu 3.34): period 2");
            else
                check(nd > 50, "+1: chaos");
        }
    }

    printf("net: plasticity\n");
    for (int mode = 0; mode < 3; ++mode) {
        static struct gen g;
        static float rows[1200][GEN_NET_MAX];
        int per[2];
        for (int ci = 0; ci < 2; ++ci) {
            gen_init(&g, GEN_NET, mode, ci ? 1.0f : -1.0f, 5);
            const int n = g.s.nt.n;
            for (int r = 0; r < 1200; ++r) {
                for (int j = 0; j < n; ++j)
                    gen_step(&g);
                memcpy(rows[r], g.s.nt.row, sizeof(rows[r]));
            }
            per[ci] = -1;
            for (int p = 1; p <= 300 && per[ci] < 0; ++p) {
                int ok = 1;
                for (int r = 800; r < 800 + 2 * p && r + p < 1200; ++r)
                    for (int j = 0; j < n; ++j)
                        ok &= fabsf(rows[r][j] - rows[r + p][j]) < 1e-4f;
                if (ok)
                    per[ci] = p;
            }
        }
        printf("    %2d neurons: rows repeat every %d (character -1), %d (+1; -1 = never)\n", 4 << mode, per[0],
               per[1]);
        snprintf(what, sizeof(what), "%d neurons: -1 settles into a repeating row, +1 keeps changing", 4 << mode);
        check(per[0] > 0 && per[0] <= 4 && per[1] < 0, what);
    }

    printf("1/f: colour from white to brown\n");
    float acs[3];
    for (int ci = 0; ci < 3; ++ci) {
        stats(GEN_PINK, 6, (float)ci - 1, 11, 2000, 40000, &m, &sd, &acs[ci], &edge, &d);
    }
    printf("    lag-1 autocorrelation: white %.2f  1/f %.2f  brown %.2f\n", acs[0], acs[1], acs[2]);
    check(acs[0] < acs[1] && acs[1] < acs[2], "the character colours it");

    printf("sieve: residue classes\n");
    {
        static struct gen g;
        gen_init(&g, GEN_SIEVE, 0, -1, 21); /* one class: modulus 3 */
        int per = 1, bin = 1;
        float v[30];
        for (int i = 0; i < 30; ++i) {
            v[i] = gen_step(&g);
            bin &= v[i] == 0 || v[i] == 1;
        }
        for (int i = 3; i < 30; ++i)
            per &= v[i] == v[i - 3];
        check(bin && per, "one class: on / off, period = its modulus");
        gen_init(&a, GEN_SIEVE, 0, 1, 21);
        gen_init(&b, GEN_SIEVE, 0, 1, 21);
        for (int i = 0; i < 30030; ++i)
            gen_step(&b);
        int eq = 1;
        for (int i = 0; i < 500; ++i)
            eq &= gen_step(&a) == gen_step(&b);
        check(eq, "six classes: period = lcm(3, 5, 7, 2, 11, 13) = 30030");
    }

    printf("cost:\n");
    for (int t = 0; t < GEN_NUM; ++t) {
        static struct gen g;
        gen_init(&g, t, gen_nmodes(t) - 1, 0.5f, 3);
        const clock_t c0 = clock();
        float acc = 0;
        for (int i = 0; i < 200000; ++i)
            acc += gen_step(&g);
        const double us = (double)(clock() - c0) / CLOCKS_PER_SEC * 1e6 / 200000;
        printf("    %-6s largest mode: %.3f us a step on this PC (%g)\n", gen_name(t), us, acc > 0 ? 1.0 : 0.0);
    }
    printf("    struct gen: %zu bytes\n", sizeof(struct gen));

    printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
    return fails != 0;
}
