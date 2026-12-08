/* The cutter's rhythm page (esp/cutter/cutter.c, CC 31..): Messiaen's principles on the phrase's
 * rhythm. Checks each principle against its definition, the mirror and the prime cycle, that the
 * hits follow the tala across the bar lines, that CC 39 .. 42 change nothing, and the page's switch
 * (CC 46): off is at rest with the knobs kept; mid-phrase, off brings the phrase's own bars back and
 * on grows a tala from the current bar (the knobs at rest: the baseline comparison of
 * host/cutter_sim, see the end of this file).
 *
 *   gcc -O2 -Wall -Wextra -Iesp/cutter host/test_cutter_rhythm.c esp/cutter/cutter.c -lm -o build/host/test_cutter_rhythm && build/host/test_cutter_rhythm
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cutter.h"

static int fails;
static void check(int ok, const char* what) {
    printf("  %-70s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok)
        ++fails;
}

static void cc(struct cutter* c, int n, int v) {
    const struct smp_event e = {EV_CC, 0, (uint8_t)n, (uint8_t)v, 0};
    cut_rx(c, &e);
}
static void start(struct cutter* c, uint32_t seed, int preset) {
    cut_init(c, seed);
    cut_preset(c, preset);
}
static void go(struct cutter* c) {
    const struct smp_event st = {EV_START, 0, 0, 0, 0}, b = {EV_BPM, 0, 0, 0, 173500}, own = {EV_OWNER, 0, 0, 1, 16};
    cut_rx(c, &st);
    cut_rx(c, &b);
    cut_rx(c, &own);
}
static void tick(struct cutter* c, uint32_t s) {
    const struct smp_event t = {EV_TICK, 1, 1, 0, (int32_t)s};
    cut_clock(c, (double)s * 60.0 / 173.5 / 8);
    cut_rx(c, &t);
}
static int sum(const uint8_t* d, int n) {
    int s = 0;
    for (int i = 0; i < n; ++i)
        s += d[i];
    return s;
}
static void show(const char* name, const uint8_t* d, int n) {
    printf("    %-6s |", name);
    for (int i = 0; i < n && i < 40; ++i)
        printf("%d%s", d[i], i + 1 < n ? "," : "");
    printf("%s| = %d\n", n > 40 ? ",..." : "", sum(d, n));
}

/* one phrase's tala with one principle, complexity 1 */
static void one_principle(struct cutter* c, int p, uint32_t seed) {
    start(c, seed, 2);
    cc(c, 17, 70); /* density */
    cc(c, 31, 22); /* complexity 1 (22 * 6 / 127 = 1.04) */
    cc(c, 32, p * 128 / MP_NUM + 2);
    go(c);
    tick(c, 0);
}

int main(void) {
    static struct cutter c;
    char what[128];

    printf("each principle, once:\n");
    int ok_p[MP_NUM] = {0}, tried[MP_NUM] = {0};
    for (int p = 1; p < MP_NUM; ++p)
        for (uint32_t seed = 1; seed <= 60; ++seed) {
            one_principle(&c, p, seed);
            if (c.tala_nops != 1 || c.tala_ops[0] != p)
                continue;
            ++tried[p];
            const uint8_t *s = c.tala_seed, *t = c.tala;
            const int sn = c.tala_seed_n, tn = c.tala_n, S = sum(s, sn), T = sum(t, tn);
            int good = 0;
            switch (p) {
            case MP_DOTS: { /* one value x 3/2 or x 2/3, the rest equal */
                int diff = 0, okv = 1;
                for (int i = 0; i < sn && tn == sn; ++i)
                    if (s[i] != t[i]) {
                        ++diff;
                        okv &= t[i] == s[i] + s[i] / 2 || (s[i] % 3 == 0 && t[i] == s[i] * 2 / 3);
                    }
                good = tn == sn && diff == 1 && okv;
                break;
            }
            case MP_ADDED: good = tn == sn + 1 && T == S + 1; break;
            case MP_EXPAND: { /* four statements: one value +0 +1 +2 +1 */
                good = tn == 4 * sn;
                int k = -1;
                for (int i = 0; i < sn && good; ++i)
                    if (t[sn + i] != s[i])
                        k = i;
                good = good && k >= 0 && t[sn + k] == s[k] + 1 && t[2 * sn + k] == s[k] + 2 && t[3 * sn + k] == s[k] + 1;
                break;
            }
            case MP_AUGMENT: { /* followed by x2 or /2 */
                int x2 = tn == 2 * sn, d2 = tn == 2 * sn;
                for (int i = 0; i < sn && tn == 2 * sn; ++i) {
                    x2 &= t[sn + i] == 2 * s[i];
                    d2 &= t[sn + i] * 2 == s[i];
                }
                good = x2 || d2;
                break;
            }
            case MP_INEXACT: { /* the same within a 16th */
                int x2 = tn == 2 * sn, d2 = tn == 2 * sn;
                for (int i = 0; i < sn && tn == 2 * sn; ++i) {
                    x2 &= abs(t[sn + i] - 2 * s[i]) <= 1;
                    d2 &= abs(t[sn + i] - s[i] / 2) <= 1;
                }
                good = x2 || d2;
                break;
            }
            case MP_CHROMATIC: { /* steps of one, the remainder on the longest end */
                good = T == S && tn >= 2;
                const int up = t[1] > t[0];
                for (int i = 1; i + 1 < tn && good; ++i)
                    good &= t[i] == t[i - 1] + (up ? 1 : -1) || (!up && i == 1);
                break;
            }
            case MP_DISSOCIATE: /* a split a 16th off, or a merge (same length) */
                good = (tn == sn + 1 && abs(T - S) == 1) || (tn < sn && T == S);
                break;
            case MP_GREEK: { /* the tala's other values kept, the foot in units u and 2u */
                good = tn >= 2 && abs(T - S) <= S / 2 + 2;
                break;
            }
            }
            if (good)
                ++ok_p[p];
            else if (ok_p[p] == 0 && tried[p] < 3) {
                show("seed", s, sn);
                show("tala", t, tn);
            }
        }
    for (int p = 1; p < MP_NUM; ++p) {
        snprintf(what, sizeof(what), "%-20s %2d of %2d phrases as defined", cut_principle_name(p), ok_p[p], tried[p]);
        check(tried[p] > 5 && ok_p[p] == tried[p], what);
    }

    printf("examples (all principles, complexity 6, mirror, cycle):\n");
    start(&c, 99, 2);
    cc(&c, 31, 127);
    go(&c);
    tick(&c, 0);
    show("seed", c.tala_seed, c.tala_seed_n);
    printf("    ops   ");
    for (int i = 0; i < c.tala_nops; ++i)
        printf(" %s", cut_principle_name(c.tala_ops[i]));
    printf("\n");
    show("tala", c.tala, c.tala_n);

    const int primes[] = {5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47};
    int pal = 1;
    for (uint32_t seed = 1; seed <= 40; ++seed) {
        start(&c, seed, 2);
        cc(&c, 31, 60);
        cc(&c, 34, 127); /* always mirrored */
        go(&c);
        tick(&c, 0);
        for (int i = 0; i < c.tala_n; ++i)
            pal &= c.tala[i] == c.tala[c.tala_n - 1 - i];
        if (seed == 1)
            show("mirror", c.tala, c.tala_n);
    }
    check(pal, "mirror 127: every tala non-retrogradable");
    int pc = 1;
    for (uint32_t seed = 1; seed <= 40; ++seed)
        for (int k = 0; k < 13; k += 3) {
            start(&c, seed, 2);
            cc(&c, 31, 100);
            cc(&c, 34, 127);
            cc(&c, 33, (k + 2) * 128 / 15 + 3);
            go(&c);
            tick(&c, 0);
            for (int i = 0; i < c.tala_n; ++i)
                pc &= c.tala[i] == c.tala[c.tala_n - 1 - i];
            pc &= sum(c.tala, c.tala_n) == primes[k];
        }
    check(pc, "mirror + a prime cycle: still non-retrogradable, the prime length");

    int prime_ok = 1;
    for (int k = 0; k < 13; ++k)
        for (uint32_t seed = 1; seed <= 10; ++seed) {
            start(&c, seed, 2);
            cc(&c, 31, 60);
            cc(&c, 33, (k + 2) * 128 / 15 + 3);
            go(&c);
            tick(&c, 0);
            prime_ok &= sum(c.tala, c.tala_n) == primes[k];
        }
    check(prime_ok, "cycle: the tala's length is the prime asked for (5 .. 47)");
    int auto_ok = 1;
    for (uint32_t seed = 1; seed <= 30; ++seed) {
        start(&c, seed, 2);
        cc(&c, 31, 80);
        cc(&c, 33, 1 * 128 / 15 + 3); /* the next prime */
        go(&c);
        tick(&c, 0);
        const int L = sum(c.tala, c.tala_n);
        int pr = L > 1;
        for (int d = 2; d * d <= L; ++d)
            pr &= L % d != 0;
        auto_ok &= pr;
    }
    check(auto_ok, "cycle auto: a prime length");

    /* the hits are the tala's onsets, across the bar lines */
    int lay_ok = 1;
    for (uint32_t seed = 1; seed <= 30; ++seed) {
        start(&c, seed, 2);
        cc(&c, 31, 90);
        cc(&c, 33, 9 * 128 / 15 + 3); /* 23 */
        cc(&c, 25, 4);
        go(&c);
        tick(&c, 0);
        uint8_t want[64] = {0};
        int pos = c.tala_at, i = 0;
        while (pos < 64) {
            want[pos] = 1;
            pos += c.tala[i];
            i = (i + 1) % c.tala_n;
        }
        for (int q = 0; q < 64; ++q)
            lay_ok &= ((c.bar_pattern[q / 16] >> (q % 16)) & 1) == want[q];
    }
    check(lay_ok, "the bar patterns are the tala's onsets over the phrase");

    /* CC 39 .. 42 (Risset's, taken out): they change nothing; the same hits, frame for frame */
    printf("CC 39 .. 42 unused:\n");
    {
        static struct cutter a, b;
        start(&a, 7, 2);
        start(&b, 7, 2);
        cc(&b, 39, 127), cc(&b, 40, 0), cc(&b, 41, 127), cc(&b, 42, 127);
        go(&a);
        go(&b);
        int same = 1, n = 0;
        struct cut_frame fa, fb;
        for (uint32_t s = 0; s < 32 * 16; ++s) {
            tick(&a, s);
            tick(&b, s);
            const double t = (double)s * 60.0 / 173.5 / 8;
            for (;;) {
                const int ga = cut_pop(&a, t + 1e-9, &fa), gb = cut_pop(&b, t + 1e-9, &fb);
                if (ga != gb) {
                    same = 0;
                    break;
                }
                if (!ga)
                    break;
                ++n;
                same &= fa.n == fb.n && fa.due == fb.due && !memcmp(fa.ev, fb.ev, sizeof(fa.ev[0]) * (size_t)fa.n);
            }
        }
        snprintf(what, sizeof(what), "%d frames the same with CC 39 .. 42 turned", n);
        check(same && n > 100, what);
    }

    printf("the switch (CC 46):\n");
    {
        static struct cutter a, b;
        int same_all = 1, n_all = 0;
        for (int preset = 0; preset < cut_npresets(); ++preset) {
            start(&a, 21 + preset, preset);
            start(&b, 21 + preset, preset);
            cc(&b, 31, 127), cc(&b, 32, 0), cc(&b, 33, 40), cc(&b, 34, 90), cc(&b, 46, 0);
            go(&a);
            go(&b);
            struct cut_frame fa, fb;
            for (uint32_t s = 0; s < 32 * 16; ++s) {
                tick(&a, s);
                tick(&b, s);
                const double t = (double)s * 60.0 / 173.5 / 8;
                for (;;) {
                    const int ga = cut_pop(&a, t + 1e-9, &fa), gb = cut_pop(&b, t + 1e-9, &fb);
                    if (ga != gb) {
                        same_all = 0;
                        break;
                    }
                    if (!ga)
                        break;
                    ++n_all;
                    same_all &= fa.n == fb.n && fa.due == fb.due &&
                                !memcmp(fa.ev, fb.ev, sizeof(fa.ev[0]) * (size_t)fa.n);
                }
            }
            same_all &= b.tala_n == 0 && b.p.x[CX_COMPLEXITY] == 127;
        }
        snprintf(what, sizeof(what), "off, the knobs up: %d frames as at rest (7 presets), the knobs kept", n_all);
        check(same_all && n_all > 500, what);

        /* mid-phrase (8 bars, switched in bar 2): off brings back the bars the phrase had before
           its tala (the same as with the page off from the start), the bars played stay */
        int off_ok = 1, on_ok = 1, back_ok = 1, tried = 0, changed = 0;
        for (uint32_t seed = 1; seed <= 40; ++seed) {
            start(&a, seed, 2), start(&b, seed, 2);
            for (struct cutter* c = &a; c; c = c == &a ? &b : 0) {
                cc(c, 25, 8), cc(c, 17, 70), cc(c, 31, 90), cc(c, 32, 0), cc(c, 33, 20);
                go(c);
            }
            cc(&a, 46, 0);
            for (uint32_t s = 0; s <= 64; ++s)
                tick(&a, s), tick(&b, s);
            if (b.tala_n == 0)
                continue;
            ++tried;
            uint16_t played[2] = {b.bar_pattern[0], b.bar_pattern[1]}, tala_bars[8];
            memcpy(tala_bars, b.bar_pattern, sizeof(tala_bars));
            cc(&b, 46, 0);
            off_ok &= b.tala_n == 0 && b.bar_pattern[0] == played[0] && b.bar_pattern[1] == played[1];
            for (int k = 2; k < 8; ++k)
                off_ok &= b.bar_pattern[k] == a.bar_pattern[k];
            /* on (from a page that was off): a tala from bar 2, bars 0 and 1 as they were */
            const uint16_t a01[2] = {a.bar_pattern[0], a.bar_pattern[1]};
            cc(&a, 46, 127);
            on_ok &= a.tala_n > 0 && a.tala_at >= 2 * 16 && a.bar_pattern[0] == a01[0] && a.bar_pattern[1] == a01[1];
            for (int k = 2; k < 8; ++k)
                changed += a.bar_pattern[k] != a.plain_pattern[k];
            /* and off again: exactly the plain bars */
            cc(&a, 46, 0);
            for (int k = 2; k < 8; ++k)
                back_ok &= a.bar_pattern[k] == a.plain_pattern[k];
            (void)tala_bars;
        }
        snprintf(what, sizeof(what), "off mid-phrase: the phrase's own bars back from bar 2 (%d seeds)", tried);
        check(tried > 20 && off_ok, what);
        snprintf(what, sizeof(what), "on mid-phrase: a tala from bar 2, the bars played kept (%d bars changed)", changed);
        check(on_ok && changed > tried, what);
        check(back_ok, "off again: the plain bars exactly");
    }

    printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
    printf("(the knobs at rest: compare host/cutter_sim's output with the code before this page)\n");
    return fails != 0;
}
