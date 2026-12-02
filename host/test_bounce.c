/* The LFOs' bounce (fw/synth_ctl.c bounce_warp) on the PC: the bounces' lengths and heights, the
 * order either way, the ball at rest, off at 0. --csv prints one cycle per setting for a plot.
 *
 *   gcc -O2 -Wall -Iinclude -Ifw host/test_bounce.c fw/synth_filt_ctl.c fw/scales.c -lm \
 *       -o build/test_bounce && build/test_bounce
 */
#include "../fw/synth_ctl.c"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int fails;
static void check(const char* what, int ok) {
    printf("  %-70s %s\n", what, ok ? "ok" : "FAIL");
    fails += !ok;
}
static uint32_t ph_of(double p) { return p >= 1.0 ? 0xFFFFFFFFu : (uint32_t)(p * 4294967296.0); }
static double frac(uint32_t ph) { return ph / 4294967296.0; }

int main(int argc, char** argv) {
    const uint32_t inc_slow = ph_of(1.0 / 3000); /* a 3000-tick cycle (4 s) */
    uint32_t w;
    int32_t a;

    for (int i = 0; i <= 256; ++i) /* the sine table, as sy_init fills it */
        g_sinq[i] = (int32_t)(sin(1.5707963267948966 * i / 256.0) * 65536.0 + 0.5);
    if (argc > 1 && !strcmp(argv[1], "--csv")) {
        const double bs[] = {0, 0.3, 0.6, 0.9, -0.6};
        printf("p");
        for (int i = 0; i < 5; ++i)
            printf(",b%g", bs[i]);
        printf("\n");
        for (int x = 0; x < 1000; ++x) {
            printf("%g", x / 1000.0);
            for (int i = 0; i < 5; ++i) {
                bounce_warp((int32_t)(bs[i] * 65536), ph_of(x / 1000.0), inc_slow, &w, &a);
                printf(",%g", mul16(lfo_shape(0, w, 0), a) / 65536.0); /* sine */
            }
            printf("\n");
        }
        return 0;
    }

    printf("bounce off\n");
    int same = 1;
    for (int x = 0; x < 1000; ++x) {
        const uint32_t p = ph_of(x / 1000.0);
        const int k = bounce_warp(0, p, inc_slow, &w, &a);
        same &= k == 0 && w == p && a == 65536;
        bounce_warp(300, p, inc_slow, &w, &a); /* under 1 % */
        same &= w == p && a == 65536;
    }
    check("0 (and under 1 %): the phase as it was, full height", same);

    printf("speeding up (+0.5: each bounce 0.45 of the one before)\n");
    const int32_t b = 32768;
    const double r = 0.45;
    int k = bounce_warp(b, ph_of(0.30), inc_slow, &w, &a);
    check("p 0.30: the first bounce, its phase 0.30 / 0.55, full height",
          k == 0 && fabs(frac(w) - 0.30 / 0.55) < 1e-4 && a == 65536);
    k = bounce_warp(b, ph_of(0.55 + 0.5 * 0.55 * r), inc_slow, &w, &a);
    check("halfway through the second: bounce 1, phase 0.5, height 0.45",
          k == 1 && fabs(frac(w) - 0.5) < 1e-3 && fabs(a / 65536.0 - r) < 1e-3);
    const double s2 = 0.55 + 0.55 * r; /* the third starts */
    k = bounce_warp(b, ph_of(s2 + 0.25 * 0.55 * r * r), inc_slow, &w, &a);
    check("a quarter into the third: bounce 2, phase 0.25, height 0.45^2",
          k == 2 && fabs(frac(w) - 0.25) < 1e-3 && fabs(a / 65536.0 - r * r) < 1e-3);
    int mono = 1, last = 0, rest_at = -1;
    for (int x = 0; x < 4000; ++x) {
        k = bounce_warp(b, ph_of(x / 4000.0), inc_slow, &w, &a);
        if (k < 0) {
            if (rest_at < 0)
                rest_at = x;
            continue;
        }
        mono &= rest_at < 0 && k >= last;
        last = k;
    }
    check("the bounces come in order, then the ball rests until the cycle ends", mono && rest_at > 3900);
    /* the shortest bounce shown: at least BOUNCE_MIN_TICKS ticks */
    double shortest = 1;
    for (int kk = 0; kk <= last; ++kk)
        shortest = fmin(shortest, pow(r, kk) * (1 - r));
    check("the shortest bounce shown lasts at least BOUNCE_MIN_TICKS ticks", shortest * 3000 >= BOUNCE_MIN_TICKS);

    printf("slowing down (-0.5: the drop reversed)\n");
    k = bounce_warp(-b, ph_of(1 - 0.30), inc_slow, &w, &a);
    check("p 0.70: the last (longest) bounce, its phase 0.25 / 0.55, full height",
          k == 0 && fabs(frac(w) - 0.25 / 0.55) < 1e-4 && a == 65536);
    k = bounce_warp(-b, ph_of(0.45 - 0.55 * r + 0.25 * 0.55 * r), inc_slow, &w, &a);
    check("a quarter into the one before: bounce 1, phase 0.25 (forwards), height 0.45",
          k == 1 && fabs(frac(w) - 0.25) < 1e-3 && fabs(a / 65536.0 - r) < 1e-3);
    k = bounce_warp(-b, ph_of(0.0005), inc_slow, &w, &a);
    check("the very start: at rest (too short to show)", k == -1 && a == 0);

    printf("a quick LFO (a 40-tick cycle)\n");
    int nb = 0;
    for (int x = 0; x < 4000; ++x) {
        k = bounce_warp(58982, ph_of(x / 4000.0), ph_of(1.0 / 40), &w, &a); /* +0.9: r 0.81 */
        nb = k > nb ? k : nb;
    }
    check("fewer bounces: only those of at least 6 ticks (7.6 and 6.2 here)", nb == 1);

    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails != 0;
}
