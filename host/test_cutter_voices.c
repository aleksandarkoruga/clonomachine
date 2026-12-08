/* Three cutters, one per sampler voice (esp/mpy/cutter/modcutter.c): the same CCs (shared
 * settings), their own dice, sample, loop length and history. Checks that each plays and listens to
 * its own voice only, that they differ but share the phrase grid, and that voice 0's cutter plays
 * as the single cutter did.
 *
 *   gcc -O2 -Wall -Wextra -Iinclude -Iesp/cutter host/test_cutter_voices.c esp/cutter/cutter.c -lm \
 *       -o build/host/test_cutter_voices && build/host/test_cutter_voices
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cutter.h"

static int fails;
static void check(int ok, const char* what) {
    printf("  %-72s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok)
        ++fails;
}

#define BPM 173.5
#define S32 (60.0 / BPM / 8)
#define N 3

static struct cutter g_c[N];

static void all(const struct smp_event* e) {
    for (int k = 0; k < N; ++k)
        cut_rx(&g_c[k], e);
}
static void cc(int n, int v) {
    const struct smp_event e = {EV_CC, 6, (uint8_t)n, (uint8_t)v, 0};
    all(&e);
}
static void owner(int slot, int on, int n16) {
    const struct smp_event e = {EV_OWNER, 0, (uint8_t)slot, (uint8_t)on, n16};
    all(&e);
}
static void load_buf(int slot, int buf) {
    const struct smp_event e = {EV_LOAD_BUF, 0, (uint8_t)slot, (uint8_t)buf, 0};
    all(&e);
}
static void init(int preset) {
    for (int k = 0; k < N; ++k) {
        cut_init(&g_c[k], 101 + 7919u * (uint32_t)k);
        cut_set_slot(&g_c[k], k);
        cut_preset(&g_c[k], preset);
    }
    const struct smp_event st = {EV_START, 0, 0, 0, 0}, b = {EV_BPM, 0, 0, 0, (int32_t)(BPM * 1000)};
    all(&st);
    all(&b);
}

/* per cutter: frames, events for another voice, trigger steps (bit per 32nd of the first 4 bars
   of each phrase, folded), the buffers it chose */
struct got {
    int frames, foreign, trig_one, phrases, bufs[256];
    uint8_t trig[16 * 128];
};
static struct got g_got[N];

static void run(uint32_t s0, uint32_t s1) {
    struct cut_frame f;
    for (uint32_t s = s0; s < s1; ++s) {
        const double t = s * S32;
        for (int k = 0; k < N; ++k) {
            cut_clock(&g_c[k], t);
            while (cut_pop(&g_c[k], t + 1e-9, &f)) {
                struct got* g = &g_got[k];
                ++g->frames;
                for (int i = 0; i < f.n; ++i) {
                    const struct smp_event* e = &f.ev[i];
                    if (e->type != EV_RAW_PARAM || e->a != k)
                        ++g->foreign;
                    else if (e->b == P_TRIG) { /* at its 32nd (frames from a tick pop on the next) */
                        const long at = lround(f.due / S32);
                        if (at >= 0 && at < 16 * 128)
                            g->trig[at] = 1;
                    }
                    else if (e->b == P_BUFNUM && e->value >= 0 && e->value < 256)
                        ++g->bufs[e->value];
                }
            }
        }
        const struct smp_event tk = {EV_TICK, 1, 1, 0, (int32_t)s};
        all(&tk);
    }
}

int main(void) {
    char what[160];
    printf("each cutter on its own voice:\n");
    init(2);
    cc(17, 90);
    memset(g_got, 0, sizeof(g_got));
    owner(1, 1, 32); /* only melody 1 handed over */
    run(0, 4 * 128);
    snprintf(what, sizeof(what), "melody 1's cutter plays (%d frames), the others are silent (%d, %d)", g_got[1].frames,
             g_got[0].frames, g_got[2].frames);
    check(g_got[1].frames > 50 && g_got[0].frames == 0 && g_got[2].frames == 0, what);
    check(g_got[1].foreign == 0, "its events are all for voice 1");
    check(g_c[1].n16 == 32 && g_c[0].n16 != 32 && g_c[2].n16 != 32, "its loop length (EV_OWNER's 16ths) is its own");
    load_buf(2, 7);
    check(g_c[2].p.base_buf == 7 && g_c[0].p.base_buf != 7 && g_c[1].p.base_buf != 7, "a voice's sample knob sets its cutter's sample only");

    printf("all three:\n");
    init(2);
    cc(17, 90), cc(16, 100), cc(28, 0); /* density, energy; each on its own sample */
    load_buf(0, 3), load_buf(1, 5), load_buf(2, 9);
    owner(0, 1, 16), owner(1, 1, 32), owner(2, 1, 64);
    memset(g_got, 0, sizeof(g_got));
    run(0, 16 * 128);
    int foreign = 0, same_ones = 1, differ01 = 0, differ12 = 0, own_buf = 1;
    for (int k = 0; k < N; ++k) {
        foreign += g_got[k].foreign;
        for (int b = 0; b < 256; ++b)
            if (g_got[k].bufs[b] && b != (k == 0 ? 3 : k == 1 ? 5 : 9))
                own_buf = 0;
    }
    for (uint32_t s = 0; s < 16 * 128; ++s) {
        if (s % 128 == 0) /* the phrase's one: every cutter hits it */
            same_ones &= g_got[0].trig[s] && g_got[1].trig[s] && g_got[2].trig[s];
        differ01 += g_got[0].trig[s] != g_got[1].trig[s];
        differ12 += g_got[1].trig[s] != g_got[2].trig[s];
    }
    snprintf(what, sizeof(what), "%d, %d, %d frames, every event for its own voice", g_got[0].frames, g_got[1].frames,
             g_got[2].frames);
    check(foreign == 0 && g_got[0].frames > 200 && g_got[1].frames > 200 && g_got[2].frames > 200, what);
    check(own_buf, "each plays its own voice's sample (the samples switch off)");
    check(same_ones, "the same phrase grid: all three hit each phrase's one");
    snprintf(what, sizeof(what), "their own dice: %d and %d of 2048 32nds trigger differently", differ01, differ12);
    check(differ01 > 40 && differ12 > 40, what);
    check(g_c[0].e.phrase_bars == g_c[2].e.phrase_bars && g_c[0].preset == g_c[2].preset &&
              g_c[0].p.knob[CK_DENSITY] == g_c[2].p.knob[CK_DENSITY],
          "the same settings from the same CCs");
    check(g_c[0].takes == 16 && g_c[1].takes == 16 && g_c[2].takes == 16, "each hears its own takes (16 phrases)");

    printf("handing back:\n");
    owner(1, 0, 32);
    memset(g_got, 0, sizeof(g_got));
    run(16 * 128, 20 * 128);
    snprintf(what, sizeof(what), "melody 1 back to MIDI: its cutter silent, the others play on (%d, %d)",
             g_got[0].frames, g_got[2].frames);
    check(g_got[1].frames == 0 && g_got[0].frames > 20 && g_got[2].frames > 20, what);
    const uint32_t t1 = g_c[1].takes;
    owner(1, 1, 32);
    run(20 * 128, 22 * 128);
    check(g_c[1].takes == t1 + 2, "and back to the cutter: it hears again");

    printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
    return fails != 0;
}
