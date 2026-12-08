/* The system routes (fw/sysroute.c) against stand-ins for the voices, the reverb and the cutter's
 * link; and their sources in the synth (fw/synth_ctl.c sy_lfo_global), and that presets skip them.
 *
 *   gcc -O2 -Wall -Iinclude -Ifw host/test_sysroute.c fw/sysroute.c fw/synth_ctl.c fw/synth_filt_ctl.c \
 *       fw/scales.c fw/synth_preset.c fw/jsonp.c -lm -o build/test_sysroute && build/test_sysroute
 *
 * A voice's control stands in as the board keeps it: a natural value from the position (written)
 * and the position from that value (read), with the round trip's error, as mapping.c's LUTs and
 * square roots have. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../include/sysroute_list.h"
#include "../include/synth_params.h"
#include "midimap.h"
#include "synth_ctl.h"
#include "synth_preset.h"
#include "sysroute.h"

static int g_fail;
#define CHECK(c, ...)                                                                              \
    do {                                                                                           \
        if (!(c)) {                                                                                \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                                            \
            printf(__VA_ARGS__);                                                                   \
            printf("\n");                                                                          \
            ++g_fail;                                                                              \
        }                                                                                          \
    } while (0)

/* ---- stand-ins ------------------------------------------------------------------------------ */
static double g_nat[3][MT_NUM]; /* a voice control's natural value: x^2 (randPos-like), lossy */
static int g_voice_writes;
static int32_t pos_of(double nat) { return (int32_t)lrint(sqrt(nat) * 4096) * 16; } /* 12 bits back */
int32_t mapping_slot_get_raw(int s, int t) { return pos_of(g_nat[s][t]); }
void mapping_slot_mod(int s, int t, int32_t pos) {
    const double x = pos / 65536.0;
    g_nat[s][t] = x * x;
    ++g_voice_writes;
}
static void voice_turn(int s, int t, double pos) { g_nat[s][t] = pos * pos; } /* a Twister / MD write */

static int32_t g_rev[RK_NUM];
static int g_rev_writes;
int32_t reverb_knob_q16_raw(int k) { return g_rev[k]; }
void reverb_knob_q16(int k, int32_t q) {
    g_rev[k] = q < 0 ? 0 : q > 65536 ? 65536 : q;
    ++g_rev_writes;
}

static int g_cc[128], g_sent[128], g_nsent;
int esplink_cutter_cc_def(int cc) { return g_cc[cc]; }
void esplink_cutter_mod(int cc, int v) {
    g_sent[cc] = v;
    ++g_nsent;
}

/* ---- helpers -------------------------------------------------------------------------------- */
static struct sr_route R[SR_ROUTES];
static int32_t SRC[9];
static void route(int i, int src, int dst, double amt) {
    R[i].src = src;
    R[i].dst = dst;
    R[i].amt = (int32_t)lrint(amt * 65536);
}
static int dest_of(int kind, int a, int b) {
    for (int d = 1; d <= SR_NDST; ++d) {
        int k, x, y;
        if (sysroute_dest(d, &k, &x, &y) && k == kind && x == a && y == b)
            return d;
    }
    return -1;
}
static double vpos(int s, int t) { return mapping_slot_get_raw(s, t) / 65536.0; }
static int near(double a, double b, double tol) { return fabs(a - b) <= tol; }
static int cc_round(int32_t q) { return (int)(((int64_t)q * 127 + 32768) >> 16); }

static void reset(void) {
    memset(R, 0, sizeof(R));
    sysroute_apply(R, SRC); /* every destination back */
    memset(SRC, 0, sizeof(SRC));
    for (int s = 0; s < 3; ++s)
        for (int t = 0; t < MT_NUM; ++t)
            g_nat[s][t] = 0.25; /* position 0.5 */
    for (int k = 0; k < RK_NUM; ++k)
        g_rev[k] = 32768;
    for (int c = 0; c < 128; ++c)
        g_cc[c] = 64, g_sent[c] = -1;
    g_nsent = g_voice_writes = g_rev_writes = 0;
}

/* ---- the tests ------------------------------------------------------------------------------ */
static void lists(void) {
    CHECK(!strcmp(sysroute_dest_name(1), "drums rate"), "first destination %s", sysroute_dest_name(1));
    CHECK(!strcmp(sysroute_dest_name(SR_NDST), "cut agent"), "last %s", sysroute_dest_name(SR_NDST));
    CHECK(!strcmp(sysroute_source_name(1), "lfo1") && !strcmp(sysroute_source_name(8), "macro4"), "sources");
    /* srNDst's top is the list's */
    CHECK((int)lrint(sy_natural_of(SP_SR1DST, 65536)) == SR_NDST, "sr1Dst reaches %d, the list %d",
          (int)lrint(sy_natural_of(SP_SR1DST, 65536)), SR_NDST);
    CHECK((int)lrint(sy_natural_of(SP_SR1SRC, 65536)) == 8, "sr1Src: 9 sources");
    int kind, a, b;
    CHECK(sysroute_dest(dest_of(SR_KIND_VOICE, 1, MT_PITCH), &kind, &a, &b) && a == 1, "mel1 pitch is voice 1");
    CHECK(dest_of(SR_KIND_REVERB, 0, RK_DECAY) > 0 && dest_of(SR_KIND_CUTTER, 0, 34) > 0, "reverb decay, cut mirror");
    /* the time page's continuous knobs, appended (the saved routes keep their numbers) */
    static const int time_cc[] = {47, 50, 51, 52, 55, 56, 57, 58};
    for (int i = 0; i < 8; ++i)
        CHECK(dest_of(SR_KIND_CUTTER, 0, time_cc[i]) == 66 + i, "cut CC %d is destination %d", time_cc[i],
              dest_of(SR_KIND_CUTTER, 0, time_cc[i]));
    CHECK(dest_of(SR_KIND_CUTTER, 0, 48) < 0 && dest_of(SR_KIND_CUTTER, 0, 49) < 0,
          "the stepped haunt distance and memory aren't destinations");
}

static void voice_route(void) {
    reset();
    const int d = dest_of(SR_KIND_VOICE, 0, MT_RANDPOS);
    route(0, 1, d, 0.4);
    SRC[1] = 32768; /* lfo1 at +0.5 */
    sysroute_apply(R, SRC);
    CHECK(near(vpos(0, MT_RANDPOS), 0.7, 0.001), "0.5 + 0.4 x 0.5: %f", vpos(0, MT_RANDPOS));
    int32_t b;
    CHECK(sysroute_base(SR_KIND_VOICE, 0, MT_RANDPOS, &b) && near(b / 65536.0, 0.5, 0.001), "the knob reads 0.5");
    CHECK(!sysroute_base(SR_KIND_VOICE, 0, MT_RATE, &b), "an untouched control isn't a route's");
    /* an LFO moving for a long time: the knob stays put through the lossy round trips */
    for (int i = 0; i < 20000; ++i) {
        SRC[1] = (int32_t)lrint(65536 * sin(i * 0.013));
        sysroute_apply(R, SRC);
    }
    sysroute_base(SR_KIND_VOICE, 0, MT_RANDPOS, &b);
    CHECK(near(b / 65536.0, 0.5, 0.0005), "the knob after 20000 updates: %f", b / 65536.0);
    /* turned meanwhile (a Twister, the Machinedrum): the new knob, the route on top */
    voice_turn(0, MT_RANDPOS, 0.3);
    CHECK(sysroute_base(SR_KIND_VOICE, 0, MT_RANDPOS, &b) && near(b / 65536.0, 0.3, 0.001), "turned: %f", b / 65536.0);
    SRC[1] = -65536;
    sysroute_apply(R, SRC);
    CHECK(near(vpos(0, MT_RANDPOS), 0.0, 0.001), "0.3 - 0.4: clamped at 0, %f", vpos(0, MT_RANDPOS));
    SRC[1] = 65536;
    sysroute_apply(R, SRC);
    CHECK(near(vpos(0, MT_RANDPOS), 0.7, 0.001), "0.3 + 0.4: %f", vpos(0, MT_RANDPOS));
    /* the route gone: the knob as it was set */
    route(0, 0, d, 0.4);
    sysroute_apply(R, SRC);
    CHECK(near(vpos(0, MT_RANDPOS), 0.3, 0.001), "back to the knob: %f", vpos(0, MT_RANDPOS));
    CHECK(!sysroute_base(SR_KIND_VOICE, 0, MT_RANDPOS, &b), "no longer a route's");
    const int w = g_voice_writes;
    sysroute_apply(R, SRC);
    CHECK(g_voice_writes == w, "nothing written without routes");
}

static void sum_and_move(void) {
    reset();
    const int d1 = dest_of(SR_KIND_VOICE, 2, MT_PITCH), d2 = dest_of(SR_KIND_VOICE, 2, MT_RATE);
    route(0, 1, d1, 0.25);
    route(1, 5, d1, 0.1); /* macro1 too */
    SRC[1] = 65536, SRC[5] = 65536;
    sysroute_apply(R, SRC);
    CHECK(near(vpos(2, MT_PITCH), 0.85, 0.001), "two routes add: %f", vpos(2, MT_PITCH));
    route(0, 1, d2, 0.25); /* the first one moves to the rate */
    sysroute_apply(R, SRC);
    CHECK(near(vpos(2, MT_PITCH), 0.6, 0.001) && near(vpos(2, MT_RATE), 0.75, 0.001), "moved: pitch %f rate %f",
          vpos(2, MT_PITCH), vpos(2, MT_RATE));
    route(0, 1, 0, 0), route(1, 0, 0, 0);
    sysroute_apply(R, SRC);
    CHECK(near(vpos(2, MT_PITCH), 0.5, 0.001) && near(vpos(2, MT_RATE), 0.5, 0.001), "both back");
    /* four routes, four destinations; amounts past the range are clamped */
    for (int i = 0; i < 4; ++i)
        route(i, 1, dest_of(SR_KIND_VOICE, 1, MT_AMP + i), 1.0);
    sysroute_apply(R, SRC);
    for (int i = 0; i < 4; ++i)
        CHECK(near(vpos(1, MT_AMP + i), 1.0, 0.001), "four at once: %d %f", i, vpos(1, MT_AMP + i));
    memset(R, 0, sizeof(R));
    sysroute_apply(R, SRC);
    for (int i = 0; i < 4; ++i)
        CHECK(near(vpos(1, MT_AMP + i), 0.5, 0.001), "four back: %d", i);
}

static void reverb_route(void) {
    reset();
    route(0, 2, dest_of(SR_KIND_REVERB, 0, RK_DECAY), -0.5);
    SRC[2] = 65536;
    int moved = 0;
    for (int i = 0; i < 8; ++i) {
        const int w = g_rev_writes;
        sysroute_apply(R, SRC);
        moved += g_rev_writes != w;
    }
    CHECK(moved == 2, "the reverb a quarter as often: %d of 8", moved);
    CHECK(g_rev[RK_DECAY] == 0, "0.5 - 0.5: %d", g_rev[RK_DECAY]);
    int32_t b;
    CHECK(sysroute_base(SR_KIND_REVERB, 0, RK_DECAY, &b) && b == 32768, "its knob: %d", b);
    g_rev[RK_DECAY] = 49152; /* turned */
    for (int i = 0; i < 4; ++i)
        sysroute_apply(R, SRC);
    CHECK(g_rev[RK_DECAY] == 16384, "turned to 0.75, minus 0.5: %d", g_rev[RK_DECAY]);
    route(0, 0, 0, 0);
    sysroute_apply(R, SRC);
    CHECK(g_rev[RK_DECAY] == 49152, "back at once (not a quarter): %d", g_rev[RK_DECAY]);
}

static void cutter_route(void) {
    reset();
    const int d = dest_of(SR_KIND_CUTTER, 0, 16);
    g_cc[16] = 32;
    route(0, 6, d, 64.0 / 127); /* 64 CC steps */
    SRC[6] = 65536;                /* macro2 at the top */
    sysroute_apply(R, SRC);
    CHECK(g_sent[16] == 96, "32 + 64: %d", g_sent[16]);
    const int n = g_nsent;
    sysroute_apply(R, SRC);
    CHECK(g_nsent == n, "the same value isn't sent again");
    g_cc[16] = 100; /* the Machinedrum sent a new one (the link keeps it, the ESP has it) */
    sysroute_apply(R, SRC);
    CHECK(g_sent[16] == 127, "100 + 64, clamped: %d", g_sent[16]);
    int32_t b;
    CHECK(sysroute_base(SR_KIND_CUTTER, 0, 16, &b) && cc_round(b) == 100, "the knob reads 100");
    route(0, 0, 0, 0);
    sysroute_apply(R, SRC);
    CHECK(g_sent[16] == 100, "back: the CC as it came, %d", g_sent[16]);
    /* a route that never moved it sends nothing when it goes */
    route(0, 6, dest_of(SR_KIND_CUTTER, 0, 17), 0.5);
    SRC[6] = 0;
    g_cc[17] = 10;
    const int m = g_nsent;
    sysroute_apply(R, SRC);
    route(0, 0, 0, 0);
    sysroute_apply(R, SRC);
    CHECK(g_nsent == m + 1, "one send (10), none at the end: %d", g_nsent - m);
}

static void wr(uint32_t addr, uint32_t data) { (void)addr, (void)data; }
static void synth_sources(void) {
    static struct sy_state s;
    sy_init(&s, 48000u << 16, wr);
    /* lfo 1: a saw up, synced at one cycle a beat, its phase knob a quarter */
    sy_set_natural(&s, SP_LFO1SHAPE, 3 << 16);
    sy_set_natural(&s, SP_LFO1SYNC, 1 << 16);
    sy_set_natural(&s, SP_LFO1RATE, 1 << 16);
    sy_set_knob(&s, SP_LFO1PHASE, 16384);
    CHECK(s.lfo_sync[0] == 0, "synced at 2^0 cycles a beat: %d", s.lfo_sync[0]);
    const uint32_t rng = s.rng;
    for (uint32_t step = 0; step < 64; ++step) {
        sy_gen_tick32(&s, step);
        const double want = fmod(step / 8.0 + 0.25, 1.0) * 2 - 1, got = sy_lfo_global(&s, 0) / 65536.0;
        CHECK(near(got, want, 0.002), "step %u: %f, want %f", step, got, want);
        for (int k = 0; k < 10; ++k)
            sy_tick(&s);
    }
    CHECK(s.rng == rng, "the voices' random numbers untouched");
    /* free: it runs at its rate (2 Hz: a cycle in 375 ticks of 64 samples) */
    sy_set_natural(&s, SP_LFO1SYNC, 0);
    sy_set_natural(&s, SP_LFO1RATE, 2 << 16);
    const uint32_t ph = s.glfo_ph[0];
    for (int k = 0; k < 375; ++k)
        sy_tick(&s);
    const double cyc = (uint32_t)(s.glfo_ph[0] - ph) / 4294967296.0;
    CHECK(near(cyc, 0.0, 0.01) || near(cyc, 1.0, 0.01), "a cycle in 375 ticks: %f", cyc);
    /* S&H: a new value each cycle */
    sy_set_natural(&s, SP_LFO1SHAPE, 5 << 16);
    int changes = 0;
    int32_t last = sy_lfo_global(&s, 0);
    for (int k = 0; k < 375 * 10; ++k) {
        sy_tick(&s);
        const int32_t v = sy_lfo_global(&s, 0);
        changes += abs(v - last) > 64; /* the shape knob a hair under 5: the square's 1-LSB crossfade aside */
        last = v;
    }
    CHECK(changes >= 9 && changes <= 11, "S&H: 10 cycles, %d new values", changes);
    /* a generator: its value */
    s.gen[1].type = 0, s.gen[1].cur = 49152;
    CHECK(sy_lfo_global(&s, 1) == 32768, "a generator at 0.75: %d", sy_lfo_global(&s, 1));
}

static void not_in_presets(void) {
    for (int p = SP_SR1SRC; p <= SP_SR4AMT; ++p)
        CHECK(!spr_saved(p), "%s is not a preset's", sy_param_name(p));
    CHECK(spr_saved(SP_LFO4BOUNCE) && spr_saved(SP_MOD8AMT), "the synth's own routes are");
    CHECK(SP_SR4AMT == SP_NUM - 1, "appended last");
}



int main(void) {
    lists();
    voice_route();
    sum_and_move();
    reverb_route();
    cutter_route();
    synth_sources();
    not_in_presets();
    if (g_fail)
        printf("%d FAILED\n", g_fail);
    else
        printf("system routes: all checks pass\n");
    return g_fail != 0;
}
