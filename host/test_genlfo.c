/* The synth's generator LFOs end to end on the PC: the real fw/synth_ctl.c (struct sy_gen) and the
 * ESP's esp/gen/genlink.c with a link between them that delays each event, checked against the
 * generator run on its own (esp/gen/gen.c). A step never waits for the link while the link is
 * quicker than a step; a late link catches up; a new seed drops the older stream's values in
 * flight; an ESP restart starts each stream from its seed again; the synced ones step on the 32nd
 * grid, the free ones on their rate; the classic shapes stay classic; lfoNMode's choices follow
 * the shape.
 *
 *   gcc -O2 -Wall -Iinclude -Ifw host/test_genlfo.c fw/synth_ctl.c fw/synth_filt_ctl.c fw/scales.c \
 *       esp/gen/gen.c esp/gen/genlink.c -lm -o build/test_genlfo && build/test_genlfo
 */
#include <stdio.h>
#include <string.h>

#include "../esp/gen/gen.h"
#include "../esp/gen/genlink.h"
#include "../fw/synth_ctl.h"
#include "../include/sampler_events.h"
#include "../include/synth_params.h"

static int fails;
static void check(int ok, const char* what) {
    printf("  %-74s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok)
        ++fails;
}

static void wr(uint32_t a, uint32_t d) { (void)a, (void)d; }
static struct sy_state S;
static struct genlink GL;

static void set(int p, double v) { sy_set_natural(&S, p, (int32_t)(v * 65536)); }
static int lfo(int l, int k) { return SP_LFO1SHAPE + 7 * l + k; } /* k: 0 shape 1 rate 2 sync 3 mode 6 phase */

/* ---- the link: each event due a few control ticks later ---- */
#define QN 8192
static struct { struct smp_event e; long due; } q_up[QN], q_down[QN]; /* FPGA -> ESP, ESP -> FPGA */
static int n_up, n_down;
static long now_tick;
static int delay_up = 3, delay_down = 3;
static void push(int up, const struct smp_event* e) {
    if (up && n_up < QN)
        q_up[n_up].e = *e, q_up[n_up++].due = now_tick + delay_up;
    else if (!up && n_down < QN)
        q_down[n_down].e = *e, q_down[n_down++].due = now_tick + delay_down;
}
static int esp_stalled;
static void deliver(void) {
    if (esp_stalled)
        return;
    int k = 0;
    for (int i = 0; i < n_up; ++i)
        if (q_up[i].due <= now_tick)
            genlink_rx(&GL, &q_up[i].e);
        else
            q_up[k++] = q_up[i];
    n_up = k;
    struct smp_event out[16];
    int n;
    while ((n = genlink_pop(&GL, out, 16)) > 0)
        for (int i = 0; i < n; ++i)
            push(0, &out[i]);
    k = 0;
    for (int i = 0; i < n_down; ++i)
        if (q_down[i].due <= now_tick)
            sy_gen_in(&S, q_down[i].e.chan, q_down[i].e.b, q_down[i].e.value);
        else
            q_down[k++] = q_down[i];
    n_down = k;
}
static int confs; /* EV_GEN_CONF sent */
static void board_out(void) {
    struct smp_event e[SY_GEN_EVENTS];
    const int n = sy_gen_events(&S, e);
    for (int i = 0; i < n; ++i) {
        confs += e[i].type == EV_GEN_CONF;
        push(1, &e[i]);
    }
}

/* ---- the transport: 120 bpm, a 32nd every 47 control ticks (750 a second) ---- */
#define T32 47
static uint32_t step32;
static void tick(void) { /* one control tick, as fw/synth.c and fw/esplink.c run it */
    if (now_tick % T32 == 0)
        sy_gen_tick32(&S, step32++);
    sy_tick(&S);
    board_out();
    deliver();
    ++now_tick;
}

/* the reference: the generator on its own, from the same knobs */
static struct gen R;
static uint32_t r_steps;
static void ref_init(int type, int mode, double character, uint32_t seed) {
    gen_init(&R, type, mode, (float)character, seed);
    r_steps = 0;
}
static int32_t q16(float v) {
    v = v < 0 ? 0 : v > 1 ? 1 : v;
    return (int32_t)(v * 65536.0f + 0.5f);
}
/* run until the board took n more steps on LFO l; count the steps whose value wasn't the
   generator's at that step when it was taken (and, after, once the link has delivered) */
static int run_steps(int l, int n, int* late_after) {
    int wrong = 0, late = 0;
    const uint32_t until = S.gen[l].steps + (uint32_t)n;
    while (S.gen[l].steps < until) {
        const uint32_t before = S.gen[l].steps;
        if (now_tick % T32 == 0)
            sy_gen_tick32(&S, step32++);
        sy_tick(&S);
        if (S.gen[l].steps != before) { /* a step this tick: its value at once */
            while (r_steps < S.gen[l].steps) {
                gen_step(&R);
                ++r_steps;
            }
            wrong += S.gen[l].cur != q16(gen_value(&R));
        }
        board_out();
        deliver();
        ++now_tick;
        if (S.gen[l].steps == r_steps && r_steps > 0)
            late += S.gen[l].cur != q16(gen_value(&R)) && S.gen[l].steps != before;
    }
    if (late_after)
        *late_after = late;
    return wrong;
}

static void settle(int ticks) {
    while (ticks-- > 0)
        tick();
}

int main(void) {
    sy_init(&S, 48000u << 16, wr);
    sy_set_bpm(&S, 120000);
    genlink_init(&GL);
    sy_gen_resend(&S); /* the link comes up */
    settle(10);

    printf("generator LFOs:\n");
    check(S.gen[0].type == -1 && S.gen[3].type == -1, "the default patch: classic shapes");
    check(sy_lfo_mode_states(&S, 0) == 3, "a classic shape: three modes (per note, one cycle, free)");

    /* each generator, synced at 2 cycles a beat (a step every 4 32nds), the link 3 ticks a way */
    for (int t = 0; t < GEN_NUM; ++t) {
        const int mode = gen_nmodes(t) - 1;
        set(lfo(0, 2), 1);   /* synced */
        set(lfo(0, 1), 2);   /* 2 cycles a beat */
        set(lfo(0, 3), mode);
        set(lfo(0, 6), 0.25);
        set(SP_LFO1BOUNCE, 0.3);
        set(lfo(0, 0), SY_GEN_SHAPE + t);
        ref_init(t, mode, (double)S.gen[0].character / 65536.0, S.gen[0].seed);
        char what[96];
        snprintf(what, sizeof(what), "%-6s mode %2d: shape %d, %2d modes", gen_name(t), mode, SY_GEN_SHAPE + t, gen_nmodes(t));
        check(S.gen[0].type == t && sy_lfo_mode_states(&S, 0) == gen_nmodes(t), what);
        settle(2 * T32); /* the first values in */
        const uint32_t s0 = S.gen[0].steps;
        while (r_steps < s0) {
            gen_step(&R);
            ++r_steps;
        }
        const int wrong = run_steps(0, 200, NULL);
        snprintf(what, sizeof(what), "%-6s 200 steps, each the generator's value when taken (%d not)", gen_name(t), wrong);
        check(wrong == 0, what);
        { /* the E16's LFO view: the last steps as they were taken, 0..126 */
            struct gen G2;
            gen_init(&G2, t, mode, (float)((double)S.gen[0].character / 65536.0), S.gen[0].seed);
            uint8_t want[SY_GEN_TRACE], got[SY_GEN_TRACE];
            uint32_t ver;
            const uint32_t N = S.gen[0].steps;
            for (uint32_t k = 0; k <= N; ++k) {
                if (k)
                    gen_step(&G2);
                if (k + SY_GEN_TRACE > N)
                    want[k + SY_GEN_TRACE - 1 - N] = (uint8_t)((q16(gen_value(&G2)) * 126 + 32768) >> 16);
            }
            const int n = sy_gen_trace(&S, 0, got, SY_GEN_TRACE, &ver);
            snprintf(what, sizeof(what), "%-6s the E16's view: its last %d steps", gen_name(t), SY_GEN_TRACE);
            check(n == SY_GEN_TRACE && !memcmp(got, want, SY_GEN_TRACE), what);
        }
    }

    /* the grid: 2^e steps a beat, on the 32nds */
    {
        const double rates[] = {8, 4, 2, 1, 0.5, 0.25};
        const int want[] = {64, 32, 16, 8, 4, 2}; /* steps in 64 32nds (8 beats) */
        set(lfo(0, 0), SY_GEN_SHAPE + GEN_SIEVE);
        for (int i = 0; i < 6; ++i) {
            set(lfo(0, 1), rates[i]);
            settle(T32 - (int)(now_tick % T32)); /* to the next 32nd */
            const uint32_t a = S.gen[0].steps;
            for (int k = 0; k < 64 * T32; ++k)
                tick();
            char what[96];
            snprintf(what, sizeof(what), "synced at %.2f cycles a beat: %u steps in 8 beats (want %d)", rates[i],
                     S.gen[0].steps - a, want[i]);
            check((int)(S.gen[0].steps - a) == want[i], what);
        }
    }

    /* free running: on its own phase at its rate */
    {
        set(lfo(0, 2), 0);
        set(lfo(0, 1), 5);
        const uint32_t a = S.gen[0].steps;
        settle(750 * 4); /* 4 s */
        const int n = (int)(S.gen[0].steps - a);
        char what[96];
        snprintf(what, sizeof(what), "free at 5 Hz: %d steps in 4 s", n);
        check(n >= 19 && n <= 21, what);
    }

    /* a late link (slower than a step) catches up, then every step is right again */
    {
        set(lfo(0, 2), 1);
        set(lfo(0, 1), 8); /* a step every 32nd: 47 ticks */
        set(lfo(0, 0), SY_GEN_SHAPE + GEN_WALK);
        set(lfo(0, 3), 1);
        ref_init(GEN_WALK, 1, (double)S.gen[0].character / 65536.0, S.gen[0].seed);
        settle(3 * T32);
        delay_up = delay_down = 60; /* 120 ticks a round trip */
        int dummy;
        const int wrong_slow = run_steps(0, 50, &dummy);
        delay_up = delay_down = 3;
        settle(4 * T32);
        const int wrong_fast = run_steps(0, 100, NULL);
        char what[96];
        snprintf(what, sizeof(what), "a link slower than a step: %d of 50 steps late, then 100 right (%d not)", wrong_slow,
                 wrong_fast);
        check(wrong_slow > 0 && wrong_fast == 0, what);
    }

    /* a new seed: the older stream's values still on their way are dropped */
    {
        delay_up = delay_down = 20;
        for (int k = 0; k < 4 * T32 && !n_down; ++k) /* till values are on their way */
            tick();
        set(lfo(0, 6), 0.7);
        ref_init(GEN_WALK, 1, (double)S.gen[0].character / 65536.0, S.gen[0].seed);
        const int pending_old = n_down;
        delay_up = delay_down = 3;
        settle(3 * T32);
        const int wrong = run_steps(0, 100, NULL);
        char what[96];
        snprintf(what, sizeof(what), "a new seed (%d older values in flight): the new stream, 100 right (%d not)", pending_old, wrong);
        check(pending_old > 0 && wrong == 0, what);
        set(lfo(0, 6), 0.25);
        ref_init(GEN_WALK, 1, (double)S.gen[0].character / 65536.0, S.gen[0].seed);
        settle(3 * T32);
        const uint32_t s0 = S.gen[0].steps;
        while (r_steps < s0) {
            gen_step(&R);
            ++r_steps;
        }
        check(run_steps(0, 50, NULL) == 0, "the seed back: the same stream as before, from its start");
    }

    /* the ESP stalls for 300 steps: it catches up a bit at a time (GL_CATCHUP), then all right */
    {
        esp_stalled = 1;
        settle(300 * T32);
        esp_stalled = 0;
        int ticks = 0;
        while (GL.at[0] + 2 < S.gen[0].steps && ticks < 100) {
            tick();
            ++ticks;
        }
        char what[96];
        snprintf(what, sizeof(what), "the ESP stalled 300 steps: caught up in %d ticks, a part a tick", ticks);
        check(ticks >= 3 && ticks < 20, what);
        settle(2 * T32);
        while (r_steps < S.gen[0].steps - 1) {
            gen_step(&R);
            ++r_steps;
        }
        check(run_steps(0, 100, NULL) == 0, "after it: 100 steps right");
    }

    /* the ESP restarts: the link comes up again, each stream from its seed */
    {
        genlink_init(&GL);
        n_up = n_down = 0;
        sy_gen_resend(&S);
        ref_init(GEN_WALK, 1, (double)S.gen[0].character / 65536.0, S.gen[0].seed);
        check(S.gen[0].steps == 0, "the ESP restarted: the stream starts again");
        settle(3 * T32);
        const uint32_t s0 = S.gen[0].steps;
        while (r_steps < s0) {
            gen_step(&R);
            ++r_steps;
        }
        check(run_steps(0, 100, NULL) == 0, "after the restart: 100 steps right");
    }

    /* the shape's edge, the classic modes, no stream for a classic shape */
    {
        set(lfo(1, 3), 9);
        set(lfo(1, 0), 5.4);
        check(S.gen[1].type == -1, "shape 5.4: still sample and hold");
        settle(5);
        const int c0 = confs;
        settle(500);
        check(confs == c0, "a classic shape: nothing to tell the ESP");
        set(lfo(1, 0), 5.6);
        check(S.gen[1].type == GEN_MARKOV && S.gen[1].mode == 9, "shape 5.6: markov, mode 9 (11 states)");
        set(lfo(1, 0), 11);
        check(S.gen[1].type == GEN_SIEVE && S.gen[1].mode == 4, "shape 11: sieve, mode 9 read as its last (4)");
        set(lfo(1, 0), 2);
        check(S.gen[1].type == -1 && sy_lfo_mode_states(&S, 1) == 3, "back to a saw: classic, three modes");
    }

    /* a voice reads the generator: its LFO source is the value now, through delay and rise */
    {
        set(lfo(2, 0), SY_GEN_SHAPE + GEN_CHAOS);
        set(lfo(2, 2), 1);
        set(lfo(2, 1), 4);
        set(SP_LFO3DELAY, 0);
        set(SP_LFO3RISE, 0);
        settle(4 * T32);
        sy_note_on(&S, 60, 100, 0);
        settle(T32);
        const uint32_t ph = S.v[0].lfo[2].ph;
        settle(T32);
        check(S.v[0].lfo[2].ph == ph, "a voice's own phase stands still for a generator");
        sy_note_off(&S, 60, 0);
        settle(400);
    }

    printf(fails ? "%d FAILED\n" : "all ok\n", fails);
    return fails != 0;
}
