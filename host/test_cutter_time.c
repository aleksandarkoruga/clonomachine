/* The cutter's time page (esp/cutter/cutter.c, CC 47..): heard time. Checks that the page at rest
 * changes nothing, that everything it adds stays on the 16th grid at rate 1, and each knob against
 * its definition: the haunt copies the old take, the forecast fulfils / betrays the history, ghosts
 * only where the old take had a hit, the eerie once a phrase at most, weird returns to the base
 * sample, the agent's rule every k 16ths for 1 .. 4 phrases.
 *
 *   gcc -O2 -Wall -Wextra -Iinclude -Iesp/cutter host/test_cutter_time.c esp/cutter/cutter.c -lm -o build/host/test_cutter_time && build/host/test_cutter_time
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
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
#define S16 (2 * S32)

static void cc(struct cutter* c, int n, int v) {
    const struct smp_event e = {EV_CC, 0, (uint8_t)n, (uint8_t)v, 0};
    cut_rx(c, &e);
}
static void start(struct cutter* c, uint32_t seed, int preset) {
    cut_init(c, seed);
    cut_preset(c, preset);
}
static void go(struct cutter* c) {
    const struct smp_event st = {EV_START, 0, 0, 0, 0}, b = {EV_BPM, 0, 0, 0, (int32_t)(BPM * 1000)},
                           own = {EV_OWNER, 0, 0, 1, 16};
    cut_rx(c, &st);
    cut_rx(c, &b);
    cut_rx(c, &own);
}

/* the frames of one run, with what each says */
struct fr {
    double due;
    int trig, gateoff, buf, s;
    float amp, rate, pos;
};
#define MAXF 20000
static struct fr g_f[MAXF];
static int g_nf;

static void collect(const struct cut_frame* f, int s) {
    if (g_nf >= MAXF)
        return;
    struct fr* o = &g_f[g_nf++];
    memset(o, 0, sizeof(*o));
    o->due = f->due, o->s = s, o->buf = -1, o->amp = -1, o->rate = -1000, o->pos = -1;
    for (int i = 0; i < f->n; ++i) {
        const struct smp_event* e = &f->ev[i];
        if (e->b == P_TRIG)
            o->trig = 1;
        else if (e->b == P_GATEOFF)
            o->gateoff = 1;
        else if (e->b == P_BUFNUM)
            o->buf = e->value;
        else if (e->b == P_AMP)
            o->amp = (float)e->value / 65536.0f;
        else if (e->b == P_RATE)
            o->rate = (float)e->value / 65536.0f;
        else if (e->b == P_POS && e->value >= 0)
            o->pos = (float)e->value / 1073741824.0f;
    }
}

/* runs the cutter for so many phrases (4 bars each), the frames in g_f; per phrase a callback */
static void run(struct cutter* c, int phrases, void (*each)(struct cutter*, int phrase)) {
    g_nf = 0;
    go(c);
    struct cut_frame f;
    for (uint32_t s = 0; s < (uint32_t)phrases * 128; ++s) {
        const double t = s * S32;
        while (cut_pop(c, t + 1e-9, &f))
            collect(&f, (int)s);
        if (each && s % 128 == 0)
            each(c, (int)(s / 128));
        cut_clock(c, t);
        const struct smp_event tk = {EV_TICK, 1, 1, 0, (int32_t)s};
        cut_rx(c, &tk);
    }
}

/* on from 32nd s0 to s1, the frames dropped */
static void more(struct cutter* c, uint32_t s0, uint32_t s1) {
    struct cut_frame f;
    for (uint32_t s = s0; s < s1; ++s) {
        cut_clock(c, s * S32);
        while (cut_pop(c, s * S32 + 1e-9, &f))
            ;
        const struct smp_event tk = {EV_TICK, 1, 1, 0, (int32_t)s};
        cut_rx(c, &tk);
    }
}
static int time_events(const struct cutter* c) {
    int n = 0;
    for (int k = 0; k < CT_NUM; ++k)
        n += c->stats_time[k];
    return n;
}

/* the take d phrases back of the current: hit / faint flags per 16th */
static int take_flags(const struct cutter* c, int d, uint8_t* out, int n) {
    if ((uint32_t)d >= c->takes)
        return 0;
    const uint32_t t = c->takes - 1 - (uint32_t)d;
    const uint32_t at = c->take_at[t % CUT_TAKES];
    for (int i = 0; i < n; ++i)
        out[i] = c->h_kind[(at + (uint32_t)i) % CUT_HEARD];
    return 1;
}

static int on_grid(double t, double unit) {
    const double k = t / unit;
    return fabs(k - floor(k + 0.5)) < 1e-6;
}

/* ---- per-phrase checks ---------------------------------------------------------------------- */
static int g_ghost_bad, g_ghost_n;
static void ghosts_each(struct cutter* c, int phrase) {
    /* at this phrase's start the previous take is complete: its faint events against the one
       before it (distance 1) */
    if (phrase < 3)
        return;
    uint8_t prev[64], old[64];
    take_flags(c, 1, prev, 64); /* the take just finished (the current one has begun) */
    take_flags(c, 2, old, 64);
    for (int n = 0; n < 64; ++n)
        if (prev[n] & CH_FAINT) {
            ++g_ghost_n;
            if (!(old[n] & CH_HIT))
                ++g_ghost_bad;
        }
}

static int g_same, g_cmp;
static void agree_each(struct cutter* c, int phrase) {
    if (phrase < 4)
        return;
    uint8_t a[64], b[64];
    take_flags(c, 1, a, 64);
    take_flags(c, 2, b, 64);
    for (int n = 1; n < 64; ++n)
        if ((a[n] & (CH_HEARD | CH_BUSY)) == CH_HEARD && (b[n] & (CH_HEARD | CH_BUSY)) == CH_HEARD) {
            ++g_cmp;
            g_same += !!(a[n] & CH_HIT) == !!(b[n] & CH_HIT);
        }
}

static int g_pres_steps[64], g_pres_bad, g_abs_bad;
static void eerie_each(struct cutter* c, int phrase) {
    (void)phrase;
    /* the plan for the phrase just begun: presence on a 16th the last takes hit, absence on one
       they left */
    if (c->presence_at >= 0) {
        uint8_t a[64];
        take_flags(c, 1, a, 64);
        if (!(a[c->presence_at] & CH_HIT))
            ++g_pres_bad;
        ++g_pres_steps[c->presence_at];
    }
    if (c->absence_at >= 0) {
        uint8_t a[64];
        take_flags(c, 1, a, 64);
        if (a[c->absence_at] & CH_HIT)
            ++g_abs_bad;
    }
}

static int g_agent_phr[64], g_agent_on[64], g_agent_period[64], g_agent_phase[64];
static void agent_each(struct cutter* c, int phrase) {
    g_agent_on[phrase] = c->agent.on;
    g_agent_period[phrase] = c->agent.period;
    g_agent_phase[phrase] = c->agent.phase;
    g_agent_phr[phrase] = c->agent.phrases;
}

int main(void) {
    static struct cutter a, b;
    char what[160];

    /* ---- at rest: the defaults sent explicitly and CC 53, 54, 59 .. 61 change nothing -------- */
    printf("at rest:\n");
    for (int preset = 0; preset < cut_npresets(); ++preset) {
        start(&a, 11 + preset, preset);
        start(&b, 11 + preset, preset);
        for (int k = 16; k < CX_NUM; ++k)
            cc(&b, CUT_XCC + k, CX_DEFAULT(k));
        cc(&b, 53, 127), cc(&b, 54, 99), cc(&b, 59, 127), cc(&b, 60, 5), cc(&b, 61, 64), cc(&b, 62, 127);
        cc(&b, 49, 0), cc(&b, 48, 127); /* memory and distance alone: nothing to act on */
        go(&a);
        go(&b);
        int same = 1, n = 0;
        struct cut_frame fa, fb;
        for (uint32_t s = 0; s < 12 * 128; ++s) {
            const double t = s * S32;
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
            cut_clock(&a, t), cut_clock(&b, t);
            const struct smp_event tk = {EV_TICK, 1, 1, 0, (int32_t)s};
            cut_rx(&a, &tk), cut_rx(&b, &tk);
        }
        int quiet = 1;
        for (int k = 0; k < CT_NUM; ++k)
            quiet &= b.stats_time[k] == 0;
        snprintf(what, sizeof(what), "%-8s %4d frames the same, no time-page event, %u takes heard",
                 cut_preset_name(preset), n, (unsigned)b.takes);
        check(same && quiet && n > 150 && b.takes == 12, what);
    }

    /* ---- everything up: on the grid, faint events at their level and at rate 1 --------------- */
    printf("all up, the grid:\n");
    {
        int faint = 0, faint_ok = 1, weird = 0, weird_back = 1;
        for (int preset = 0; preset < cut_npresets(); ++preset) {
            start(&a, 101 + preset, preset);
            for (int ccn = 47; ccn <= 58; ++ccn)
                cc(&a, ccn, ccn == 49 ? 127 : ccn == 50 ? 110 : 100);
            run(&a, 24, 0);
            for (int i = 0; i < g_nf; ++i) {
                const struct fr* f = &g_f[i];
                if (f->trig && fabsf(f->amp - 0.4f) < 1e-3f) {
                    ++faint;
                    faint_ok &= on_grid(f->due, S16) && fabsf(f->rate - 1) < 1e-4f;
                }
                if (f->trig && f->buf >= 0 && abs(f->buf - a.e.base_buf) >= 3) { /* weird (base 0) */
                    ++weird;
                    /* it leaves that sample: the next switch comes within 3 beats (a move on the
                       weird sample may run 2) */
                    int back = 0;
                    for (int j = i + 1; j < g_nf && g_f[j].due < f->due + 12 * S16 + 1e-6; ++j)
                        if (g_f[j].buf >= 0) {
                            back = g_f[j].buf != f->buf;
                            break;
                        }
                    weird_back &= back || g_f[g_nf - 1].due < f->due + 12 * S16;
                }
            }
        }
        snprintf(what, sizeof(what), "%d faint events, all on a 16th at rate 1", faint);
        check(faint > 50 && faint_ok, what);
        snprintf(what, sizeof(what), "%d weird hits, each sample left again within 3 beats", weird);
        check(weird > 10 && weird_back, what);
    }

    /* ---- haunt ------------------------------------------------------------------------------- */
    printf("haunt:\n");
    {
        float agree[3];
        const int haunt[3] = {0, 64, 127};
        for (int h = 0; h < 3; ++h) {
            g_same = g_cmp = 0;
            for (int seed = 1; seed <= 6; ++seed) {
                start(&a, seed * 7, 2);
                cc(&a, 23, 0); /* memory 0: new dice every phrase */
                cc(&a, 47, haunt[h]);
                run(&a, 20, agree_each);
            }
            agree[h] = (float)g_same / (float)(g_cmp ? g_cmp : 1);
        }
        snprintf(what, sizeof(what), "takes agree with the last one: %.2f at 0, %.2f at 64, %.2f at 127", agree[0],
                 agree[1], agree[2]);
        check(agree[0] < agree[1] && agree[1] < agree[2] && agree[2] > 0.9f, what);
        /* distance 4: the take 4 back pulls */
        start(&a, 5, 2);
        cc(&a, 23, 0), cc(&a, 47, 127), cc(&a, 48, 3 * 127 / 15 + 1), cc(&a, 49, 127);
        run(&a, 16, 0);
        uint8_t t1[64], t5[64];
        take_flags(&a, 1, t1, 64);
        take_flags(&a, 5, t5, 64);
        int same = 0, cmp = 0;
        for (int n = 1; n < 64; ++n)
            if ((t1[n] & (CH_HEARD | CH_BUSY)) == CH_HEARD && (t5[n] & (CH_HEARD | CH_BUSY)) == CH_HEARD)
                ++cmp, same += !!(t1[n] & CH_HIT) == !!(t5[n] & CH_HIT);
        snprintf(what, sizeof(what), "distance 4: a take agrees with the one 4 back on %d of %d", same, cmp);
        check(cmp > 30 && same > cmp * 9 / 10, what);
    }

    /* ---- forecast ---------------------------------------------------------------------------- */
    printf("forecast:\n");
    {
        float agree[3];
        const int fc[3] = {0, 64, 127};
        for (int k = 0; k < 3; ++k) {
            g_same = g_cmp = 0;
            for (int seed = 1; seed <= 6; ++seed) {
                start(&a, seed * 13, 2);
                cc(&a, 23, 0);
                cc(&a, 50, fc[k]);
                run(&a, 20, agree_each);
            }
            agree[k] = (float)g_same / (float)(g_cmp ? g_cmp : 1);
        }
        snprintf(what, sizeof(what), "takes agree: betray %.2f < at rest %.2f < fulfil %.2f", agree[0], agree[1],
                 agree[2]);
        check(agree[0] < agree[1] && agree[1] < agree[2], what);
    }

    /* ---- ghosts ------------------------------------------------------------------------------ */
    printf("ghosts:\n");
    {
        g_ghost_bad = g_ghost_n = 0;
        for (int seed = 1; seed <= 6; ++seed) {
            start(&a, seed * 3, 2);
            cc(&a, 23, 0);
            cc(&a, 51, 127);
            run(&a, 16, ghosts_each);
        }
        snprintf(what, sizeof(what), "%d ghosts, each where the take before had a hit (%d not)", g_ghost_n,
                 g_ghost_bad);
        check(g_ghost_n > 20 && !g_ghost_bad, what);
    }

    /* ---- the eerie --------------------------------------------------------------------------- */
    printf("eerie:\n");
    {
        g_pres_bad = g_abs_bad = 0;
        memset(g_pres_steps, 0, sizeof(g_pres_steps));
        int pres = 0, abs_ = 0, phrases = 0, one = 1;
        for (int seed = 1; seed <= 8; ++seed) {
            start(&a, seed * 5, 1);
            cc(&a, 55, 127), cc(&a, 56, 127);
            run(&a, 16, eerie_each);
            pres += a.stats_time[CT_PRESENCE];
            abs_ += a.stats_time[CT_ABSENCE];
            phrases += 16;
            one &= a.stats_time[CT_PRESENCE] <= 16 && a.stats_time[CT_ABSENCE] <= 16;
        }
        snprintf(what, sizeof(what), "presence %d, absence %d in %d phrases: once a phrase at most", pres, abs_,
                 phrases);
        check(pres > 10 && abs_ > 10 && one, what);
        check(!g_pres_bad, "presence planned on a 16th the last take hit");
        check(!g_abs_bad, "absence planned on a 16th the last take left");
        /* a presence is a silence: gate off on a 16th, no trigger on that 16th */
        start(&a, 77, 1);
        cc(&a, 55, 127);
        run(&a, 16, 0);
        int gaps = 0, gaps_ok = 1;
        for (int i = 0; i < g_nf; ++i)
            if (g_f[i].gateoff && !g_f[i].trig && on_grid(g_f[i].due, S16)) {
                ++gaps;
                for (int j = i + 1; j < g_nf && g_f[j].due < g_f[i].due + 0.5 * S16; ++j)
                    gaps_ok &= !g_f[j].trig;
            }
        snprintf(what, sizeof(what), "%d gate-offs on the grid, nothing triggers in their 16th", gaps);
        check(gaps >= a.stats_time[CT_PRESENCE] && gaps_ok, what);
    }

    /* ---- the agent --------------------------------------------------------------------------- */
    printf("agent:\n");
    {
        start(&a, 9, 2);
        cc(&a, 58, 127);
        memset(g_agent_on, 0, sizeof(g_agent_on));
        run(&a, 40, agent_each);
        int visits = 0, longest = 0, run_len = 0, rule_ok = 1;
        for (int p = 0; p < 40; ++p) {
            if (g_agent_on[p]) {
                if (!run_len)
                    ++visits;
                ++run_len;
                if (p && g_agent_on[p - 1])
                    rule_ok &= g_agent_period[p] == g_agent_period[p - 1] && g_agent_phase[p] == g_agent_phase[p - 1];
            } else {
                longest = run_len > longest ? run_len : longest;
                run_len = 0;
            }
        }
        longest = run_len > longest ? run_len : longest;
        snprintf(what, sizeof(what), "%d visits of 1 .. 4 phrases (longest %d), the same rule through a visit",
                 visits, longest);
        check(visits >= 3 && longest >= 1 && longest <= 4 && rule_ok, what);
        snprintf(what, sizeof(what), "%d rule hits, %d arrivals", a.stats_time[CT_AGENT], a.stats_time[CT_ARRIVE]);
        check(a.stats_time[CT_AGENT] > 20 && a.stats_time[CT_ARRIVE] == visits, what);
        /* knob 0: it leaves at once (no more rule hits) */
        start(&b, 9, 2);
        cc(&b, 58, 127);
        run(&b, 8, 0);
        const int before = b.stats_time[CT_AGENT];
        cc(&b, 58, 0);
        struct cut_frame f;
        for (uint32_t s = 8 * 128; s < 16 * 128; ++s) {
            cut_clock(&b, s * S32);
            while (cut_pop(&b, s * S32 + 1e-9, &f))
                ;
            const struct smp_event tk = {EV_TICK, 1, 1, 0, (int32_t)s};
            cut_rx(&b, &tk);
        }
        snprintf(what, sizeof(what), "knob down: no rule hits after (%d before)", before);
        check(b.stats_time[CT_AGENT] == before, what);
    }

    /* ---- the page's switch (CC 62): off is at rest, the knobs kept, the history still heard ---- */
    printf("the switch:\n");
    for (int preset = 0; preset < cut_npresets(); ++preset) {
        start(&a, 31 + preset, preset);
        start(&b, 31 + preset, preset);
        for (int ccn = 47; ccn <= 58; ++ccn)
            cc(&b, ccn, (ccn * 37 + preset * 11) % 128);
        cc(&b, 62, 63);
        go(&a);
        go(&b);
        int same = 1, n = 0;
        struct cut_frame fa, fb;
        for (uint32_t s = 0; s < 12 * 128; ++s) {
            const double t = s * S32;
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
            cut_clock(&a, t), cut_clock(&b, t);
            const struct smp_event tk = {EV_TICK, 1, 1, 0, (int32_t)s};
            cut_rx(&a, &tk), cut_rx(&b, &tk);
        }
        snprintf(what, sizeof(what), "%-8s off, the knobs turned: %4d frames as at rest, %u takes heard",
                 cut_preset_name(preset), n, (unsigned)b.takes);
        check(same && time_events(&b) == 0 && n > 150 && b.takes == 12 && b.p.x[CX_HAUNT] == (47 * 37 + preset * 11) % 128,
              what);
    }
    {
        start(&a, 5, 2);
        for (int ccn = 47; ccn <= 58; ++ccn)
            cc(&a, ccn, ccn == 49 ? 127 : ccn == 50 ? 110 : 100);
        go(&a);
        more(&a, 0, 8 * 128 + 37); /* switched mid-phrase */
        const int before = time_events(&a);
        const uint32_t takes = a.takes;
        cc(&a, 62, 0);
        more(&a, 8 * 128 + 37, 16 * 128 + 37);
        snprintf(what, sizeof(what), "off mid-phrase: no event for 8 phrases (%d before), the agent gone, %u takes more",
                 before, (unsigned)(a.takes - takes));
        check(before > 50 && time_events(&a) == before && !a.agent.on && a.takes == takes + 8, what);
        cc(&a, 62, 127);
        more(&a, 16 * 128 + 37, 20 * 128 + 37);
        snprintf(what, sizeof(what), "on again: %d events in 4 phrases", time_events(&a) - before);
        check(time_events(&a) - before > 20, what);
    }

    /* ---- the history: long phrases, a phrase-length change, not the owner ---------------------- */
    printf("history:\n");
    {
        start(&a, 3, 2);
        cc(&a, 47, 127), cc(&a, 51, 127), cc(&a, 52, 127), cc(&a, 55, 127), cc(&a, 56, 127), cc(&a, 50, 0);
        cc(&a, 25, 127); /* phrase bars 127: one take near the ring's size */
        run(&a, 2, 0);
        check(a.takes >= 1 && a.take_len[(a.takes - 1) % CUT_TAKES] <= CUT_HEARD, "a 127-bar phrase fits the ring");
        start(&b, 3, 2);
        cc(&b, 47, 127), cc(&b, 51, 127);
        go(&b);
        const struct smp_event off = {EV_OWNER, 0, 0, 0, 16};
        cut_rx(&b, &off);
        struct cut_frame f;
        for (uint32_t s = 0; s < 4 * 128; ++s) {
            cut_clock(&b, s * S32);
            while (cut_pop(&b, s * S32 + 1e-9, &f))
                ;
            const struct smp_event tk = {EV_TICK, 1, 1, 0, (int32_t)s};
            cut_rx(&b, &tk);
        }
        snprintf(what, sizeof(what), "not the owner: nothing heard (%u takes)", (unsigned)b.takes);
        check(b.takes == 0, what);
    }

    printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
    return fails != 0;
}
