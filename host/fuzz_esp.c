/* The ESP's cores (esp/cutter/cutter.c, esp/harmony/harmony.c, the synth's generator LFOs in
 * esp/gen/genlink.c) fed random event streams as the ESP's link task feeds them (fw/esplink.c's
 * ticks, transport, owner, the cutter channel's CCs and notes, the synth's parameters, trigs, the
 * generators' configurations, characters and steps), with its pops after each frame. A call that
 * doesn't return within a second is reported as a hang with the events before it; built with
 * the sanitizers, memory errors stop it too. The ESP's task watchdog doesn't reset it on a hang,
 * so a hang there is a silent ESP (no hellos: link down).
 *
 *   gcc -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all -Iinclude host/fuzz_esp.c \
 *       esp/cutter/cutter.c esp/harmony/harmony.c esp/gen/gen.c esp/gen/genlink.c fw/scales.c -lm \
 *       -o build/fuzz_esp
 *   build/fuzz_esp [runs] [events per run] [seed]
 */
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../esp/cutter/cutter.h"
#include "../esp/gen/genlink.h"
#include "../esp/harmony/harmony.h"
#include "../fw/scales.h"
#include "../include/synth_params.h"

#define NCUT 3 /* one cutter per sampler voice, as on the ESP (esp/mpy/cutter/modcutter.c) */
static struct cutter C[NCUT];
static struct harmony H;
static struct genlink GL;
static uint32_t g_rng;
static uint32_t rnd(void) {
    g_rng ^= g_rng << 13, g_rng ^= g_rng >> 17, g_rng ^= g_rng << 5;
    return g_rng;
}
static int rn(int n) { return (int)(rnd() % (uint32_t)n); }

#define HIST 64
static struct smp_event g_hist[HIST];
static unsigned g_nh;
static volatile int g_run;
static const char* g_where = "";

static void dump(void) {
    fprintf(stderr, "run %d, in %s; the last events (type chan a b value):\n", g_run, g_where);
    for (unsigned i = g_nh > HIST ? g_nh - HIST : 0; i < g_nh; ++i) {
        const struct smp_event* e = &g_hist[i % HIST];
        fprintf(stderr, "  %2u %2u %3u %3u %d\n", e->type, e->chan, e->a, e->b, e->value);
    }
}
static void on_alarm(int s) {
    (void)s;
    fprintf(stderr, "HANG: ");
    dump();
    _exit(3);
}

static const int HARM_P[] = {SP_HARMONY, SP_HARMTRIG, SP_HARMBEATS, SP_HARMPHRASE, SP_HARMOCTAVE, SP_HARMVOICES,
                             SP_HARMGATE, SP_HARMVEL, SP_HARMMELODY, SP_HARMSEED, SP_HARMLEAD, SP_SCALE};

static int32_t param_value(int p) {
    const int wild = rn(20) == 0; /* now and then anything */
    if (wild) /* within what a Q16 int holds (the board sends natural values x 65536) */
        return (int32_t)(rnd() % (1u << 31)) - (1 << 30);
    switch (p) {
    case SP_HARMONY: return rn(3) << 16;
    case SP_HARMTRIG: case SP_HARMMELODY: case SP_HARMLEAD: return rn(2) << 16;
    case SP_HARMBEATS: return (1 + rn(16)) << 16;
    case SP_HARMPHRASE: return (1 + rn(16)) << 16;
    case SP_HARMOCTAVE: return (rn(7) - 3) * 65536;
    case SP_HARMVOICES: return (1 + rn(3)) << 16;
    case SP_HARMGATE: return rn(65537);
    case SP_HARMVEL: return rn(128) << 16;
    case SP_HARMSEED: return rn(128) << 16;
    case SP_SCALE: return rn(scales_count() + 2) << 16;
    }
    return 0;
}

int main(int argc, char** argv) {
    const int runs = argc > 1 ? atoi(argv[1]) : 200, nev = argc > 2 ? atoi(argv[2]) : 200000;
    g_rng = argc > 3 ? (uint32_t)atoi(argv[3]) : 1;
    if (!g_rng)
        g_rng = 1;
    scales_init();
    signal(SIGALRM, on_alarm);
    long frames = 0, hofs = 0, gens = 0;
    for (g_run = 0; g_run < runs; ++g_run) {
        for (int c = 0; c < NCUT; ++c) {
            cut_init(&C[c], rnd());
            cut_set_slot(&C[c], c);
        }
        harm_init(&H, rnd());
        genlink_init(&GL);
        uint32_t step = 0, gsteps[4] = {0};
        double t = 0;
        int playing = 1;
        const int jumpy = rn(4) == 0; /* a run with lost and repeated ticks, restarts */
        for (int i = 0; i < nev; ++i) {
            struct smp_event e = {0};
            const int k = rn(108);
            if (k < 70) { /* a 32nd */
                if (jumpy && rn(50) == 0)
                    step = rn(3) ? step + 1 + rn(80) : rnd() % 4096;
                else
                    ++step;
                e.type = EV_TICK, e.a = (uint8_t)playing, e.value = (int32_t)step;
                t += 60.0 / 175 / 8;
            } else if (k < 74) {
                e.type = EV_SYN_TRIG;
            } else if (k < 84) {
                const int p = HARM_P[rn((int)(sizeof(HARM_P) / sizeof(HARM_P[0])))];
                e.type = EV_SYN_PARAM, e.a = (uint8_t)p, e.value = param_value(p);
            } else if (k < 92) {
                e.type = EV_CC, e.chan = 15, e.a = (uint8_t)(rn(8) ? 16 + rn(47) : rn(128)), e.b = (uint8_t)rn(128);
            } else if (k < 94) {
                e.type = rn(2) ? EV_NOTE_ON : EV_NOTE_OFF, e.chan = 15, e.a = (uint8_t)rn(128), e.b = (uint8_t)rn(128);
            } else if (k < 96) {
                e.type = EV_OWNER, e.a = (uint8_t)(rn(4) ? rn(3) : rn(5)), e.b = (uint8_t)rn(2), e.value = rn(5) ? 32 << rn(4) : rn(3000);
            } else if (k < 97) {
                e.type = EV_LOAD_BUF, e.a = (uint8_t)rn(4), e.b = (uint8_t)rn(256);
            } else if (k < 98) {
                e.type = EV_BPM, e.value = rn(10) ? 60000 + rn(200000) : (int32_t)rnd();
            } else if (k < 99) {
                e.type = rn(2) ? EV_START : EV_STOP;
                playing = e.type == EV_START;
            } else if (k < 100) {
                e.type = (uint8_t)rn(24), e.chan = (uint8_t)rnd(), e.a = (uint8_t)rnd(), e.b = (uint8_t)rnd(),
                e.value = (int32_t)(rnd() % (1u << 31)) - (1 << 30);
            } else { /* the generator LFOs: mostly steps, now and then a new stream or character */
                const int l = rn(4), kk = rn(20);
                e.chan = (uint8_t)(l | rn(64) << 2);
                if (kk == 0) {
                    e.type = EV_GEN_CONF, e.a = (uint8_t)(rn(4) ? rn(GEN_NUM) : rnd()), e.b = (uint8_t)(rn(4) ? rn(16) : rnd());
                    e.value = (int32_t)rnd();
                    gsteps[l] = 0;
                } else if (kk == 1) {
                    e.type = EV_GEN_CHAR, e.value = rn(8) ? rn(131073) - 65536 : (int32_t)rnd();
                } else {
                    gsteps[l] += rn(30) ? 1 : rn(3) ? (uint32_t)rn(500) : (uint32_t)rn(100000);
                    e.type = EV_GEN_STEP, e.value = (int32_t)gsteps[l];
                }
            }
            g_hist[g_nh++ % HIST] = e;
            alarm(1);
            g_where = "cut_clock";
            for (int c = 0; c < NCUT; ++c)
                cut_clock(&C[c], t);
            g_where = "cut_rx";
            for (int c = 0; c < NCUT; ++c)
                cut_rx(&C[c], &e);
            g_where = "harm_rx";
            harm_rx(&H, &e);
            g_where = "gen_rx";
            genlink_rx(&GL, &e);
            struct smp_event gv[16];
            g_where = "genlink_pop";
            for (int n, guard = 0; (n = genlink_pop(&GL, gv, 16)) > 0; ++guard) {
                gens += n;
                if (guard > 1000) {
                    fprintf(stderr, "HANG: genlink_pop keeps giving values: ");
                    dump();
                    return 3;
                }
            }
            struct harm_frame hf;
            g_where = "harm_pop";
            while (harm_pop(&H, &hf)) {
                ++frames;
                for (int j = 0; j < hf.n; ++j)
                    hofs += hf.ev[j].type == EV_SYN_HOFS;
            }
            struct cut_frame cf;
            g_where = "cut_pop";
            for (int c = 0; c < NCUT; ++c) {
                for (int guard = 0; cut_pop(&C[c], t, &cf); ++guard) {
                    ++frames;
                    for (int j = 0; j < cf.n; ++j)
                        if (cf.ev[j].type != EV_RAW_PARAM || cf.ev[j].a != c) {
                            fprintf(stderr, "cutter %d sent an event for voice %d (type %d): ", c, cf.ev[j].a,
                                    cf.ev[j].type);
                            dump();
                            return 4;
                        }
                    if (guard > 10000) {
                        fprintf(stderr, "HANG: cut_pop keeps giving frames: ");
                        dump();
                        return 3;
                    }
                }
                g_where = "cut_next_due";
                (void)cut_next_due(&C[c]);
            }
            alarm(0);
        }
    }
    printf("%d runs x %d events: no hang, no memory error (%ld frames out, %ld offsets, %ld generator values)\n", runs, nev,
           frames, hofs, gens);
    return 0;
}
