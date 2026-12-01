/* The ESP's two cores (esp/cutter/cutter.c, esp/harmony/harmony.c) fed random event streams as
 * the ESP's link task feeds them (fw/esplink.c's ticks, transport, owner, the cutter channel's
 * CCs and notes, the synth's parameters, trigs), with its pops after each frame. A call that
 * doesn't return within a second is reported as a hang with the events before it; built with
 * the sanitizers, memory errors stop it too. The ESP's task watchdog doesn't reset it on a hang,
 * so a hang there is a silent ESP (no hellos: link down).
 *
 *   gcc -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all -Iinclude host/fuzz_esp.c \
 *       esp/cutter/cutter.c esp/harmony/harmony.c fw/scales.c -lm -o build/fuzz_esp
 *   build/fuzz_esp [runs] [events per run] [seed]
 */
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../esp/cutter/cutter.h"
#include "../esp/harmony/harmony.h"
#include "../fw/scales.h"
#include "../include/synth_params.h"

static struct cutter C;
static struct harmony H;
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
    long frames = 0, hofs = 0;
    for (g_run = 0; g_run < runs; ++g_run) {
        cut_init(&C, rnd());
        harm_init(&H, rnd());
        uint32_t step = 0;
        double t = 0;
        int playing = 1;
        const int jumpy = rn(4) == 0; /* a run with lost and repeated ticks, restarts */
        for (int i = 0; i < nev; ++i) {
            struct smp_event e = {0};
            const int k = rn(100);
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
                e.type = EV_CC, e.chan = 15, e.a = (uint8_t)(rn(8) ? 16 + rn(16) : rn(128)), e.b = (uint8_t)rn(128);
            } else if (k < 94) {
                e.type = rn(2) ? EV_NOTE_ON : EV_NOTE_OFF, e.chan = 15, e.a = (uint8_t)rn(128), e.b = (uint8_t)rn(128);
            } else if (k < 96) {
                e.type = EV_OWNER, e.a = (uint8_t)(rn(4) ? 0 : rn(3)), e.b = (uint8_t)rn(2), e.value = rn(5) ? 32 << rn(4) : rn(3000);
            } else if (k < 97) {
                e.type = EV_LOAD_BUF, e.a = 0, e.b = (uint8_t)rn(256);
            } else if (k < 98) {
                e.type = EV_BPM, e.value = rn(10) ? 60000 + rn(200000) : (int32_t)rnd();
            } else if (k < 99) {
                e.type = rn(2) ? EV_START : EV_STOP;
                playing = e.type == EV_START;
            } else {
                e.type = (uint8_t)rn(20), e.chan = (uint8_t)rn(16), e.a = (uint8_t)rnd(), e.b = (uint8_t)rnd(),
                e.value = (int32_t)(rnd() % (1u << 31)) - (1 << 30);
            }
            g_hist[g_nh++ % HIST] = e;
            alarm(1);
            g_where = "cut_clock";
            cut_clock(&C, t);
            g_where = "cut_rx";
            cut_rx(&C, &e);
            g_where = "harm_rx";
            harm_rx(&H, &e);
            struct harm_frame hf;
            g_where = "harm_pop";
            while (harm_pop(&H, &hf)) {
                ++frames;
                for (int j = 0; j < hf.n; ++j)
                    hofs += hf.ev[j].type == EV_SYN_HOFS;
            }
            struct cut_frame cf;
            g_where = "cut_pop";
            for (int guard = 0; cut_pop(&C, t, &cf); ++guard) {
                ++frames;
                if (guard > 10000) {
                    fprintf(stderr, "HANG: cut_pop keeps giving frames: ");
                    dump();
                    return 3;
                }
            }
            g_where = "cut_next_due";
            (void)cut_next_due(&C);
            alarm(0);
        }
    }
    printf("%d runs x %d events: no hang, no memory error (%ld frames out, %ld offsets)\n", runs, nev, frames, hofs);
    return 0;
}
