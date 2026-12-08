/* How long the break cutter (esp/cutter/cutter.c) leaves voice 0 without a new trigger: per preset,
 * with the conductor off and on, the bars in which no hit starts and the gate isn't held open, and
 * the longest stretch without a trigger. With no trigger the voice plays on only as long as the
 * drum page's gate lets the last hit sound, so such a bar with a gate shorter than a bar is heard
 * as a bar of silence, even with CC 27 (silences) at 0 (the phrase's release did that: it let
 * the loop "run" without a trigger or a held gate).
 *
 *   gcc -O2 -Wall -Iesp/cutter host/cutter_gaps.c esp/cutter/cutter.c -lm -o build/host/cutter_gaps
 *   build/host/cutter_gaps [phrases] [bpm] [CC=value ...]     (defaults 64 phrases, 173.5, CC 27=0)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cutter.h"

static void run(int preset, int conductor, int phrases, double bpm, int argc, char** argv) {
    static struct cutter c;
    cut_init(&c, 777);
    cut_preset(&c, preset);
    cut_set_conductor(&c, conductor);
    const struct smp_event sil = {EV_CC, 0, 27, 0, 0};
    cut_rx(&c, &sil);
    for (int i = 0; i < argc; ++i) {
        const char* eq = strchr(argv[i], '=');
        if (eq) {
            const struct smp_event cc = {EV_CC, 0, (uint8_t)atoi(argv[i]), (uint8_t)atoi(eq + 1), 0};
            cut_rx(&c, &cc);
        }
    }
    const struct smp_event start = {EV_START, 0, 0, 0, 0}, b = {EV_BPM, 0, 0, 0, (int32_t)(bpm * 1000)},
                           own = {EV_OWNER, 0, 0, 1, 16};
    cut_rx(&c, &start);
    cut_rx(&c, &b);
    cut_rx(&c, &own);
    const double s32 = 60.0 / bpm / 8;
    const int bars = phrases * c.p.phrase_bars, steps = bars * 32;
    static unsigned char trig_in_bar[CUT_MAX_BARS * 1024];
    memset(trig_in_bar, 0, sizeof(trig_in_bar));
    double last_trig = 0, longest = 0;
    int held = 0;
    struct cut_frame f;
    for (int s = 0; s < steps; ++s) {
        const double t = s * s32;
        if (held && s / 32 < bars)
            trig_in_bar[s / 32] = 1; /* the gate held open: it sounds */
        while (cut_pop(&c, t, &f))
            for (int i = 0; i < f.n; ++i)
                if (f.ev[i].b == P_ENVHOLD)
                    held = f.ev[i].value != 0;
                else if (f.ev[i].b == P_TRIG) {
                    const int bar = (int)(f.due / (32 * s32) + 1e-6);
                    if (bar < bars)
                        trig_in_bar[bar] = 1;
                    longest = f.due - last_trig > longest ? f.due - last_trig : longest;
                    last_trig = f.due;
                }
        cut_clock(&c, t);
        const struct smp_event tick = {EV_TICK, 1, 1, 0, s};
        cut_rx(&c, &tick);
    }
    int empty = 0;
    for (int i = 1; i < bars; ++i) /* bar 0: the start */
        empty += !trig_in_bar[i];
    printf("  %-9s conductor %-4s  bars without a hit or hold %4d of %d (%.1f %%)  longest without a trigger %.1f 16ths\n",
           cut_preset_name(preset), conductor ? "on" : "off", empty, bars - 1, 100.0 * empty / (bars - 1),
           longest / (2 * s32));
}

int main(int argc, char** argv) {
    int phrases = 64, a = 1;
    double bpm = 173.5;
    if (argc > a && !strchr(argv[a], '='))
        phrases = atoi(argv[a++]);
    if (argc > a && !strchr(argv[a], '='))
        bpm = atof(argv[a++]);
    printf("%d phrases at %.1f bpm, silences (CC 27) 0:\n", phrases, bpm);
    for (int p = 0; p < cut_npresets(); ++p)
        for (int cond = 0; cond < 2; ++cond)
            run(p, cond, phrases, bpm, argc - a, argv + a);
    return 0;
}
