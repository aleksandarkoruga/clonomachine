/* The ESP's side of the synth's generator LFOs (include/sampler_events.h EV_GEN_*): one generator
 * (esp/gen/gen.h) per LFO, configured by the FPGA (EV_GEN_CONF: type, mode, seed; EV_GEN_CHAR:
 * the character, live), stepped by it (EV_GEN_STEP: how many steps it has taken), answered with
 * the values it needs (EV_GEN: the one now due and the next). Portable C, like gen.c: the ESP's
 * link task (esp/mpy/cutter/modcutter.c) and the PC tests (host/test_genlink.c) run it.
 *
 * The values of one epoch are numbered from the seed: seq 0 is the generator's first value, seq k
 * its value after k steps, so the FPGA's steps and the ESP's stream stay in line whatever the
 * link's delay. When the FPGA ran ahead (steps whose values came late), the ESP steps through the
 * ones it missed and sends only the two it needs. */
#ifndef GENLINK_H
#define GENLINK_H

#include <stdint.h>

#include "../../include/sampler_events.h"
#include "gen.h"

#define GL_LFOS 4
#define GL_CATCHUP 64 /* generator steps one genlink_pop may take to catch up (the link task goes on) */

struct genlink {
    struct gen g[GL_LFOS];
    int8_t type[GL_LFOS];     /* -1: none */
    uint8_t epoch[GL_LFOS];
    float character[GL_LFOS];
    uint32_t at[GL_LFOS];     /* steps the generator has taken: its value is seq at, its peek at + 1 */
    uint32_t sent[GL_LFOS];   /* seqs below this are sent */
    uint32_t want[GL_LFOS];   /* the FPGA needs every seq up to this one (its steps + 1) */
};

void genlink_init(struct genlink* gl);
/* an event from the FPGA: EV_GEN_CONF, EV_GEN_CHAR, EV_GEN_STEP (others are ignored) */
void genlink_rx(struct genlink* gl, const struct smp_event* e);
/* the values to send now, at most max events into out; returns how many (call until 0; a long
   catch-up goes on at the next call) */
int genlink_pop(struct genlink* gl, struct smp_event* out, int max);

#endif
