/* The ESP's side of the synth's generator LFOs: see genlink.h. */
#include "genlink.h"

#include <string.h>

void genlink_init(struct genlink* gl) {
    memset(gl, 0, sizeof(*gl));
    for (int l = 0; l < GL_LFOS; ++l)
        gl->type[l] = -1;
}

void genlink_rx(struct genlink* gl, const struct smp_event* e) {
    const int l = e->chan & 3, ep = e->chan >> 2;
    switch (e->type) {
    case EV_GEN_CONF:
        gl->epoch[l] = (uint8_t)ep;
        gl->type[l] = e->a < GEN_NUM ? (int8_t)e->a : -1;
        if (gl->type[l] >= 0)
            gen_init(&gl->g[l], e->a, e->b, gl->character[l], (uint32_t)e->value);
        gl->at[l] = gl->sent[l] = 0;
        gl->want[l] = 1; /* seq 0 (now) and 1 (next) */
        break;
    case EV_GEN_CHAR: {
        float c = (float)e->value / 65536.0f;
        c = c < -1 ? -1 : c > 1 ? 1 : c;
        gl->character[l] = c;
        if (gl->type[l] >= 0)
            gen_set_character(&gl->g[l], c);
        break;
    }
    case EV_GEN_STEP:
        if (ep == gl->epoch[l] && e->value >= 0 && (uint32_t)e->value + 1 > gl->want[l])
            gl->want[l] = (uint32_t)e->value + 1;
        break;
    default:
        break;
    }
}

static int32_t q16(float v) {
    v = v < 0 ? 0 : v > 1 ? 1 : v;
    return (int32_t)(v * 65536.0f + 0.5f);
}

int genlink_pop(struct genlink* gl, struct smp_event* out, int max) {
    int n = 0, budget = GL_CATCHUP;
    for (int l = 0; l < GL_LFOS && n < max; ++l) {
        if (gl->type[l] < 0)
            continue;
        struct gen* g = &gl->g[l];
        if (gl->want[l] >= 1 && gl->sent[l] + 1 < gl->want[l])
            gl->sent[l] = gl->want[l] - 1; /* the FPGA ran ahead: only now and next matter */
        while (gl->sent[l] <= gl->want[l] && n < max) {
            const uint32_t seq = gl->sent[l];
            while (gl->at[l] + 1 < seq && budget > 0) { /* through the steps the FPGA has passed */
                gen_step(g);
                ++gl->at[l];
                --budget;
            }
            if (gl->at[l] + 1 < seq)
                return n; /* the rest on the next call */
            float v;
            if (seq == gl->at[l])
                v = gen_value(g);
            else if (seq == gl->at[l] + 1)
                v = gen_peek(g);
            else { /* older than the generator: can't be told any more, skip it */
                ++gl->sent[l];
                continue;
            }
            out[n++] = (struct smp_event){EV_GEN, (uint8_t)(l | gl->epoch[l] << 2), 0, (uint8_t)(seq & 255), q16(v)};
            ++gl->sent[l];
        }
    }
    return n;
}
