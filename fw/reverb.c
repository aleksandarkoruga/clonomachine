/* The plate reverb from the soft core, see reverb.h. The knobs (16 bits each) become the UGen's
 * parameters here; reverb_service() applies them (once per main-loop pass, however many CCs
 * came) and runs the control once per 256-sample block, writing the 48 rail registers. */
#include "reverb.h"

#include <stdio.h>

#include "../include/sampler_regs.h"
#include "dmath.h"
#include "engine.h"
#include "mapping.h"
#include "midimap.h"
#include "reverb_ctl.h"
#include "slot.h"
#include "sysroute.h"

static struct rv_ctl g_rv;
static struct rv_params g_p;
static struct rv_regs g_regs;
static int32_t g_knob[RK_NUM]; /* 0..65536 */
static int g_dirty, g_inited;
static uint32_t g_blk;
static int32_t g_last_gain[RV_RAILS], g_last_pole[RV_RAILS];

/* defaults (in 128 steps): a medium plate, 4 s, a little damped and modulated, the return at 1 */
static const int k_default[RK_NUM] = {
    [RK_SIZE] = 89, [RK_DECAY] = 82, [RK_DAMP] = 25, [RK_DIFFUSION] = 32, [RK_WANDER] = 28,
    [RK_RETURN] = 85, [RK_GLIDE] = 73, [RK_SPREAD] = 13, [RK_GLIDEMODE] = 0,
    [RK_SHIMMER] = 0, [RK_SHIMINTERVAL] = 0,
};

static int32_t q16(double x) { return (int32_t)(x * 65536.0 + 0.5); }
static double pow_d(double b, double e) { return d_exp(e * d_log(b)); }

static int32_t q_of7(int v) { return (int32_t)(((int64_t)v * 65536 + 63) / 127); } /* 0..127 -> 0..65536 */
static double k_of(int k) { return g_knob[k] / 65536.0; }

/* the knobs -> the UGen's inputs */
static void params_from_knobs(struct rv_params* p) {
    const double size = k_of(RK_SIZE), dec = k_of(RK_DECAY), damp = k_of(RK_DAMP);
    const double decay = 0.1 * pow_d(300.0, dec);                  /* 0.1 .. 30 s          */
    p->time = q16(1.0 - size);                                     /* 127: the biggest     */
    p->decay = q16(decay);
    p->hf_decay = q16(decay * pow_d(2.0, -10.0 * damp));           /* 0: no damping        */
    p->rand1 = q16(k_of(RK_DIFFUSION));                            /* 0 .. 1               */
    const double wv = k_of(RK_WANDER);
    p->wander = q16(0.1 * wv * wv);                                /* 0 .. 0.1             */
    p->glide = q16(0.001 * pow_d(10000.0, k_of(RK_GLIDE)));        /* 1 ms .. 10 s         */
    p->rand2 = q16(2.0 * k_of(RK_SPREAD));                         /* 0 .. 2               */
    p->glide_mode = g_knob[RK_GLIDEMODE] >= 32768;
}

/* the shimmer's interval: 0 an octave up, 1 an octave and a fifth up (both), 2 an octave up and
   one down (both) */
static int shim_interval(void) { return (int)(((int64_t)g_knob[RK_SHIMINTERVAL] * 2 + 32768) >> 16); }

int reverb_knob_states(int k) { return k == RK_GLIDEMODE ? 2 : k == RK_SHIMINTERVAL ? 3 : 0; }

/* the shimmer (rtl/reverb_unit.v): the knob is the loop's feedback, 0 .. 3 (the octaves build up
   from ~1); up + down 0 .. 0.4 (above ~0.35 it holds itself up: a drone); the shifters' phase
   increments (ratio - 1) * 2^21 */
static void write_shimmer(void) {
    static const int32_t inc_up = 2097152, inc_fifth = 1045025, inc_down = -1048576; /* 2, 1.4983, 0.5 */
    const int iv = shim_interval();
    const int64_t fb_max = iv == 2 ? 13107 : 98304; /* Q3.15: 0.4, 3 */
    eng_write(SMP_ADDR(SMP_REV_PAGE1, SMP_REV_SH_FB), (uint32_t)(((int64_t)g_knob[RK_SHIMMER] * fb_max) >> 16));
    eng_write(SMP_ADDR(SMP_REV_PAGE1, SMP_REV_SH_INC0), (uint32_t)inc_up);
    eng_write(SMP_ADDR(SMP_REV_PAGE1, SMP_REV_SH_INC1), (uint32_t)(iv == 1 ? inc_fifth : inc_down));
    eng_write(SMP_ADDR(SMP_REV_PAGE1, SMP_REV_SH_DUAL), iv != 0);
}

static void write_return(void) { /* u4.12, 0 .. 1.5 */
    eng_write(SMP_ADDR(SMP_GLOBAL_SLOT, SMP_G_REV_RETURN), (uint32_t)(((int64_t)g_knob[RK_RETURN] * 6144) >> 16));
}

static void write_regs(int all) {
    for (int r = 0; r < RV_RAILS; ++r) {
        eng_write(SMP_ADDR(SMP_REV_PAGE0, r), g_regs.target[r]);
        if (all || g_regs.gain[r] != g_last_gain[r])
            eng_write(SMP_ADDR(SMP_REV_PAGE0, 16 + r), (uint32_t)g_regs.gain[r]);
        if (all || g_regs.pole[r] != g_last_pole[r])
            eng_write(SMP_ADDR(SMP_REV_PAGE1, r), (uint32_t)g_regs.pole[r]);
        g_last_gain[r] = g_regs.gain[r];
        g_last_pole[r] = g_regs.pole[r];
    }
}

void reverb_init(void) {
    for (int k = 0; k < RK_NUM; ++k)
        g_knob[k] = q_of7(k_default[k]);
    params_from_knobs(&g_p);
    rv_init(&g_rv, eng_fs_q16() >> 16, 0x5EED, &g_p);
    rv_block(&g_rv, &g_regs);
    write_regs(1);
    write_return();
    write_shimmer();
    g_blk = eng_status(SMP_SG_SAMPLES) >> RV_BLOCK_LOG2;
    g_inited = 1;
}

void reverb_knob(int k, int v) {
    v = v < 0 ? 0 : v > 127 ? 127 : v;
    if (k >= RK_SEND0 && k <= RK_SEND2) /* a send as it always was: v * 65536 / 127 */
        reverb_knob_q16(k, v * 65536 / 127);
    else
        reverb_knob_q16(k, q_of7(v));
}

void reverb_knob_q16(int k, int32_t q) {
    if (k <= RK_NONE || k >= RK_NUM)
        return;
    q = q < 0 ? 0 : q > 65536 ? 65536 : q;
    if (k >= RK_SEND0 && k <= RK_SEND2) { /* a voice's send, as its fxSend knob */
        const int s = k - RK_SEND0;
        if (s < NUM_SLOTS) {
            g_slots[s].fxsend_q16 = q;
            slot_apply_output(s);
        }
        return;
    }
    g_knob[k] = q;
    if (k == RK_RETURN)
        write_return();
    else if (k == RK_SHIMMER || k == RK_SHIMINTERVAL)
        write_shimmer();
    else
        g_dirty = 1;
}

int32_t reverb_knob_default_q16(int k) { return k >= 0 && k < RK_NUM ? q_of7(k_default[k]) : 0; }
int32_t reverb_knob_q16_value(int k) {
    int32_t b;
    if (k >= RK_SEND0 && k <= RK_SEND2) /* the voice's own send (its knob as set) */
        return k - RK_SEND0 < NUM_SLOTS ? mapping_slot_get(k - RK_SEND0, MT_FXSEND) : 0;
    if (sysroute_base(SR_KIND_REVERB, 0, k, &b)) /* a system route moves it: the knob as set */
        return b;
    return reverb_knob_q16_raw(k);
}
int32_t reverb_knob_q16_raw(int k) { return k > RK_NONE && k < RK_NUM ? g_knob[k] : 0; }

int reverb_knob_value(int k) { return (int)(((int64_t)reverb_knob_q16_value(k) * 127 + 32768) >> 16); }

void reverb_service(void) {
    if (!g_inited)
        return;
    if (g_dirty) { /* however many CCs came, one recomputation */
        g_dirty = 0;
        params_from_knobs(&g_p);
        rv_set(&g_rv, &g_p);
    }
    const uint32_t blk = eng_status(SMP_SG_SAMPLES) >> RV_BLOCK_LOG2;
    uint32_t n = blk - g_blk;
    if (!n)
        return;
    if (n > 4) /* the loader held us up: catch up a little, the plate glides on */
        n = 4;
    while (n--)
        rv_block(&g_rv, &g_regs);
    write_regs(0);
    g_blk = blk;
}

static void print_q16(const char* name, int32_t v, const char* unit) {
    printf(" %s %lu.%03lu%s", name, (unsigned long)(v >> 16), (unsigned long)(((v & 0xFFFF) * 1000) >> 16), unit);
}

/* `revbench`: the control block's cost, on a copy (the plate itself is not touched) */
void reverb_bench(void) {
    static struct rv_ctl c;
    static struct rv_regs o;
    c = g_rv;
    const uint32_t t0 = eng_status(SMP_SG_SAMPLES);
    for (int i = 0; i < 500; ++i)
        rv_block(&c, &o);
    const uint32_t t1 = eng_status(SMP_SG_SAMPLES);
    for (int i = 0; i < 500; ++i)
        write_regs(0);
    const uint32_t t2 = eng_status(SMP_SG_SAMPLES);
    printf("rv_block %lu us, write_regs %lu us (each)\n", (unsigned long)((t1 - t0) * 1000 / 48 / 500),
           (unsigned long)((t2 - t1) * 1000 / 48 / 500));
}

void reverb_status(void) {
    printf("rev:");
    for (int k = RK_SIZE; k <= RK_GLIDEMODE; ++k)
        printf(" %s %d", rk_names[k], reverb_knob_value(k)); /* in 128 steps, as "rev" sets them */
    printf("  sends");
    for (int s = 0; s < NUM_SLOTS; ++s)
        printf(" %ld", (long)((g_slots[s].fxsend_q16 * 127 + 32768) / 65536)); /* rounded: reads back as set */
    printf("\n    ");
    print_q16("time", g_p.time, "");
    print_q16("decay", g_p.decay, " s");
    print_q16("hfDecay", g_p.hf_decay, " s");
    print_q16("rand1", g_p.rand1, "");
    print_q16("wander", g_p.wander, "");
    print_q16("glide", g_p.glide, " s");
    print_q16("rand2", g_p.rand2, "");
    printf(" glideMode %d  shimmer %d %s", g_p.glide_mode, reverb_knob_value(RK_SHIMMER),
           shim_interval() == 2 ? "up+down" : shim_interval() == 1 ? "oct+fifth" : "octave");
    printf("  rail lengths");
    for (int r = 0; r < RV_RAILS; r += 5)
        printf(" %lu", (unsigned long)(g_regs.target[r] >> 20));
    printf(" ...\n");
}

/* the plate as the E16's view draws it (fw/e16_board.c): the rails' lengths now (samples Q20),
   the lows' and the highs' T60 (ms) */
void reverb_view(uint32_t rails[16], uint32_t* t60_lo_ms, uint32_t* t60_hi_ms) {
    for (int r = 0; r < 16 && r < RV_RAILS; ++r)
        rails[r] = g_regs.target[r];
    const uint32_t lo = (uint32_t)(((int64_t)g_p.decay * 1000) >> 16), hi = (uint32_t)(((int64_t)g_p.hf_decay * 1000) >> 16);
    *t60_lo_ms = lo;
    *t60_hi_ms = hi && hi < lo ? hi : lo;
}
