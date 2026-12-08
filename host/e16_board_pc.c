/* The board around fw/e16.c on the PC: host/e16_sim.py --board c runs the board's own E16 layer
 * against the E16's own core (e16/core/ui.c), host/e16_test.py checks it there. What fw/e16.c asks
 * of the board (fw/e16_board.h, fw/ctl.c's calls) is answered here:
 *   - the synth: the real fw/synth_ctl.c (its knobs, curves, routes); keep / undo a copy;
 *   - the voices: positions and states as the board keeps them, their natural values by the
 *     curves fw/e16_info.h has (the stand-in's: the board's own luts are fw/mapping.c's);
 *   - the reverb: its knobs from fw/reverb.c's defaults, its plate from fw/reverb_ctl.c;
 *   - the cutter: its CCs as fw/esplink.c keeps them;
 *   - samples, tables: from host/e16_sim.py's Card (a copy of the card, or made up), by callbacks;
 *   - a world: a clock at the tempo, the voices' notes on it (cuts while a cutter plays), the
 *     synth's chords, all into fw/e16.c's hooks as the board calls them.
 *
 *   built by host/e16_sim.py (build_board) into build/e16_sim/libe16board.so
 */
#include "../fw/e16.c" /* its statics too: the bench reads its state */

#include <math.h>

#include "../fw/reverb_ctl.h"
#include "../esp/gen/gen.h"

/* ---- the Python side ---------------------------------------------------------------------------- */
typedef int (*send_fn)(const uint8_t* m, int n);
/* voice's sample idx: fill name, ms, cols[128], tr[max]; the transients' count, -1 still loading */
typedef int (*sample_fn)(int voice, int idx, char* name, int nname, uint32_t* ms, uint8_t* cols, uint16_t* tr, int max);
typedef int (*count_fn)(int voice);
typedef int (*name_fn)(int voice, int idx, char* buf, int n); /* 0: none */
typedef int (*tname_fn)(int idx, char* buf, int n);
/* table idx at position pos (0..1): its name, the frame, the frames, 128 samples; 0 none */
typedef int (*table_fn)(int idx, double pos, char* name, int nname, int* frame, int* frames, int16_t* x128);

static struct {
    send_fn send;
    sample_fn sample;
    count_fn count;
    name_fn name;
    tname_fn tname;
    table_fn table;
} g_cb;

void pc_callbacks(send_fn s, sample_fn sm, count_fn c, name_fn n, tname_fn t, table_fn tb) {
    g_cb.send = s, g_cb.sample = sm, g_cb.count = c, g_cb.name = n, g_cb.tname = t, g_cb.table = tb;
}

/* ---- the clock, the link ------------------------------------------------------------------------ */
static uint32_t g_ms;
uint32_t e16b_ms(void) { return g_ms; }
static uint32_t g_sent, g_bytes, g_maxlen;
int e16b_send(const uint8_t* m, int n) {
    ++g_sent;
    g_bytes += (uint32_t)n;
    g_maxlen = (uint32_t)n > g_maxlen ? (uint32_t)n : g_maxlen;
    return g_cb.send ? g_cb.send(m, n) : 1;
}
static int g_room = 4096; /* the USB queue's room as a test sets it (the board's: 3 KB) */
int e16b_room(void) { return g_room; }
void pc_set_room(int bytes) { g_room = bytes; }

/* ---- the synth: fw/synth_ctl.c's knobs ----------------------------------------------------------- */
static int32_t g_knob[SP_NUM], g_kept[SP_NUM];
int synth_present(void) { return 1; }
int32_t synth_knob_get(int p) { return p >= 0 && p < SP_NUM ? g_knob[p] : 0; }
void synth_knob_set(int p, int32_t k) {
    if (p >= 0 && p < SP_NUM)
        g_knob[p] = k < 0 ? 0 : k > 65536 ? 65536 : k;
}
int synth_keep(void) { return memcpy(g_kept, g_knob, sizeof(g_kept)), 0; }
int synth_undo(void) { return memcpy(g_knob, g_kept, sizeof(g_knob)), 0; }
int synth_lfo_mode_states(int l) { /* as fw/synth_ctl.c sy_lfo_mode_states, from the shape's knob */
    const double x = sy_natural_of(SP_LFO1SHAPE + 7 * l, g_knob[SP_LFO1SHAPE + 7 * l]);
    return x >= SY_GEN_SHAPE - 0.5 ? gen_nmodes((int)(x + 0.5) - SY_GEN_SHAPE) : 3;
}

/* ---- the voices -------------------------------------------------------------------------------- */
uint32_t g_bpm_milli = 120000;
int g_cutter_on[NUM_SLOTS];
static int32_t g_vs[NUM_SLOTS][MT_NUM];

/* the drums' page's entry for a voice control: its curve (fw/e16_info.h) */
static const struct e16_cinfo* vinfo(int t) {
    for (int e = 0; e < 64; ++e)
        if (g_e16_inst[0].layout[e].kind == TK_VOICE && g_e16_inst[0].layout[e].id == t && e16_info(0, e)->label)
            return e16_info(0, e);
    return 0;
}
static double nat_at(const struct e16_cinfo* f, double k) {
    k = k < 0 ? 0 : k > 1 ? 1 : k;
    if (!f)
        return k;
    const double lo = f->lo, mid = f->mid, hi = f->hi;
    switch (f->curve) {
    case EC_TRI: return k < 0.5 ? lo + (mid - lo) * k * 2 : mid + (hi - mid) * (k - 0.5) * 2;
    case EC_EXP: return lo > 0 ? lo * pow(hi / lo, k) : lo + k * (hi - lo);
    case EC_CUBE: return lo + (hi - lo) * k * k * k;
    case EC_LIN: return lo + k * (hi - lo);
    default: return k;
    }
}
static double k_of(const struct e16_cinfo* f, double x) {
    if (!f)
        return x < 0 ? 0 : x > 1 ? 1 : x;
    const double lo = f->lo, mid = f->mid, hi = f->hi;
    double r;
    switch (f->curve) {
    case EC_TRI: r = x < mid ? 0.5 * (x - lo) / (mid - lo) : 0.5 + 0.5 * (x - mid) / (hi - mid); break;
    case EC_EXP: r = lo > 0 && x > 0 ? log(x / lo) / log(hi / lo) : 0; break;
    case EC_CUBE: r = hi != lo ? cbrt((x - lo) / (hi - lo) > 0 ? (x - lo) / (hi - lo) : 0) : 0; break;
    default: r = hi != lo ? (x - lo) / (hi - lo) : 0; break;
    }
    return r < 0 ? 0 : r > 1 ? 1 : r;
}

int mapping_slot_states(int t) { /* fw/mapping.c's */
    switch (t) {
    case MT_BUFNUM: case MT_BANK: return 128;
    case MT_REPEATS: return 127;
    case MT_MAXGRAINS: return 32;
    case MT_NOTEMODE: case MT_OUT: case MT_PAULSTRETCH: return 3;
    case MT_TEMPOLOCK: case MT_BGADVANCE: case MT_ENVHOLD: case MT_PVTRANSIENT: case MT_ALGO: case MT_CUTTER: return 2;
    default: return 0;
    }
}
int32_t mapping_slot_detent(int t) { return (void)t, -1; }
int32_t mapping_slot_get(int s, int t) {
    if (s < 0 || s >= NUM_SLOTS || t < 0 || t >= MT_NUM)
        return 0;
    return t == MT_CUTTER ? g_cutter_on[s] : g_vs[s][t];
}
void mapping_slot_set(int s, int t, int32_t x) {
    if (s < 0 || s >= NUM_SLOTS || t < 0 || t >= MT_NUM)
        return;
    if (t == MT_CUTTER)
        g_cutter_on[s] = !!x;
    else
        g_vs[s][t] = x;
}
int32_t mapping_slot_pos(int s, int t, int32_t natural_q16) {
    (void)s;
    const struct e16_cinfo* f = vinfo(t);
    if (!f || mapping_slot_states(t))
        return -1;
    return (int32_t)lround(k_of(f, natural_q16 / 65536.0) * 65536);
}
double mapping_slot_natural(int s, int t, int32_t pos) { return (void)s, nat_at(vinfo(t), pos / 65536.0); }
uint32_t slot_sixteenths(int s) { return (void)s, 16; }

/* ---- the reverb: fw/reverb.c's knobs and defaults, fw/reverb_ctl.c's plate ------------------------ */
static const int k_default[RK_NUM] = {
    [RK_SIZE] = 89, [RK_DECAY] = 82, [RK_DAMP] = 25, [RK_DIFFUSION] = 32, [RK_WANDER] = 28,
    [RK_RETURN] = 85, [RK_GLIDE] = 73, [RK_SPREAD] = 13, [RK_GLIDEMODE] = 0,
    [RK_SHIMMER] = 0, [RK_SHIMINTERVAL] = 0,
};
static int32_t q_of7(int v) { return (int32_t)(((int64_t)v * 65536 + 63) / 127); }
static int32_t g_rev[RK_NUM];
static int g_rev_dirty = 1;
int32_t reverb_knob_default_q16(int k) { return k >= 0 && k < RK_NUM ? q_of7(k_default[k]) : 0; }
int32_t reverb_knob_q16_value(int k) {
    if (k >= RK_SEND0 && k <= RK_SEND2)
        return k - RK_SEND0 < NUM_SLOTS ? mapping_slot_get(k - RK_SEND0, MT_FXSEND) : 0;
    return k > RK_NONE && k < RK_NUM ? g_rev[k] : 0;
}
void reverb_knob_q16(int k, int32_t q) {
    if (k >= RK_SEND0 && k <= RK_SEND2) {
        if (k - RK_SEND0 < NUM_SLOTS)
            mapping_slot_set(k - RK_SEND0, MT_FXSEND, q);
        return;
    }
    if (k > RK_NONE && k < RK_NUM)
        g_rev[k] = q < 0 ? 0 : q > 65536 ? 65536 : q, g_rev_dirty = 1;
}
int reverb_knob_states(int k) { return k == RK_GLIDEMODE ? 2 : k == RK_SHIMINTERVAL ? 3 : 0; }
int reverb_knob_value(int k) { return (int)(((int64_t)reverb_knob_q16_value(k) * 127 + 32768) >> 16); }
void reverb_knob(int k, int v) { reverb_knob_q16(k, q_of7(v)); }

static struct rv_ctl g_rvc;
static struct rv_regs g_rvo;
static struct rv_params g_rvp;
static int g_rv_on;
static uint32_t g_rv_ms;
static double kf(int k) { return g_rev[k] / 65536.0; }
static void plate_params(void) { /* fw/reverb.c params_from_knobs (as host/e16_sim.py plate_params) */
    const double decay = 0.1 * pow(300.0, kf(RK_DECAY)), hf = decay * pow(2.0, -10.0 * kf(RK_DAMP));
    const double w = kf(RK_WANDER);
#define Q(x) ((int32_t)((x) * 65536 + 0.5))
    const struct rv_params p = {.decay = Q(decay), .time = Q(1 - kf(RK_SIZE)), .glide = Q(0.001 * pow(10000.0, kf(RK_GLIDE))),
                                .hf_decay = Q(hf), .rand1 = Q(kf(RK_DIFFUSION)), .rand2 = Q(2 * kf(RK_SPREAD)),
                                .wander = Q(0.1 * w * w), .glide_mode = g_rev[RK_GLIDEMODE] >= 32768};
#undef Q
    g_rvp = p;
    if (!g_rv_on)
        rv_init(&g_rvc, 48000, 12345, &p), g_rv_on = 1;
    else
        rv_set(&g_rvc, &p);
    g_rev_dirty = 0;
}
void e16b_plate(uint32_t rails[16], uint32_t* lo_ms, uint32_t* hi_ms) {
    if (g_rev_dirty)
        plate_params();
    int n = g_rv_ms ? (int)((g_ms - g_rv_ms) * 48 / 256) : 1; /* the blocks since the last look */
    g_rv_ms = g_ms;
    for (n = n > 400 ? 400 : n < 1 ? 1 : n; n-- > 0;)
        rv_block(&g_rvc, &g_rvo);
    for (int r = 0; r < 16; ++r)
        rails[r] = g_rvo.target[r];
    const double d = g_rvp.decay / 65536.0, h = g_rvp.hf_decay / 65536.0;
    *lo_ms = (uint32_t)(d * 1000 + 0.5);
    *hi_ms = (uint32_t)((h < d ? h : d) * 1000 + 0.5);
}

/* ---- the cutter: fw/esplink.c's CCs ----------------------------------------------------------- */
static int g_cutcc[128]; /* 0 none, else value + 1 */
static uint32_t g_cut_sent;
int mapping_cutter_channel(void) { return 16; }
int esplink_cutter_cc(int cc) { return cc >= 0 && cc < 128 && g_cutcc[cc] ? g_cutcc[cc] - 1 : -1; }
int esplink_cutter_default(int cc) {
    return cc == 25 ? 4 : cc == 46 || cc == 62 ? 127 : cc == 49 || cc == 50 ? 64 : cc >= 31 && cc < 63 ? 0 : 64;
}
int esplink_cutter_cc_def(int cc) {
    const int v = esplink_cutter_cc(cc);
    return v < 0 ? esplink_cutter_default(cc) : v;
}
void esplink_forward_midi(uint8_t st, uint8_t d1, uint8_t d2) {
    if ((st & 0xF0) == 0xB0 && d1 < 128)
        g_cutcc[d1] = d2 + 1;
    ++g_cut_sent;
}

/* ---- samples, tables, sources ----------------------------------------------------------------- */
int e16b_sample(int voice, char* name, int nname, uint32_t* ms, uint8_t cols[128], uint16_t* tr, int max) {
    if (voice < 0 || voice >= NUM_SLOTS || !g_cb.sample)
        return -1;
    uint16_t dummy[1];
    return g_cb.sample(voice, g_vs[voice][MT_BUFNUM], name, nname, ms, cols, max ? tr : dummy, max);
}
static int g_lib_banks, g_lib_samples; /* the library's counts as a test sets them (0: the card's) */
int e16b_sample_count(int voice) {
    if (g_lib_samples)
        return g_lib_samples;
    return g_cb.count && voice >= 0 && voice < NUM_SLOTS ? g_cb.count(voice) : 0;
}
int e16b_bank_count(int voice) { return voice >= 0 && voice < NUM_SLOTS ? g_lib_banks : 0; }
const char* e16b_sample_name(int voice, int idx) {
    static char buf[4][64];
    static int k;
    char* b = buf[k++ & 3];
    return g_cb.name && g_cb.name(voice, idx, b, sizeof(buf[0])) ? b : 0;
}
const char* e16b_table_name(int idx) {
    static char buf[4][64];
    static int k;
    char* b = buf[k++ & 3];
    return g_cb.tname && g_cb.tname(idx, b, sizeof(buf[0])) ? b : 0;
}
int e16b_table(int o, char* name, int nname, int* frame, int* frames, uint8_t data[128]) {
    const int bank = ctl_syn_int(o ? SP_B_BANK : SP_A_BANK), tab = ctl_syn_int(o ? SP_B_TABLE : SP_A_TABLE);
    const double pos = sy_natural_of(o ? SP_B_POS : SP_A_POS, g_knob[o ? SP_B_POS : SP_A_POS]);
    int16_t x[128];
    if (!g_cb.table || !g_cb.table(bank * 128 + tab, pos, name, nname, frame, frames, x))
        return 0;
    int32_t pk = 1; /* as fw/e16_board.c */
    for (int k = 0; k < 128; ++k)
        pk = x[k] > pk ? x[k] : -x[k] > pk ? -x[k] : pk;
    for (int k = 0; k < 128; ++k)
        data[k] = (uint8_t)(63 + (x[k] * 63 + (x[k] >= 0 ? pk / 2 : -pk / 2)) / pk);
    return 1;
}
static uint32_t g_note_ms; /* the last chord's start, its velocity and top note: the voices' sources */
static int g_note_vel = 100, g_note_top = 67;
int32_t e16b_source(int src) { /* the LFOs as sines at their rate (synced: a beat), the macros; the
                                  envelopes from the last chord (each a decay of its own length) */
    if (src >= SYS_ENV1 && src <= SYS_ENV3) {
        const double t = (g_ms - g_note_ms) / 1000.0, tau = 0.15 * (src - SYS_ENV1 + 1);
        return (int32_t)lround(65536 * (t < 0.01 ? t / 0.01 : exp(-(t - 0.01) / tau)));
    }
    if (src == SYS_VEL || src == SYS_NOTE)
        return (src == SYS_VEL ? g_note_vel : g_note_top) * 65536 / 127;
    if (src == SYS_RAND)
        return (int32_t)((g_note_ms * 2654435761u) >> 16);
    if (src >= SYS_LFO1 && src <= SYS_LFO4) {
        const int l = src - SYS_LFO1;
        double hz = sy_natural_of(SP_LFO1RATE + 7 * l, g_knob[SP_LFO1RATE + 7 * l]);
        if (ctl_syn_int(SP_LFO1SYNC + 7 * l))
            hz = g_bpm_milli / 60000.0;
        return (int32_t)lround(65536 * sin(2 * M_PI * hz * g_ms / 1000.0));
    }
    if (src >= SYS_MACRO1 && src <= SYS_MACRO4)
        return g_knob[SP_MACRO1 + src - SYS_MACRO1];
    return 0;
}

/* ---- the generators: the ESP's own (esp/gen/gen.c), a step a cycle of the LFO's rate (fw/e16.c
   lfo_period) on a phase that runs at the rate now (as fw/synth_ctl.c's: a new rate takes the rest
   of the cycle at once), their last steps kept as fw/synth_ctl.c keeps them for the LFO view ---- */
static struct {
    struct gen g;
    int type1, mode; /* type + 1, 0 a classic shape */
    uint32_t seed;
    float ch;
    double ph; /* cycles, a step at 1 */
    uint8_t tr[SY_GEN_TRACE], tn, tpos;
    uint32_t ver;
} g_gen[4];
static void gens(uint32_t dt) {
    for (int l = 0; l < 4; ++l) {
        const int b = SP_LFO1SHAPE + 7 * l, type = lfo_gen(l + 1);
        const int nm = type >= 0 ? gen_nmodes(type) : 1, m = ctl_syn_int(b + 3);
        const int mode = m < 0 ? 0 : m > nm - 1 ? nm - 1 : m;
        const uint32_t seed = (uint32_t)g_knob[b + 6] + 1; /* fw/synth_ctl.c gen_config */
        const float ch = (float)sy_natural_of(SP_LFO1BOUNCE + l, g_knob[SP_LFO1BOUNCE + l]);
        if (type + 1 != g_gen[l].type1 || (type >= 0 && (mode != g_gen[l].mode || seed != g_gen[l].seed))) {
            g_gen[l].type1 = type + 1, g_gen[l].mode = mode, g_gen[l].seed = seed, g_gen[l].ch = ch;
            g_gen[l].tn = g_gen[l].tpos = 0, ++g_gen[l].ver, g_gen[l].ph = 1; /* its first step now */
            if (type >= 0)
                gen_init(&g_gen[l].g, type, mode, ch, seed);
        }
        if (type < 0)
            continue;
        if (ch != g_gen[l].ch)
            g_gen[l].ch = ch, gen_set_character(&g_gen[l].g, ch);
        int unit;
        int32_t per;
        lfo_period(l + 1, &unit, &per);
        double p = unit == E16_PU_BEAT ? per * 60000000.0 / E16_PU_BEAT_DIV / g_bpm_milli : per;
        p = p < 5 ? 5 : p;
        g_gen[l].ph += dt / p;
        for (int k = 0; k < SY_GEN_TRACE && g_gen[l].ph >= 1; ++k) {
            const float v = gen_step(&g_gen[l].g);
            g_gen[l].tr[g_gen[l].tpos] = (uint8_t)lround((v < 0 ? 0 : v > 1 ? 1 : v) * 126);
            g_gen[l].tpos = (uint8_t)((g_gen[l].tpos + 1) % SY_GEN_TRACE);
            g_gen[l].tn = (uint8_t)(g_gen[l].tn < SY_GEN_TRACE ? g_gen[l].tn + 1 : SY_GEN_TRACE);
            ++g_gen[l].ver, g_gen[l].ph -= 1;
        }
        if (g_gen[l].ph >= 1) /* far behind (the clock jumped): from now */
            g_gen[l].ph = 0;
    }
}
int e16b_gen_trace(int l, uint8_t* v, int max, uint32_t* ver) {
    l &= 3;
    *ver = g_gen[l].ver;
    if (!g_gen[l].type1)
        return 0;
    const int n = g_gen[l].tn < max ? g_gen[l].tn : max;
    for (int j = 0; j < n; ++j)
        v[j] = g_gen[l].tr[(g_gen[l].tpos + SY_GEN_TRACE - n + j) % SY_GEN_TRACE];
    return n;
}

/* ---- the world: a clock, notes ----------------------------------------------------------------- */
static uint32_t g_step, g_next_step_us, g_seed = 7;
static uint64_t g_us;
static int g_playing = 1, g_world = 1;
static uint32_t rnd(void) { return g_seed = g_seed * 1664525u + 1013904223u; }

static void sixteenth(uint32_t s16) {
    const int k = (int)(s16 % 16);
    /* the drums: the loop's own 16th, a cut now and then while a cutter plays it */
    uint32_t pos = (uint32_t)((uint64_t)(s16 % 16) * (1u << 30) / 16);
    if (g_cutter_on[0] && rnd() % 4 == 0)
        pos = (uint32_t)((uint64_t)(rnd() % 16) * (1u << 30) / 16);
    if (k % 2 == 0 || rnd() % 3 == 0)
        e16_voice_trig(0, pos, 0);
    if (k % 4 == 2) /* melody 1 */
        e16_voice_trig(1, (uint32_t)((uint64_t)(rnd() % 128) * (1u << 30) / 128), 0);
    if (k == 0 || k == 10) /* melody 2 */
        e16_voice_trig(2, (uint32_t)((uint64_t)(rnd() % 128) * (1u << 30) / 128), 0);
    if (k == 0) { /* the synth: a chord a bar, I vi IV V in C, voiced near the middle */
        static const int ch[4][4] = {{48, 60, 64, 67}, {45, 60, 64, 69}, {41, 60, 65, 69}, {43, 59, 62, 67}};
        const int* c = ch[(s16 / 16) % 4];
        for (int i = 0; i < 4; ++i)
            e16_synth_note(c[i], 100);
        g_note_ms = g_ms, g_note_top = c[3];
    }
}

/* the PC's main loop at now (ms): the clock's 32nds, the notes, then the E16 layer's poll */
void pc_tick(uint32_t now) {
    const uint32_t dt = now - g_ms;
    g_ms = now;
    g_us += (uint64_t)dt * 1000;
    const uint32_t us32 = (uint32_t)(60000000000ull / g_bpm_milli / 8); /* a 32nd */
    if (g_world)
        while (g_us >= g_next_step_us) {
            g_next_step_us += us32;
            e16_tick32(g_step, g_playing);
            if (g_playing && g_step % 2 == 0)
                sixteenth(g_step / 2);
            ++g_step;
        }
    gens(dt);
    e16_poll();
    if (g_us > 0xF0000000u) /* keep the counters small */
        g_us -= 0x80000000u, g_next_step_us -= 0x80000000u;
}

/* host/ctl_rules_test.py's oracle: what a fresh page would tell the E16 of each encoder now (CTRL,
   VALUE, PULSE, BAND, then DESC), sent as they are; nothing the board keeps changes */
void pc_fresh(void) {
    static uint32_t fp[16][FP_N];
    const uint16_t due = g_e.desc_due;
    memcpy(fp, g_fp, sizeof(fp));
    for (int i = 0; i < 16; ++i) {
        struct ec e;
        if (ctl_at(i, &e))
            ctl_msgs(&e, 1), desc_msg(&e);
    }
    g_e.desc_due = due;
    memcpy(g_fp, fp, sizeof(fp));
}
int pc_desc_due(void) { return g_e.desc_due; }

void pc_world(int on, int playing) { g_world = on, g_playing = playing; }
void pc_set_bpm(uint32_t milli) { g_bpm_milli = milli; }
void pc_lib_counts(int banks, int samples) { g_lib_banks = banks, g_lib_samples = samples; }
static int g_ntab; /* the card's wavetable catalogue: its last file number + 1 (0: none, 128 a bank) */
int synth_table_count(void) { return g_ntab; }
void pc_tables(int n) { g_ntab = n; }

void pc_init(void) {
    scales_init();
    for (int p = 0; p < SP_NUM; ++p)
        g_knob[p] = sy_default_knob(p);
    memcpy(g_kept, g_knob, sizeof(g_kept));
    for (int k = 0; k < RK_NUM; ++k)
        g_rev[k] = reverb_knob_default_q16(k);
    g_rev_dirty = 1;
}
/* the voices' starting values (the stand-in's, from host/e16_sim.py) */
void pc_voice(int s, int t, int32_t x) { mapping_slot_set(s, t, x); }

/* what the bench reads */
uint32_t pc_sent(void) { return g_sent; }
uint32_t pc_bytes(void) { return g_bytes; }
uint32_t pc_maxlen(void) { return g_maxlen; }
uint32_t pc_cut_sent(void) { return g_cut_sent; }
int32_t pc_knob(int p) { return synth_knob_get(p); }
int32_t pc_rev(int k) { return reverb_knob_q16_value(k); }
int32_t pc_vs(int s, int t) { return mapping_slot_get(s, t); }
int pc_cc(int cc) { return esplink_cutter_cc_def(cc); }
/* fw/e16.c's state: instrument, page, Shift, assigning (its source), the pinned view, the encoders
   held (bits), messages it sent / dropped, bad bytes (out of 7 bits, too long), extras held back */
void pc_state(int32_t* o) {
    o[0] = g_e.inst, o[1] = g_e.page, o[2] = g_e.shift, o[3] = g_e.assign, o[4] = g_e.pinned;
    o[5] = g_e.pressed, o[6] = (int32_t)g_e.sent, o[7] = (int32_t)g_e.dropped, o[8] = (int32_t)g_e.errors;
    o[9] = g_e.hello, o[10] = npages(g_e.inst), o[11] = (int32_t)g_e.rx, o[12] = (int32_t)g_e.held;
}
const char* pc_inst_name(int k) { return k >= 0 && k < NINST ? g_e16_inst[k].name : 0; }
