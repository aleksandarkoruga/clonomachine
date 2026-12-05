/* The Midi Fighter Twister's controls (fw/twister.c) on the PC, the encoders and switches fed as
 * it sends them: harmLead on the harmony page, the reverb in 16 bits with a stepped glide mode,
 * the cutter's stepped CCs as the ESP reads them, the LFO banks' destination slots (a route made,
 * found, moved, freed), the detents (several on a control, at the tempo), taps and double taps.
 * The synth is the real fw/synth_ctl.c; the voices, the reverb, the ESP and USB are stand-ins.
 *
 *   gcc -O2 -Wall -Ihost/test_stub -Iinclude -Ifw host/test_twister.c fw/synth_ctl.c fw/synth_filt_ctl.c \
 *       fw/scales.c -lm -o build/test_twister && build/test_twister
 */
#include "../fw/twister.c"

#include <math.h>

#include "../fw/scales.h"

uint32_t g_test_samples = 1000;
uint32_t g_bpm_milli = 120000;

/* ---- stand-ins ---- */
int usbh_twister_send(uint8_t st, uint8_t d1, uint8_t d2) { return (void)st, (void)d1, (void)d2, 1; }
int usbh_twister_ok(void) { return 1; }

static int32_t g_knob[SP_NUM];
int synth_present(void) { return 1; }
int32_t synth_knob_get(int p) { return g_knob[p]; }
void synth_knob_set(int p, int32_t k) { g_knob[p] = k < 0 ? 0 : k > 65536 ? 65536 : k; }
int synth_keep(void) { return 0; }
int synth_undo(void) { return 0; }

static int32_t g_rev[RK_NUM];
void reverb_knob_q16(int k, int32_t q) { g_rev[k] = q; }
int32_t reverb_knob_q16_value(int k) { return g_rev[k]; }
int32_t reverb_knob_default_q16(int k) { return k == RK_SIZE ? 45875 : 0; }
void reverb_knob(int k, int v) { g_rev[k] = v * 65536 / 127; }
int reverb_knob_value(int k) { return g_rev[k] * 127 / 65536; }
int reverb_knob_states(int k) { return k == RK_GLIDEMODE ? 2 : k == RK_SHIMINTERVAL ? 3 : 0; } /* as fw/reverb.c */

static int g_cc[128];
static int g_cut_sent;
int mapping_cutter_channel(void) { return 15; }
int esplink_cutter_cc(int cc) { return g_cc[cc]; }
void esplink_forward_midi(uint8_t st, uint8_t d1, uint8_t d2) {
    (void)st;
    g_cc[d1] = d2;
    ++g_cut_sent;
}

/* the voices: continuous controls as plain positions; the interval's curve 0 .. 0.25 s linear,
   the rate's 0 .. 1 .. 3 (two lines) */
static int32_t g_slot[MT_NUM];
int mapping_slot_states(int t) { return t == MT_ALGO || t == MT_TEMPOLOCK ? 2 : 0; }
int32_t mapping_slot_detent(int t) { return (void)t, -1; }
int32_t mapping_slot_get(int s, int t) { return (void)s, g_slot[t]; }
void mapping_slot_set(int s, int t, int32_t x) { (void)s, g_slot[t] = x; }
int32_t mapping_slot_pos(int s, int t, int32_t x) {
    (void)s;
    if (t == MT_INTERVAL)
        return (int32_t)((int64_t)x * 65536 / (65536 / 4));
    if (t == MT_RATE)
        return x <= 65536 ? x / 2 : 32768 + (x - 65536) / 4;
    return -1;
}

/* ---- the hands ---- */
static int fails;
static void check(int ok, const char* what) {
    printf("  %-70s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok)
        ++fails;
}
static void wait_ms(int ms) { g_test_samples += (uint32_t)ms * 48; }
static void inst(const char* name) {
    for (int i = 0; i < NINST; ++i)
        if (!strcmp(g_inst[i].name, name)) {
            set_inst(i);
            return;
        }
    printf("  no instrument %s\n", name);
    ++fails;
}
static void enc(int n, int ticks) { /* turned one tick at a time */
    for (int i = 0; i < (ticks < 0 ? -ticks : ticks); ++i) {
        twister_midi(0xB0, (uint8_t)n, ticks > 0 ? 65 : 63);
        wait_ms(5);
    }
}
static void press(int n) { twister_midi(0xB1, (uint8_t)n, 127); }
static void release(int n) { twister_midi(0xB1, (uint8_t)n, 0); }
static void tap_enc(int n) {
    press(n);
    wait_ms(80);
    release(n);
    wait_ms(120);
}
static int si(int p) { return syn_int(p); }
static double snat(int p) { return sy_natural_of(p, g_knob[p]); }

int main(void) {
    scales_init();
    for (int p = 0; p < SP_NUM; ++p)
        g_knob[p] = sy_default_knob(p);
    for (int k = 0; k < RK_NUM; ++k)
        g_rev[k] = 32768;
    for (int c = 0; c < 128; ++c)
        g_cc[c] = 64;
    g_rev[RK_GLIDEMODE] = 0;
    twister_attach(1);

    printf("pages (the E16's):\n");
    int dup = 0, live = 0;
    for (int i = 0; i < NINST; ++i)
        for (int n = 0; n < NENC; ++n) {
            const struct ctl* a = &g_inst[i].layout[n];
            if (a->kind == TK_NONE || a->kind == TK_SLOT)
                continue;
            if (a->kind == TK_SYN && ((a->id >= SP_LIVEATTACK && a->id <= SP_LIVEPOS) ||
                                      a->id == SP_PRESETA || a->id == SP_PRESETB || a->id == SP_PRESETMORPH))
                ++live;
            for (int j = 0; j <= i; ++j)
                for (int m = 0; m < (j == i ? n : NENC); ++m) {
                    const struct ctl* b = &g_inst[j].layout[m];
                    const int va = a->voice == VI ? g_inst[i].voice : a->voice, vb = b->voice == VI ? g_inst[j].voice : b->voice;
                    if (a->kind == b->kind && a->id == b->id && (a->kind != TK_VOICE || va == vb))
                        ++dup;
                }
        }
    check(!dup, "every parameter in one place only");
    check(!live, "the Machinedrum's live controls and presets on no page");

    printf("harmony:\n");
    inst("harmony");
    check(g_inst[g_tw.inst].layout[10].kind == TK_SYN && g_inst[g_tw.inst].layout[10].id == SP_HARMLEAD,
          "harmLead on encoder 11");
    enc(10, 4);
    check(si(SP_HARMLEAD) == 1, "4 ticks: harmLead on");
    tap_enc(10);
    check(si(SP_HARMLEAD) == 0, "a tap: off again");
    wait_ms(1000);
    tap_enc(10);
    check(si(SP_HARMLEAD) == 1, "a tap later: on");
    wait_ms(1000);
    press(10);
    wait_ms(600);
    release(10);
    check(si(SP_HARMLEAD) == 1, "held 0.6 s: not a tap");
    press(10);
    enc(10, -4);
    release(10);
    check(si(SP_HARMLEAD) == 0, "pressed and turned: a step (coarse), not a tap");

    printf("reverb:\n");
    inst("reverb");
    const int32_t size0 = g_rev[RK_SIZE];
    enc(0, 1);
    check(g_rev[RK_SIZE] - size0 == 65536 / 512, "size: a tick is 1/512 of the range (16 bits, not 1/127)");
    enc(8, 3);
    check(g_rev[RK_GLIDEMODE] == 0, "glide mode: 3 ticks stay on lag");
    enc(8, 1);
    check(g_rev[RK_GLIDEMODE] == 65536, "the 4th: constant");
    tap_enc(8);
    check(g_rev[RK_GLIDEMODE] == 0, "a tap: lag");
    wait_ms(1000);
    tap_enc(0);
    tap_enc(0);
    check(g_rev[RK_SIZE] == 45875, "a double tap on size: its default");
    enc(7, -2000);
    enc(7, 250); /* 1 is 256 ticks up: caught from 6 away, then held for 12 */
    check(g_rev[RK_SPREAD] == 32768, "spread turned up from 0: stops at 1 (x1)");
    enc(7, 11);
    check(g_rev[RK_SPREAD] == 32768, "held there 11 more ticks");
    enc(7, 1);
    check(g_rev[RK_SPREAD] > 32768, "the 12th moves on");

    printf("cutter:\n");
    inst("cutter");
    g_cc[30] = 0;
    enc(14, 4);
    check(cut_reads(30, g_cc[30]) == 1, "preset: 4 ticks, the next preset (as the ESP reads it)");
    enc(14, 40);
    check(cut_reads(30, g_cc[30]) == 6 && g_cc[30] == cut_value(30, 6), "and on to the last, 7 presets");
    g_cc[26] = 64;
    const int ph = cut_reads(26, 64);
    enc(10, 4);
    check(cut_reads(26, g_cc[26]) == ph + 1, "phrases per section: one more in 4 ticks");
    g_cc[28] = 0;
    tap_enc(12);
    check(g_cc[28] >= 64, "samples switch: a tap flips it");
    g_cc[16] = 64;
    enc(0, 3);
    check(g_cc[16] == 67, "energy: one a tick (128 steps)");
    int all = 1;
    for (int cc = 25; cc <= 30; ++cc)
        for (int st = 0; st < cut_states(cc); ++st)
            all &= cut_reads(cc, cut_value(cc, st)) == st;
    check(all, "every state's CC value reads back as it");

    printf("synth mod (bank n = LFO n, its destination slots):\n");
    inst("synth mod");
    for (int r = 0; r < 8; ++r)
        clear_route(r);
    const int d0 = 16 + 8, a0 = 16 + 9, d1 = 16 + 10; /* bank 2: LFO 2's first two slots */
    struct ctl tmp;
    check(ctl_of(a0, &tmp) == 0, "an empty slot's amount is dark");
    enc(d0, 4);
    int r0 = slot_route(2, 0);
    check(r0 == 0 && si(RT(0, 0)) == SYS_LFO2 && si(RT(0, 1)) == 2, "4 ticks on an empty destination: route 1, LFO 2 -> dest 2");
    check(ctl_of(a0, &tmp) && tmp.id == RT(0, 2), "its amount is route 1's");
    enc(a0, 12 + 20);
    check(snat(RT(0, 2)) > 0.01, "the amount turns (past the 0 detent)");
    enc(d1, 6);
    check(slot_route(2, 1) == 1 && si(RT(1, 1)) == 3, "the next slot: route 2, dest 3");
    enc(d0, -4);
    check(si(RT(0, 0)) == 0 && slot_route(2, 0) == 1, "slot 1 down to none: route 1 freed, route 2 moves up");
    tap_enc(d0);
    tap_enc(d0);
    check(slot_route(2, 0) < 0 && si(RT(1, 0)) == 0, "a double tap on a destination: removed");
    for (int r = 0; r < 8; ++r) {
        syn_int_set(RT(r, 0), SYS_ENV1);
        syn_int_set(RT(r, 1), 1);
        synth_knob_set(RT(r, 2), sy_knob_of(RT(r, 2), 0.5));
    }
    enc(d0, 8);
    check(slot_route(2, 0) < 0, "all 8 routes in use: nothing made");
    synth_knob_set(RT(5, 2), sy_knob_of(RT(5, 2), 0.0));
    enc(d0, 4);
    check(slot_route(2, 0) == 5, "a route doing nothing (amount 0) is taken");
    inst("synth routes");
    check(g_inst[g_tw.inst].layout[4 * 5 + 1].id == SP_MOD6DST, "synth routes: one a row");

    printf("detents:\n");
    inst("synth osc");
    const int pitch = 48 + 1; /* bank 4: pitch */
    g_knob[SP_PITCH] = sy_knob_of(SP_PITCH, 0.0);
    struct ctl pc;
    int32_t det[MAXDET];
    const int nd = detents(ctl_of(pitch, &pc), det);
    check(nd == 1, "synth pitch (+-12 st): 0 (the octaves are its ends)");
    enc(pitch, 11);
    check(fabs(snat(SP_PITCH)) < 1e-3, "11 ticks: held at 0");
    enc(pitch, 300);
    check(fabs(snat(SP_PITCH) - 12) < 1e-3, "on up: stops at +12");
    enc(pitch, 5);
    check(fabs(snat(SP_PITCH) - 12) < 1e-3, "and holds there");
    inst("drums");
    struct ctl ic;
    const int nt = detents(ctl_of(9, &ic), det); /* interval */
    check(nt == 6 && det[0] == 8192, "stutter interval: note lengths at 120 bpm, 1/64 bar (31 ms) .. 1/12");
    g_bpm_milli = 60000;
    detents(ctl_of(9, &ic), det);
    check(det[0] == 16384, "at 60 bpm: twice as long");
    g_slot[MT_RATE] = 0;
    enc(2, 125);
    check(g_slot[MT_RATE] == 16384, "rate turned up from 0: stops at 0.5");
    enc(2, 130);
    check(g_slot[MT_RATE] == 32768, "on up: stops at 1");
    g_slot[MT_RATE] = 30000;
    tap_enc(2);
    tap_enc(2);
    check(g_slot[MT_RATE] == 32768, "a double tap on rate: 1");

    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails != 0;
}
