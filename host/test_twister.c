/* The Midi Fighter Twister's controls (fw/twister.c) on the PC, the encoders and switches fed as
 * it sends them: harmLead on the harmony page, the reverb in 16 bits with a stepped glide mode,
 * the cutter's stepped CCs as the ESP reads them, the LFO banks' destination slots (a route made,
 * found, moved, freed), the detents (several on a control, at the tempo), taps and double taps,
 * the lists stepped only as far as they go (scales, tunings, wavetables, the library's banks).
 * The synth is the real fw/synth_ctl.c; the voices, the reverb, the ESP and USB are stand-ins.
 *
 *   gcc -O2 -Wall -Ihost/test_stub -Iinclude -Ifw host/test_twister.c fw/ctl.c fw/synth_ctl.c fw/synth_filt_ctl.c \
 *       fw/scales.c -lm -o build/test_twister && build/test_twister
 */
#include "../fw/twister.c"

#include <math.h>

#include "../fw/scales.h"
#include "../esp/gen/gen.h"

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
static int g_ntab, g_nbanks, g_nsamples; /* the card's wavetables, the voice's banks and samples (0: none known) */
int synth_table_count(void) { return g_ntab; }
int e16b_bank_count(int voice) { return (void)voice, g_nbanks; }
int e16b_sample_count(int voice) { return (void)voice, g_nsamples; }
int synth_lfo_mode_states(int l) { /* as fw/synth_ctl.c sy_lfo_mode_states, from the shape's knob */
    const double x = sy_natural_of(SP_LFO1SHAPE + 7 * l, g_knob[SP_LFO1SHAPE + 7 * l]);
    return x >= SY_GEN_SHAPE - 0.5 ? gen_nmodes((int)(x + 0.5) - SY_GEN_SHAPE) : 3;
}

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
int esplink_cutter_cc_def(int cc) { return g_cc[cc] < 0 ? esplink_cutter_default(cc) : g_cc[cc]; }
int esplink_cutter_default(int cc) {
    return cc == 25 ? 4 : cc == 46 || cc == 62 ? 127 : cc == 49 || cc == 50 ? 64 : cc >= 31 && cc < 63 ? 0 : 64;
}
void esplink_forward_midi(uint8_t st, uint8_t d1, uint8_t d2) {
    (void)st;
    g_cc[d1] = d2;
    ++g_cut_sent;
}

/* the voices: continuous controls as plain positions; the interval's curve 0 .. 0.25 s linear,
   the rate's 0 .. 1 .. 3 (two lines) */
static int32_t g_slot[MT_NUM], g_cut_on[3];
int mapping_slot_states(int t) {
    return t == MT_BANK || t == MT_BUFNUM ? 128 : t == MT_ALGO || t == MT_TEMPOLOCK || t == MT_CUTTER ? 2 : 0;
}
int32_t mapping_slot_detent(int t) { return (void)t, -1; }
int32_t mapping_slot_get(int s, int t) { return t == MT_CUTTER ? g_cut_on[s] : g_slot[t]; }
void mapping_slot_set(int s, int t, int32_t x) {
    if (t == MT_CUTTER)
        g_cut_on[s] = x;
    else
        g_slot[t] = x;
}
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
static int si(int p) { return ctl_syn_int(p); }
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
    check(ctl_cut_reads(30, g_cc[30]) == 1, "preset: 4 ticks, the next preset (as the ESP reads it)");
    enc(14, 40);
    check(ctl_cut_reads(30, g_cc[30]) == 6 && g_cc[30] == ctl_cut_value(30, 6), "and on to the last, 7 presets");
    g_cc[26] = 64;
    const int ph = ctl_cut_reads(26, 64);
    enc(10, 4);
    check(ctl_cut_reads(26, g_cc[26]) == ph + 1, "phrases per section: one more in 4 ticks");
    g_cc[28] = 0;
    tap_enc(12);
    check(g_cc[28] >= 64, "samples switch: a tap flips it");
    g_cc[16] = 64;
    enc(0, 3);
    check(g_cc[16] == 67, "energy: one a tick (128 steps)");
    printf("cutter, bank 2 (rhythm):\n");
    g_cc[31] = -1; /* nothing sent yet: the ESP plays complexity 0 */
    enc(16, 4);
    check(ctl_cut_reads(31, g_cc[31]) == 1, "complexity: from the ESP's rest (off), 4 ticks = one principle");
    g_cc[33] = 0;
    enc(18, 8);
    check(ctl_cut_reads(33, g_cc[33]) == 2 && g_cc[33] == ctl_cut_value(33, 2), "cycle: 8 ticks from free = the prime 5");
    g_cc[34] = 90;
    wait_ms(1000);
    tap_enc(19);
    tap_enc(19);
    check(g_cc[34] == 0, "mirror: a double tap = at rest (0)");
    g_cc[46] = -1; /* nothing sent yet: the ESP's page is on */
    wait_ms(1000);
    tap_enc(31);
    check(g_cc[46] >= 0 && g_cc[46] < 64, "rhythm page switch (bottom right): a tap turns it off");
    wait_ms(1000);
    tap_enc(31);
    check(g_cc[46] >= 64, "and a tap on again");
    wait_ms(1000);
    tap_enc(28);
    check(g_cut_on[1] == 1 && g_cut_on[2] == 0 && g_cut_on[0] == 0, "melody 1's cutter (bank 2, bottom row): a tap hands it over");
    wait_ms(1000);
    tap_enc(29);
    check(g_cut_on[2] == 1 && g_cut_on[1] == 1, "melody 2's next to it");
    wait_ms(1000);
    tap_enc(28);
    check(g_cut_on[1] == 0 && g_cut_on[2] == 1, "a tap gives melody 1 back to MIDI, melody 2 stays");
    printf("cutter, bank 3 (time):\n");
    g_cc[49] = -1; /* nothing sent yet: the ESP keeps 8 phrases (CC 64) */
    enc(34, 4);
    check(ctl_cut_reads(49, g_cc[49]) == 8 && g_cc[49] == ctl_cut_value(49, 8), "memory: from the ESP's 8 phrases, 4 ticks = 9");
    g_cc[48] = 0;
    enc(33, 8);
    check(ctl_cut_reads(48, g_cc[48]) == 2, "haunt distance: 8 ticks from 1 phrase back = 3");
    g_cc[50] = 100;
    wait_ms(1000);
    tap_enc(35);
    tap_enc(35);
    check(g_cc[50] == 64, "forecast: a double tap = the centre (64, leaves it alone)");
    g_cc[47] = 90;
    wait_ms(1000);
    tap_enc(32);
    tap_enc(32);
    check(g_cc[47] == 0, "haunt: a double tap = at rest (0)");
    g_cc[58] = 10;
    enc(43, 3);
    check(g_cc[58] == 13, "departed agent: one a tick (128 steps)");
    g_cc[62] = 0;
    wait_ms(1000);
    tap_enc(47);
    wait_ms(1000);
    check(g_cc[62] >= 64, "time page switch (bottom right): a tap turns it on");
    tap_enc(47);
    tap_enc(47);
    check(g_cc[62] >= 64, "a double tap: on (its default)");
    int all = 1;
    const int stepped[] = {25, 26, 27, 28, 30, 31, 32, 33, 46, 48, 49, 62};
    for (unsigned i = 0; i < sizeof(stepped) / sizeof(stepped[0]); ++i)
        for (int st = 0; st < ctl_cut_states(stepped[i]); ++st)
            all &= ctl_cut_reads(stepped[i], ctl_cut_value(stepped[i], st)) == st;
    check(all, "every state's CC value reads back as it (the rhythm and time pages' too)");

    printf("synth mod (bank n = LFO n, its destination slots):\n");
    inst("synth mod");
    for (int r = 0; r < 8; ++r)
        ctl_clear_route(r);
    const int d0 = 16 + 8, a0 = 16 + 9, d1 = 16 + 10; /* bank 2: LFO 2's first two slots */
    struct ctl tmp;
    check(ctl_of(a0, &tmp) == 0, "an empty slot's amount is dark");
    enc(d0, 4);
    int r0 = ctl_slot_route(2, 0);
    check(r0 == 0 && si(RT(0, 0)) == SYS_LFO2 && si(RT(0, 1)) == 2, "4 ticks on an empty destination: route 1, LFO 2 -> dest 2");
    check(ctl_of(a0, &tmp) && tmp.id == RT(0, 2), "its amount is route 1's");
    enc(a0, 12 + 20);
    check(snat(RT(0, 2)) > 0.01, "the amount turns (past the 0 detent)");
    enc(d1, 6);
    check(ctl_slot_route(2, 1) == 1 && si(RT(1, 1)) == 3, "the next slot: route 2, dest 3");
    enc(d0, -4);
    check(si(RT(0, 0)) == 0 && ctl_slot_route(2, 0) == 1, "slot 1 down to none: route 1 freed, route 2 moves up");
    tap_enc(d0);
    tap_enc(d0);
    check(ctl_slot_route(2, 0) < 0 && si(RT(1, 0)) == 0, "a double tap on a destination: removed");
    for (int r = 0; r < 8; ++r) {
        ctl_syn_int_set(RT(r, 0), SYS_ENV1);
        ctl_syn_int_set(RT(r, 1), 1);
        synth_knob_set(RT(r, 2), sy_knob_of(RT(r, 2), 0.5));
    }
    enc(d0, 8);
    check(ctl_slot_route(2, 0) < 0, "all 8 routes in use: nothing made");
    synth_knob_set(RT(5, 2), sy_knob_of(RT(5, 2), 0.0));
    enc(d0, 4);
    check(ctl_slot_route(2, 0) == 5, "a route doing nothing (amount 0) is taken");
    {   /* LFO 1's mode (bank 1, encoder 3): its choices follow its shape */
        inst("synth mod");
        const int mode = 3;
        struct ctl mc;
        g_knob[SP_LFO1SHAPE] = sy_knob_of(SP_LFO1SHAPE, 1.0);
        ctl_syn_int_set(SP_LFO1MODE, 0);
        enc(mode, 4 * 20);
        check(si(SP_LFO1MODE) == 2 && ring_of(ctl_of(mode, &mc)) == 127, "a triangle: three modes, turned up stops at free");
        g_knob[SP_LFO1SHAPE] = sy_knob_of(SP_LFO1SHAPE, SY_GEN_SHAPE + GEN_MARKOV);
        check(ctl_states(ctl_of(mode, &mc)) == 15, "a markov: its 15 modes");
        enc(mode, 4 * 20);
        check(si(SP_LFO1MODE) == 14, "turned up: the last (16 states)");
        g_knob[SP_LFO1SHAPE] = sy_knob_of(SP_LFO1SHAPE, 4.0);
        check(ctl_get(ctl_of(mode, &mc)) == 2 && si(SP_LFO1MODE) == 14, "a square again: reads free, the markov's mode kept");
        enc(mode, -4);
        check(si(SP_LFO1MODE) == 1, "turned down from there: one cycle");
        ctl_syn_int_set(SP_LFO1MODE, 0);
        g_knob[SP_LFO1SHAPE] = sy_default_knob(SP_LFO1SHAPE);
    }
    inst("synth routes");
    check(g_inst[g_tw.inst].layout[4 * 5 + 1].id == SP_MOD6DST, "synth routes: one a row");

    printf("detents:\n");
    inst("synth osc");
    const int pitch = 48 + 1; /* bank 4: pitch */
    g_knob[SP_PITCH] = sy_knob_of(SP_PITCH, 0.0);
    struct ctl pc;
    int32_t det[CTL_MAXDET];
    const int nd = ctl_detents(ctl_of(pitch, &pc), det);
    check(nd == 1, "synth pitch (+-12 st): 0 (the octaves are its ends)");
    enc(pitch, 11);
    check(fabs(snat(SP_PITCH)) < 1e-3, "11 ticks: held at 0");
    enc(pitch, 300);
    check(fabs(snat(SP_PITCH) - 12) < 1e-3, "on up: stops at +12");
    enc(pitch, 5);
    check(fabs(snat(SP_PITCH) - 12) < 1e-3, "and holds there");
    inst("drums");
    struct ctl ic;
    const int nt = ctl_detents(ctl_of(9, &ic), det); /* interval */
    check(nt == 6 && det[0] == 8192, "stutter interval: note lengths at 120 bpm, 1/64 bar (31 ms) .. 1/12");
    g_bpm_milli = 60000;
    ctl_detents(ctl_of(9, &ic), det);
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

    printf("lists as far as they go (fw/ctl.c ctl_steps):\n");
    inst("harmony");
    struct ctl lc;
    ctl_syn_int_set(SP_TUNING, 0);
    enc(13, 2 * 200);
    check(si(SP_TUNING) == tunings_count() - 1 && g_e[13].ring == 127,
          "tuning turned up: stops at the last of the tunings, the ring full");
    enc(13, -2);
    check(si(SP_TUNING) == tunings_count() - 2, "2 ticks back: the one before (not 128 states' worth)");
    ctl_syn_int_set(SP_SCALE, 0);
    enc(12, 2 * 200);
    check(si(SP_SCALE) == scales_count() - 1 && g_e[12].ring == 127, "scale: stops at the last scale, the ring full");
    ctl_syn_int_set(SP_SCALE, 0);
    ctl_syn_int_set(SP_TUNING, 0);
    inst("synth osc");
    check(ctl_steps(ctl_of(1, &lc)) == 128 && ctl_steps(ctl_of(2, &lc)) == 16, "no wavetables known: tables 128, banks 16");
    g_ntab = 300; /* banks of 128, 128 and 44 */
    ctl_syn_int_set(SP_A_BANK, 0);
    enc(2, 4 * 20);
    check(si(SP_A_BANK) == 2 && g_e[2].ring == 127, "300 tables: the bank stops at the third, the ring full");
    check(ctl_steps(ctl_of(1, &lc)) == 44, "the third bank's tables: 44");
    ctl_syn_int_set(SP_A_TABLE, 0);
    enc(1, 2 * 100);
    check(si(SP_A_TABLE) == 43 && g_e[1].ring == 127, "the table: stops at its last, the ring full");
    enc(2, -4);
    check(ctl_steps(ctl_of(1, &lc)) == 128, "the bank before: 128 tables");
    g_ntab = 0;
    ctl_syn_int_set(SP_A_BANK, 0);
    ctl_syn_int_set(SP_A_TABLE, 0);
    inst("drums");
    g_nbanks = 5, g_nsamples = 12;
    g_slot[MT_BANK] = g_slot[MT_BUFNUM] = 0;
    enc(1, 4 * 20);
    check(g_slot[MT_BANK] == 4 && g_e[1].ring == 127, "5 banks: the bank stops at the fifth, its ring full (sections)");
    enc(0, 4 * 20);
    check(g_slot[MT_BUFNUM] == 11 && g_e[0].ring == 127, "12 samples: stops at the twelfth, the ring full");
    g_slot[MT_BUFNUM] = 40; /* the library changed under it */
    check(ring_of(ctl_of(0, &lc)) == 127, "a sample past the library's last: the ring full, not past it");
    g_nbanks = 2;
    tap_enc(1);
    wait_ms(1000);
    check(g_slot[MT_BANK] == 4, "a tap on a library of 2 banks: not a switch");
    g_nbanks = g_nsamples = 0;
    check(ctl_steps(ctl_of(1, &lc)) == 128, "the card says none: 128 banks");

    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails != 0;
}
