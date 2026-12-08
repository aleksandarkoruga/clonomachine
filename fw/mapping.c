/* Event -> slot mapping: Monomachine-style table plus the
 * RAW_PARAM namespace (/slot/<n>/<param>). MIDI channels are SC's 0-based numbers. */
#include "mapping.h"

#include "esplink.h"
#include "leds.h"
#include "reverb.h"
#include "sysroute.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "engine.h"
#include "samples.h"
#include "slot.h"
#include "midimap.h"
#include "synth.h"
#include "../include/synth_params.h"

/* ---- boot-time LUTs (soft-float only here) ---------------------------------------- */
#include "dmath.h"
static double bilin(double v, double inC, double inMin, double inMax, double outC, double outMin, double outMax) {
    if (v <= inC)
        return outMin + (v - inMin) * (outC - outMin) / (inC - inMin);
    return outC + (v - inC) * (outMax - outC) / (inMax - inC);
}
static double linexp(double v, double lo, double hi) { return lo * d_exp(d_log(hi / lo) * v / 127.0); }
static int32_t q16(double v) { return (int32_t)(v * 65536.0 + (v >= 0 ? 0.5 : -0.5)); }

static int32_t lut_rate[128], lut_pitch[128], lut_grain[128], lut_overlap[128], lut_randpitch[128];
static int32_t lut_interval[129]; /* bend: lincurve(0..1 -> 1e-6..0.25 s, curve 5), 128 steps */
static int32_t lut_rate_bi[128], lut_amp[128], lut_graindur_at[128], lut_gate[128]; /* Machinedrum pages */
static int32_t lut_vol[128]; /* 0 .. 1 at 63 linear, then equal dB steps to 4 (+12 dB) at 127 */
static int32_t lut_ar[128];  /* attack / release, s: 10 (v / 127)^3 (the synth envelopes' curve), 1 ms at least */

void mapping_init(void) {
    for (int v = 0; v < 128; ++v) {
        double r = bilin(v, 63, 0, 127, 1, 0, 4);
        lut_rate[v] = q16(r < 0 ? 0 : r > 4 ? 4 : r);
        lut_pitch[v] = q16(bilin(v, 63, 0, 127, 1, 0.1, 4));
        lut_grain[v] = q16(linexp(v, 0.001, 1.0));
        lut_overlap[v] = q16(linexp(v, 0.25, 16.0));
        lut_randpitch[v] = q16(bilin(v, 63, 0, 127, 0, -2, 2));
        lut_rate_bi[v] = q16(bilin(v, 63, 0, 127, 1, -2, 2));
        lut_amp[v] = q16(bilin(v, 63, 0, 127, 1, 0, 2));
        lut_vol[v] = q16(v <= 63 ? v / 63.0 : d_exp(d_log(4.0) * (v - 63) / 64.0));
        lut_gate[v] = q16(linexp(v, 1.0 / 32, 16.0)); /* bars: 1/32 .. 16, exponential */
        {
            const double u = v / 127.0, t = 10.0 * u * u * u;
            lut_ar[v] = q16(t < 0.001 ? 0.001 : t);
        }
        lut_graindur_at[v] = q16(linexp(v, 0.005, 0.5));
    }
    const double grow = d_exp(5.0), a = (0.25 - 1e-6) / (1.0 - grow), b = 1e-6 + a;
    for (int i = 0; i <= 128; ++i)
        lut_interval[i] = q16(b - a * d_exp(5.0 * i / 128.0));
}

/* ---- helpers ------------------------------------------------------------------------ */
static int chan_to_slot(int chan) {
    if (chan == 9)
        return 0;
    if (chan >= 10 && chan < 9 + NUM_SLOTS) /* 10: slot 1, 11: slot 2 */
        return chan - 9;
    return -1;
}

static void set_speed(int s, int p, int32_t v); /* a voice's rate / pitch as the player sets it */
static void cc(int s, int c, int v) {
    struct slot* sl = &g_slots[s];
    switch (c) {
    case 1: slot_select(s, v); break;                                            /* bufNum */
    case 2: set_speed(s, P_RATE, lut_rate[v]); break;
    case 7: set_speed(s, P_PITCH, lut_pitch[v]); break;
    case 10: sl->env_abs = 0; sl->env_bars_q16 = (v + 1) * 2048; slot_apply_tempo(s); break; /* (cc+1)/32 bar */
    case 12: sl->graindur_q16 = lut_grain[v]; slot_apply_grain(s); break;
    case 13: sl->overlap_q16 = lut_overlap[v]; slot_apply_grain(s); break;
    case 14: sl->prob_q16 = (v * 65536) / 127; slot_apply_grain(s); break;
    case 15: sl->separation_q16 = (v * 65536) / 127; slot_apply_grain(s); break;
    case 16: sl->randpos_q16 = (v * 65536) / 127; slot_apply_grain(s); break;
    case 17: sl->randompitch_q16 = lut_randpitch[v]; slot_apply_grain(s); break;
    case 18: sl->amp_q16 = (v * 65536) / 127; slot_apply_output(s); break;
    case 20: sl->tempo_lock = v >= 64; slot_apply_tempo(s); break;             /* proposal */
    case 21: slot_set_bg_advance(s, v >= 64); break;                            /* proposal */
    case 22: sl->algo = v >= 64 ? 1 : 0; slot_apply_algo(s); break;            /* proposal */
    case 23: sl->note_mode = v / 43; break;                                     /* proposal: 0/1/2 */
    default: break;
    }
}

static int32_t interval_from_bend(int32_t v14) {
    /* SC: val/16256 clipped to 0..1 by lincurve */
    int64_t x = ((int64_t)v14 << 16) / 16256; /* Q16 */
    if (x < 0) x = 0;
    if (x > 65536) x = 65536;
    const int i = (int)(x >> 9), f = (int)(x & 511);
    if (i >= 128)
        return lut_interval[128];
    return lut_interval[i] + (int32_t)(((int64_t)(lut_interval[i + 1] - lut_interval[i]) * f) >> 9);
}

static void set_interval(int s, int32_t v) {
    g_slots[s].interval_q16 = v;
    const uint32_t n = (uint32_t)(((uint64_t)(v > 0 ? v : 0) * eng_fs_q16()) >> 32);
    eng_slot_write(s, SMP_R_INTERVAL, n < 1 ? 1 : n > 12000 ? 12000 : n);
}

static void raw_param(int s, int p, int32_t v) {
    struct slot* sl = &g_slots[s];
    switch (p) {
    case P_TRIG: slot_trig(s); break;
    case P_BUFNUM: slot_select(s, v); break;
    case P_BANK: slot_select_bank(s, v); break;
    case P_POS: slot_set_pos(s, v); break;
    case P_RATE: sl->rate_q16 = v; slot_apply_tempo(s); break;
    case P_PITCH: sl->pitch_q16 = v; slot_apply_tempo(s); break;
    case P_GRAINDUR: sl->graindur_q16 = v; slot_apply_grain(s); break;
    case P_OVERLAP: sl->overlap_q16 = v; slot_apply_grain(s); break;
    case P_PROB: sl->prob_q16 = v; slot_apply_grain(s); break;
    case P_SEPARATION: sl->separation_q16 = v; slot_apply_grain(s); break;
    case P_RANDPOS: sl->randpos_q16 = v; slot_apply_grain(s); break;
    case P_RANDOMPITCH: sl->randompitch_q16 = v; slot_apply_grain(s); break;
    case P_TEMPOLOCK: sl->tempo_lock = !!v; slot_apply_tempo(s); break;
    case P_BGADVANCE: slot_set_bg_advance(s, v); break;
    case P_MAXGRAINS: sl->max_grains = v; slot_apply_grain(s); break;
    case P_SEED: sl->seed = (uint32_t)v; eng_slot_write(s, SMP_R_SEED, (uint32_t)v); break;
    case P_ENVDUR: sl->env_abs = 1; sl->env_sec_q16 = v; slot_apply_tempo(s); break;
    case P_ENVBARS: sl->env_abs = 0; sl->env_bars_q16 = v; slot_apply_tempo(s); break;
    case P_ENVHOLD: sl->env_hold = !!v; slot_apply_flags(s); break;
    case P_GATEOFF: eng_slot_write(s, SMP_R_STROBE, SMP_STROBE_GATE_OFF); break;
    case P_REPEATS: sl->repeats = v; eng_slot_write(s, SMP_R_REPEATS, (uint32_t)(v < 0 ? 0 : v > 126 ? 126 : v)); break;
    case P_INTERVAL: set_interval(s, v); break;
    case P_AMP: sl->amp_q16 = v; slot_apply_output(s); break;
    case P_ALGOAMP: sl->algo_q16 = v; slot_apply_output(s); break;
    case P_ALGO: sl->algo = v < 0 ? 0 : v > 1 ? 1 : v; slot_apply_algo(s); break;
    case P_PVTRANSIENT: sl->pv_transient = !!v; slot_apply_algo(s); break;
    case P_NOTEMODE: sl->note_mode = v < 0 ? 0 : v > 2 ? 2 : v; break;
    case P_KILL: eng_slot_write(s, SMP_R_STROBE, SMP_STROBE_KILL); break;
    case P_ENABLE: sl->enabled = !!v; slot_apply_flags(s); break;
    case P_OUT: sl->out = v < 0 ? 0 : v > 2 ? 2 : v; slot_apply_output(s); break;
    case P_FXSEND: sl->fxsend_q16 = v; slot_apply_output(s); break;
    case P_ATTACK: sl->attack_q16 = v; slot_apply_output(s); break;
    case P_RELEASE: sl->release_q16 = v; slot_apply_output(s); break;
    case P_PAULSTRETCH: sl->paul = v < 0 ? 0 : v > 2 ? 2 : v; slot_apply_algo(s); break;
    default: break;
    }
}

int g_cutter_on[NUM_SLOTS];
/* each voice's rate and pitch as the player set them, whoever set them (its MIDI page, the
   Monomachine table, the Twister or E16, OSC, the console): a cutter's speeds on its voice are
   factors on these (its 1 is the voice's own setting), so a voice detuned or slowed stays so when
   the cutter takes it */
static int32_t g_base_rate[NUM_SLOTS] = {[0 ... NUM_SLOTS - 1] = 65536}, g_base_pitch[NUM_SLOTS] = {[0 ... NUM_SLOTS - 1] = 65536};
static int32_t g_cut_rate[NUM_SLOTS] = {[0 ... NUM_SLOTS - 1] = 65536}, /* each cutter's last factors */
    g_cut_pitch[NUM_SLOTS] = {[0 ... NUM_SLOTS - 1] = 65536};
static int32_t mulq(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b + 32768) >> 16); }
static void set_speed(int s, int p, int32_t v) { /* p: P_RATE or P_PITCH, as set */
    if (p == P_RATE)
        g_base_rate[s] = v;
    else
        g_base_pitch[s] = v;
    if (g_cutter_on[s])
        v = mulq(v, p == P_RATE ? g_cut_rate[s] : g_cut_pitch[s]);
    raw_param(s, p, v);
}

static struct midimap g_mm;

void mapping_event(const struct smp_event* e) {
    if (e->type == EV_SYN_NOTE || e->type == EV_SYN_PARAM || e->type == EV_SYN_HOFS || e->type == EV_GEN) { /* the harmony generator, OSC, the generator LFOs */
        synth_event(e);
        return;
    }
    if (g_mm.synth.chan != 0xFF && e->chan == g_mm.synth.chan && e->type <= EV_BEND) { /* the synth's channel */
        static const uint8_t st[] = {0x90, 0x80, 0xB0, 0xC0, 0xE0};
        if (e->type == EV_BEND)
            synth_midi(&g_mm.synth, (uint8_t)(0xE0 | e->chan), (uint8_t)(e->value & 127), (uint8_t)((e->value >> 7) & 127));
        else
            synth_midi(&g_mm.synth, (uint8_t)(st[e->type] | e->chan), e->a, e->b);
        return;
    }
    const int s = chan_to_slot(e->chan);
    switch (e->type) {
    case EV_NOTE_ON:
        if (s >= 0) {
            if (e->b == 0)
                slot_note_off(s);   /* running-status note-off */
            else
                slot_note_on(s, e->a, e->b - 1); /* velocity - 1 = stutter repeats */
        }
        break;
    case EV_NOTE_OFF:
        if (s >= 0)
            slot_note_off(s);
        break;
    case EV_CC:
        if (s >= 0)
            cc(s, e->a, e->b & 127);
        else if (e->chan == 14 && e->a == 1) { /* algoAmp = round(val/128) */
            g_slots[0].algo_q16 = (e->b >= 64) ? 65536 : 0;
            slot_apply_output(0);
        }
        break;
    case EV_PC:
        if (s >= 0)
            slot_select_bank(s, e->a & 127); /* program change = bank */
        break;
    case EV_BEND:
        if (s >= 0) {
            set_interval(s, interval_from_bend(e->value));
        }
        break;
    case EV_BPM:
        set_global_bpm((uint32_t)e->value);
        break;
    case EV_START: /* the beat counter restarts, bgAdvance's time counts from here */
        leds_transport(1);
        esplink_transport(1);
        eng_write(SMP_ADDR(SMP_GLOBAL_SLOT, SMP_G_BEAT_CTRL), 1);
        slots_transport_start();
        break;
    case EV_STOP: /* transport stop: every voice's gate closes (1 ms ramp) */
        leds_transport(0);
        esplink_transport(0);
        for (int i = 0; i < NUM_SLOTS; ++i)
            eng_slot_write(i, SMP_R_STROBE, SMP_STROBE_GATE_OFF);
        break;
    case EV_CLOCK: /* MIDI clock arrives through mapping_midi() (tempo follow) */
        break;
    case EV_RAW_PARAM:
        if (e->a < NUM_SLOTS && (e->b == P_RATE || e->b == P_PITCH))
            set_speed(e->a, e->b, e->value); /* OSC, the console: the player's */
        else if (e->a < NUM_SLOTS)
            raw_param(e->a, e->b, e->value);
        break;
    case EV_LOAD_BUF:
        if (e->a < NUM_SLOTS)
            slot_select(e->a, e->b); /* index inside the slot's bank */
        break;
    default:
        break;
    }
}

/* the cutters' events (fw/esplink.c): their rate and pitch on their voice are factors on the player's */
void mapping_cutter_event(const struct smp_event* e) {
    const int s = e->a;
    if (e->type == EV_RAW_PARAM && s < NUM_SLOTS && (e->b == P_RATE || e->b == P_PITCH)) {
        if (e->b == P_RATE)
            g_cut_rate[s] = e->value;
        else
            g_cut_pitch[s] = e->value;
        raw_param(s, e->b, mulq(e->value, e->b == P_RATE ? g_base_rate[s] : g_base_pitch[s]));
        return;
    }
    mapping_event(e);
}

/* ---- USB MIDI pages: /midimap.json on the SD card (fw/midimap.h) -------------------------
 * A page = one MIDI channel driving one voice: consecutive CCs from the page's first one
 * drive its knobs, mod wheel / aftertouch / pitch bend their targets, notes trigger (16ths of
 * the loop / transients; the velocity drives the page's "velocity" control, the volume by
 * default), a note-off ends the gate (only for
 * the note that plays). Other channels go through the Monomachine table of mapping_event. */
static struct {
    int32_t lut_rate[128];
    int last_note;
    int8_t last[MT_NUM]; /* last value per control, -1: never moved (cutter handover) */
} g_pg[MM_MAX_PAGES];
int g_clock_follow = 1;
static uint32_t g_midi_count;
/* what a cutter sets per hit while it plays its voice; volume (velocity) and gate stay MIDI's, rate
   and pitch the player's (the cutter's speeds are factors on them: set_speed) */
static const uint8_t g_cutter_owns[MT_NUM] = {[MT_BUFNUM] = 1, [MT_INTERVAL] = 1, [MT_AMP] = 1};

/* what a cutter changes on its voice besides the speeds (those are factors: set_speed): the
   voice's own values as the cutter took it, put back exactly when it returns to MIDI; a control the
   player moved meanwhile comes back at its new value instead */
static const uint8_t k_kept_t[] = {MT_BUFNUM, MT_INTERVAL, MT_AMP, MT_ENVHOLD, MT_BGADVANCE, MT_REPEATS};
static const uint8_t k_kept_p[] = {P_BUFNUM, P_INTERVAL, P_AMP, P_ENVHOLD, P_BGADVANCE, P_REPEATS};
#define NKEPT ((int)sizeof(k_kept_t))
static int32_t g_kept[NUM_SLOTS][NKEPT];
static uint8_t g_moved[NUM_SLOTS][MT_NUM]; /* moved by the player while the voice's cutter plays */
static int32_t kept_now(int s, int k) {
    const struct slot* sl = &g_slots[s];
    switch (k_kept_p[k]) {
    case P_BUFNUM: return sl->want_buf;
    case P_INTERVAL: return sl->interval_q16;
    case P_AMP: return sl->amp_q16;
    case P_ENVHOLD: return sl->env_hold;
    case P_BGADVANCE: return sl->bg_advance;
    default: return sl->repeats;
    }
}

static void pages_prepare(void) {
    for (int i = 0; i < g_mm.npages; ++i) {
        const double lo = g_mm.page[i].rate_lo / 65536.0, hi = g_mm.page[i].rate_hi / 65536.0;
        for (int v = 0; v < 128; ++v)
            g_pg[i].lut_rate[v] = q16(bilin(v, 63, 0, 127, 1, lo, hi));
        g_pg[i].last_note = -1;
        for (int t = 0; t < MT_NUM; ++t)
            g_pg[i].last[t] = -1;
    }
    g_clock_follow = g_mm.clock_follow;
}

#define MM_TEXT 8192 /* the JSON file at most */

void mapping_midimap_load(void) {
    static char buf[MM_TEXT];
    char err[96];
    const int n = samples_read_file("/midimap.json", buf, sizeof(buf));
    if (n < 0) {
        midimap_defaults(&g_mm);
        const int len = midimap_write(&g_mm, buf, sizeof(buf));
        printf("MIDI: /midimap.json %s\n",
               samples_write_file("/midimap.json", buf, len) == 0 ? "written with the defaults (edit it on a PC)"
                                                                   : "not on the card: defaults");
    } else if (midimap_parse(&g_mm, buf, n, err, sizeof(err)) != 0)
        printf("MIDI: /midimap.json: %s -- using the defaults\n", err);
    else
        printf("MIDI: /midimap.json: %d pages\n", g_mm.npages);
    pages_prepare();
}

/* console "midimap defaults": the current file goes to /midimap.json.bak, the defaults replace it */
void mapping_midimap_defaults(void) {
    static char buf[MM_TEXT];
    const int n = samples_read_file("/midimap.json", buf, sizeof(buf));
    if (n > 0 && samples_write_file("/midimap.json.bak", buf, n) != 0) {
        printf("MIDI: could not save /midimap.json.bak, nothing changed\n");
        return;
    }
    midimap_defaults(&g_mm);
    const int len = midimap_write(&g_mm, buf, sizeof(buf));
    printf("MIDI: /midimap.json %s\n", samples_write_file("/midimap.json", buf, len) == 0
                                           ? "now the defaults (the old one is /midimap.json.bak)"
                                           : "could not be written (defaults in use until reboot)");
    pages_prepare();
}

void mapping_midimap_print(void) {
    static char buf[MM_TEXT];
    midimap_write(&g_mm, buf, sizeof(buf));
    fputs(buf, stdout);
}

/* ---- the MIDI map from / to the PC (host/midimap_web.py) over the console --------------------
 * "midimap json" / "midimap names": the active map / the control names between marker lines.
 * "mmput begin", "mmput <hex>" (each answered "MMPUT <bytes so far>": upper case, unlike the
 * echo), "mmput end <fnv1a32>":
 * a new /midimap.json; saved (the old one as .bak) and used only if it arrived whole and parses. */
void mapping_midimap_json(void) {
    printf("<<<MIDIMAP\n");
    mapping_midimap_print();
    printf(">>>MIDIMAP\n");
}

void mapping_midimap_names(void) {
    printf("<<<NAMES\n{\"controls\": [");
    for (int t = 0; t < MT_NUM; ++t)
        printf("%s\"%s\"", t ? ", " : "", mm_target_names[t]);
    printf("],\n \"reverb\": [");
    for (int t = 0; t < RK_NUM; ++t)
        printf("%s\"%s\"", t ? ", " : "", rk_names[t]);
    printf("],\n \"synth\": [\"none\", \"bend\"");
    for (int t = 0; t < SP_NUM; ++t)
        printf(", \"%s\"", mm_syn_name(t));
    printf("]}\n>>>NAMES\n");
}

static char g_put[MM_TEXT];
static int g_put_len, g_put_bad;

static int hexval(char c) {
    return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

void mapping_midimap_put(const char* arg, const char* arg2) {
    if (!strcmp(arg, "begin")) {
        g_put_len = 0;
        g_put_bad = 0;
        printf("MMPUT 0\n");
        return;
    }
    if (strcmp(arg, "end")) { /* a chunk */
        for (; arg[0] && arg[1]; arg += 2) {
            const int hi = hexval(arg[0]), lo = hexval(arg[1]);
            if (hi < 0 || lo < 0 || g_put_len >= (int)sizeof(g_put)) {
                g_put_bad = 1;
                break;
            }
            g_put[g_put_len++] = (char)(hi << 4 | lo);
        }
        printf("MMPUT %d\n", g_put_len);
        return;
    }
    uint32_t h = 2166136261u; /* FNV-1a */
    for (int i = 0; i < g_put_len; ++i)
        h = (h ^ (uint8_t)g_put[i]) * 16777619u;
    if (g_put_bad || !arg2 || strtoul(arg2, NULL, 16) != h) {
        printf("MMPUT ERROR the transfer was damaged, nothing changed\n");
        return;
    }
    static struct midimap t;
    char err[96];
    if (midimap_parse(&t, g_put, g_put_len, err, sizeof(err)) != 0) {
        printf("MMPUT ERROR %s, nothing changed\n", err);
        return;
    }
    static char old[MM_TEXT];
    const int n = samples_read_file("/midimap.json", old, sizeof(old));
    if (n > 0)
        samples_write_file("/midimap.json.bak", old, n);
    if (samples_write_file("/midimap.json", g_put, g_put_len) != 0) {
        printf("MMPUT ERROR could not write /midimap.json, nothing changed\n");
        return;
    }
    g_mm = t;
    pages_prepare();
    printf("MMPUT OK %d pages (the old file is /midimap.json.bak)\n", g_mm.npages);
}

static void set_cutter(int s, int on);

/* one control of page pi to value v (0..127) */
static void apply(int pi, int t, int v) {
    const int s = g_mm.page[pi].voice;
    if (t <= MT_NONE || t >= MT_NUM || s >= NUM_SLOTS)
        return;
    g_pg[pi].last[t] = (int8_t)v;
    if (g_cutter_on[s])
        g_moved[s][t] = 1; /* back to MIDI, the voice takes this rather than what it had */
    if (t == MT_BUFNUM)
        esplink_base_buf(s, v); /* the voice's cutter plays from the sample this knob picks */
    if (t == MT_CUTTER) {
        set_cutter(s, v < 64);
        return;
    }
    if (g_cutter_on[s] && g_cutter_owns[t])
        return;
    switch (t) {
    case MT_BUFNUM: raw_param(s, P_BUFNUM, v); break;
    case MT_BANK: raw_param(s, P_BANK, v); break;
    case MT_RATE: set_speed(s, P_RATE, g_pg[pi].lut_rate[v]); break;
    case MT_PITCH: set_speed(s, P_PITCH, lut_pitch[v]); break;
    case MT_GATE: raw_param(s, P_ENVBARS, lut_gate[v]); break;                    /* 1/32 .. 16 bars */
    case MT_INTERVAL: raw_param(s, P_INTERVAL, interval_from_bend(v * 128)); break; /* v/127 of the curve */
    case MT_AMP: raw_param(s, P_AMP, lut_amp[v]); break;
    case MT_OVERLAP: raw_param(s, P_OVERLAP, lut_overlap[v]); break;
    case MT_RANDPOS: raw_param(s, P_RANDPOS, (int32_t)(((int64_t)v * v * 65536 + 8064) / 16129)); break;
    case MT_RANDOMPITCH: raw_param(s, P_RANDOMPITCH, lut_randpitch[v]); break;
    case MT_PROB: raw_param(s, P_PROB, (v * 65536 + 63) / 127); break;
    case MT_SEPARATION: raw_param(s, P_SEPARATION, (v * 65536 + 63) / 127); break;
    case MT_MAXGRAINS: raw_param(s, P_MAXGRAINS, (v * 31 + 63) / 127 + 1); break;
    case MT_TEMPOLOCK: raw_param(s, P_TEMPOLOCK, v >= 64); break;
    case MT_BGADVANCE: raw_param(s, P_BGADVANCE, v >= 64); break;
    case MT_ENVHOLD: raw_param(s, P_ENVHOLD, v >= 64); break;
    case MT_PVTRANSIENT: raw_param(s, P_PVTRANSIENT, v >= 64); break;
    case MT_ALGO: raw_param(s, P_ALGO, v >= 64); break;
    case MT_GRAINDUR: raw_param(s, P_GRAINDUR, lut_graindur_at[v]); break;
    case MT_NOTEMODE: raw_param(s, P_NOTEMODE, v * 3 / 128); break;
    case MT_OUT: raw_param(s, P_OUT, v * 3 / 128); break;
    case MT_PAULSTRETCH: raw_param(s, P_PAULSTRETCH, v * 3 / 128); break;
    case MT_REPEATS: raw_param(s, P_REPEATS, v > 126 ? 126 : v); break;
    case MT_FXSEND: raw_param(s, P_FXSEND, v * 65536 / 127); break; /* 0 .. 1 */
    case MT_VOLUME: g_slots[s].vol_q16 = lut_vol[v]; slot_apply_output(s); break;
    case MT_ATTACK: raw_param(s, P_ATTACK, lut_ar[v]); break;
    case MT_RELEASE: raw_param(s, P_RELEASE, lut_ar[v]); break;
    default: break;
    }
}

/* voice s to its cutter (on) or back to MIDI */
static void set_cutter(int s, int on) {
    if (s < 0 || s >= NUM_SLOTS || on == g_cutter_on[s])
        return;
    if (on) { /* the voice as it is: what comes back */
        for (int k = 0; k < NKEPT; ++k)
            g_kept[s][k] = kept_now(s, k);
        memset(g_moved[s], 0, sizeof(g_moved[s]));
    }
    g_cutter_on[s] = on;
    printf("voice %d: %s\n", s, on ? "played by its cutter, its MIDI notes ignored" : "MIDI, as it was");
    esplink_owner(s, on);
    g_cut_rate[s] = g_cut_pitch[s] = 65536; /* the voice as the player set it, until the cutter's first hit */
    raw_param(s, P_RATE, g_base_rate[s]);
    raw_param(s, P_PITCH, g_base_pitch[s]);
    if (on) { /* no MIDI stutter left over */
        raw_param(s, P_REPEATS, 0);
        return;
    }
    for (int k = 0; k < NKEPT; ++k) { /* its sample, stutter, gain, gate hold, bgAdvance as they were */
        const int t = k_kept_t[k];
        int moved = 0;
        if (g_moved[s][t])
            for (int pi = 0; pi < g_mm.npages; ++pi)
                if (g_mm.page[pi].voice == s && g_pg[pi].last[t] >= 0) {
                    apply(pi, t, g_pg[pi].last[t]);
                    moved = 1;
                }
        if (!moved)
            raw_param(s, k_kept_p[k], g_kept[s][k]);
    }
}

/* MIDI clock: tempo over the last 96 ticks (4 beats), applied when it moves by > 0.1 bpm */
static uint32_t g_clk_ring[128], g_clk_x[128], g_clk_dt[15], g_clk_n, g_clk_last, g_clock_bpm_milli;

/* t: when the tick arrived (engine samples). Every tick gets its index in the stream: one more
   than the last, plus the ticks the interface lost in between (a cheap non-isolated cable drops
   out while the board's audio plays), counted from the interval with the median of the last 15
   intervals as the period. Once a beat the tempo is the least-squares slope of arrival time over
   index for the last 96 ticks: missing ticks don't slow it down, and a tick that was picked up a
   few ms late (USB serviced between SD reads) hardly moves it. */
static void clock_tick(uint32_t t) {
    if (g_clk_n && t - g_clk_last > 48000) /* a gap of more than 1 s: start over */
        g_clk_n = 0;
    const uint32_t n = g_clk_n++;
    uint32_t x = 0;
    if (n) {
        const uint32_t dt = t - g_clk_last;
        g_clk_dt[(n - 1) % 15] = dt;
        x = g_clk_x[(n - 1) & 127] + 1;
        if (n >= 15) {
            uint32_t m[15];
            for (int i = 0; i < 15; ++i) { /* insertion sort */
                int j = i;
                for (; j > 0 && m[j - 1] > g_clk_dt[i]; --j)
                    m[j] = m[j - 1];
                m[j] = g_clk_dt[i];
            }
            const uint32_t per = m[7];
            const uint32_t k = per ? (dt + per / 2) / per : 1;
            if (k > 1)
                x += k - 1;
        }
    }
    g_clk_last = t;
    g_clk_ring[n & 127] = t;
    g_clk_x[n & 127] = x;
    esplink_midi_tick(x);
    if (n < 47 || (n + 1) % 24)
        return;
    const uint32_t m = n + 1 < 96 ? n + 1 : 96, i0 = n + 1 - m;
    const uint32_t x0 = g_clk_x[i0 & 127], t0 = g_clk_ring[i0 & 127];
    int64_t sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (uint32_t i = i0; i <= n; ++i) {
        const int64_t xi = g_clk_x[i & 127] - x0, yi = g_clk_ring[i & 127] - t0;
        sx += xi;
        sy += yi;
        sxx += xi * xi;
        sxy += xi * yi;
    }
    const int64_t den = (int64_t)m * sxx - sx * sx, num = (int64_t)m * sxy - sx * sy;
    if (den <= 0 || num <= 0)
        return;
    const uint64_t per_q16 = ((uint64_t)num << 16) / (uint64_t)den; /* samples per tick */
    if (!per_q16)
        return;
    uint32_t bpm = (uint32_t)((uint64_t)2500 * eng_fs_q16() / per_q16); /* 60 fs / 24 per, milli */
    bpm = (bpm + 5) / 10 * 10;
    g_clock_bpm_milli = bpm;
    const int32_t d = (int32_t)(bpm - g_bpm_milli);
    if (g_clock_follow && (d > 100 || d < -100))
        set_global_bpm(bpm);
}

void mapping_midi(uint8_t st, uint8_t d1, uint8_t d2) {
    mapping_midi_at(st, d1, d2, eng_status(SMP_SG_SAMPLES));
}

void mapping_midi_at(uint8_t st, uint8_t d1, uint8_t d2, uint32_t t) {
    ++g_midi_count;
    struct smp_event e = {0};
    if (st >= 0xF8) { /* realtime */
        if (st == 0xF8)
            clock_tick(t);
        else if (st == 0xFA) { /* start: beat and wall clock from zero */
            g_clk_n = 0;
            e.type = EV_START;
            mapping_event(&e);
        } else if (st == 0xFB) { /* continue: nothing to reset */
        } else if (st == 0xFC) {
            e.type = EV_STOP;
            mapping_event(&e);
        }
        return;
    }
    if (st < 0x80 || st >= 0xF0)
        return;
    leds_midi();
    const int type = st & 0xF0, chan = st & 0xF;
    if (g_mm.reverb.chan != 0xFF && chan == g_mm.reverb.chan) { /* the plate reverb's page */
        const struct mm_reverb* rv = &g_mm.reverb;
        if (type == 0xB0) {
            if (d1 == 1 && rv->mw)
                reverb_knob(rv->mw, d2);
            else if (d1 >= rv->cc && d1 - rv->cc < rv->nknobs)
                reverb_knob(rv->knobs[d1 - rv->cc], d2);
        } else if (type == 0xD0)
            reverb_knob(rv->at, d1 & 127);
        else if (type == 0xE0) /* all 14 bits */
            reverb_knob_q16(rv->pb, (int32_t)((((uint32_t)(d2 & 127) << 7 | (d1 & 127)) * 65536u + 8191) / 16383u));
        return;
    }
    if (g_mm.synth.chan != 0xFF && chan == g_mm.synth.chan) { /* the wavetable synth's page */
        synth_midi(&g_mm.synth, st, d1, d2);
        return;
    }
    if (g_mm.cutter_chan && chan == g_mm.cutter_chan - 1) { /* the cutter's channel: to the ESP */
        esplink_forward_midi(st, d1, d2);
        return;
    }
    int pi = -1;
    for (int i = 0; i < g_mm.npages && pi < 0; ++i)
        if (g_mm.page[i].chan == chan)
            pi = i;
    if (pi < 0) { /* not a page: the Monomachine table (chan 9 / 10 / 11, 14) */
        e.chan = (uint8_t)chan;
        e.a = d1;
        e.b = d2;
        switch (type) {
        case 0x90: e.type = EV_NOTE_ON; break;
        case 0x80: e.type = EV_NOTE_OFF; break;
        case 0xB0: e.type = EV_CC; break;
        case 0xC0: e.type = EV_PC; break;
        case 0xE0: e.type = EV_BEND; e.value = d1 | (d2 << 7); break;
        default: return;
        }
        mapping_event(&e);
        return;
    }
    const struct mm_page* pg = &g_mm.page[pi];
    const int s = pg->voice;
    if (s >= NUM_SLOTS)
        return;
    const int ext = g_cutter_on[s];
    switch (type) {
    case 0x90:
        if (d2) {
            apply(pi, pg->vel, d2); /* velocity: volume by default, also while the cutter plays */
            if (!ext) {
                g_pg[pi].last_note = d1;
                slot_note_on(s, d1, -1);
            }
            break;
        }
        /* fall through: velocity 0 = note off */
    case 0x80: /* only the note that plays: a late note-off of the previous one doesn't cut */
        if (!ext && pg->note_off && g_pg[pi].last_note == d1) {
            g_pg[pi].last_note = -1;
            slot_note_off(s);
        }
        break;
    case 0xB0:
        if (d1 == 1 && pg->mw) {
            apply(pi, pg->mw, d2);
            break;
        }
        for (int i = pi; i < g_mm.npages; ++i) /* every page on this channel whose CCs cover d1 */
            if (g_mm.page[i].chan == chan && d1 >= g_mm.page[i].cc && d1 - g_mm.page[i].cc < g_mm.page[i].nknobs)
                apply(i, g_mm.page[i].knobs[d1 - g_mm.page[i].cc], d2);
        break;
    case 0xD0: /* channel aftertouch */
        apply(pi, pg->at, d1 & 127);
        break;
    case 0xE0: /* pitch bend, 14 bit -> 0..127 */
        apply(pi, pg->pb, ((d1 | (d2 << 7)) >> 7) & 127);
        break;
    default: /* program change, poly pressure */
        break;
    }
}

void mapping_midi_status(void) {
    printf("midi: %lu messages  clock ", (unsigned long)g_midi_count);
    if (g_clock_bpm_milli && eng_status(SMP_SG_SAMPLES) - g_clk_last < 48000)
        printf("%lu.%02lu bpm", (unsigned long)(g_clock_bpm_milli / 1000), (unsigned long)(g_clock_bpm_milli % 1000 / 10));
    else
        printf("none");
    printf(" (follow %s)  voices 0 1 2: %s %s %s  %d pages\n", g_clock_follow ? "on" : "off",
           g_cutter_on[0] ? "cutter" : "MIDI", g_cutter_on[1] ? "cutter" : "MIDI", g_cutter_on[2] ? "cutter" : "MIDI",
           g_mm.npages);
}

void mapping_set_cutter(int s, int on) { set_cutter(s, !!on); }

/* ---- a voice's controls at a position (fw/twister.c) --------------------------------------
 * Continuous controls: pos Q16 0..65536 over the knob's 0..127, on the same curves as the MIDI
 * pages (their tables interpolated, so finer than 128 steps), read back from the slot's state
 * (the tables inverted). Stepped controls: a state 0..n-1. */
static int page_of_voice(int s) {
    for (int pi = 0; pi < g_mm.npages; ++pi)
        if (g_mm.page[pi].voice == s)
            return pi;
    return -1;
}

/* an increasing table of n entries over the knob's range: the position where it has v */
static int32_t lut_pos(const int32_t* lut, int n, int32_t v) {
    if (v <= lut[0])
        return 0;
    if (v >= lut[n - 1])
        return 65536;
    int lo = 0, hi = n - 1;
    while (hi - lo > 1) {
        const int m = (lo + hi) / 2;
        if (lut[m] <= v)
            lo = m;
        else
            hi = m;
    }
    const int32_t d = lut[hi] - lut[lo];
    const int64_t f = d > 0 ? ((int64_t)(v - lut[lo]) << 16) / d : 0;
    return (int32_t)((((int64_t)lo << 16) + f) / (n - 1));
}

/* the table at a position, interpolated; a position on an entry (as the detent's 63 / 127) gives
   that entry exactly */
static int32_t lut_at(const int32_t* lut, int n, int32_t pos) {
    const int64_t e = ((int64_t)pos * (n - 1) + 32768) >> 16; /* the nearest entry */
    if (e >= 0 && e < n && (int32_t)((e << 16) / (n - 1)) == pos)
        return lut[e];
    const int64_t x = (int64_t)pos * (n - 1);
    const int i = (int)(x >> 16);
    if (i >= n - 1)
        return lut[n - 1];
    if (i < 0)
        return lut[0];
    return lut[i] + (int32_t)(((int64_t)(lut[i + 1] - lut[i]) * (x & 0xFFFF)) >> 16);
}

static uint32_t isqrt64(uint64_t v) {
    uint64_t r = 0, b = 1ull << 62;
    while (b > v)
        b >>= 2;
    for (; b; b >>= 2)
        if (v >= r + b) {
            v -= r + b;
            r = (r >> 1) + b;
        } else
            r >>= 1;
    return (uint32_t)r;
}

int mapping_slot_states(int t) {
    switch (t) {
    case MT_BUFNUM: case MT_BANK: return 128;
    case MT_REPEATS: return 127;
    case MT_MAXGRAINS: return 32;
    case MT_NOTEMODE: case MT_OUT: case MT_PAULSTRETCH: return 3;
    case MT_TEMPOLOCK: case MT_BGADVANCE: case MT_ENVHOLD: case MT_PVTRANSIENT: case MT_ALGO: case MT_CUTTER: return 2;
    default: return 0;
    }
}

/* the position of 1 (rate, pitch, amp, volume) / 0 (random pitch): the knob's 63 */
int32_t mapping_slot_detent(int t) {
    return (t == MT_RATE || t == MT_PITCH || t == MT_AMP || t == MT_VOLUME || t == MT_RANDOMPITCH) ? 63 * 65536 / 127 : -1;
}

static const int32_t* rate_lut(int s) {
    const int pi = page_of_voice(s);
    return pi >= 0 ? g_pg[pi].lut_rate : lut_rate;
}

/* the knob position of a natural value (the detents, fw/param_rules.h): rate, amp, overlap as
   ratios, pitch in semitones, gate in bars, interval in seconds, volume in dB, random pitch -1..1
   (all x 65536); -1 for a control without a curve here */
int32_t mapping_slot_pos(int s, int t, int32_t x) {
    if (s < 0 || s >= NUM_SLOTS)
        return -1;
    switch (t) {
    case MT_RATE: return lut_pos(rate_lut(s), 128, x);
    case MT_PITCH: return lut_pos(lut_pitch, 128, q16(d_exp(0.057762265046662105 * x / 65536.0))); /* 2^(st/12) */
    case MT_GATE: return lut_pos(lut_gate, 128, x);
    case MT_INTERVAL: return lut_pos(lut_interval, 129, x);
    case MT_AMP: return lut_pos(lut_amp, 128, x);
    case MT_OVERLAP: return lut_pos(lut_overlap, 128, x);
    case MT_RANDOMPITCH: return lut_pos(lut_randpitch, 128, 2 * x);
    case MT_VOLUME: return lut_pos(lut_vol, 128, q16(d_exp(0.11512925464970229 * x / 65536.0))); /* 10^(dB/20) */
    case MT_ATTACK: case MT_RELEASE: return lut_pos(lut_ar, 128, x);
    case MT_GRAINDUR: return lut_pos(lut_graindur_at, 128, x);
    case MT_PROB: case MT_SEPARATION: case MT_FXSEND: return x < 0 ? 0 : x > 65536 ? 65536 : x;
    case MT_RANDPOS: return x <= 0 ? 0 : x >= 65536 ? 65536 : (int32_t)isqrt64((uint64_t)x << 16); /* pos^2 */
    default: return -1;
    }
}

/* a continuous control's natural value at knob position pos (as fw/e16.c shows it): rate, amp,
   overlap as ratios, pitch in semitones, gate in bars, interval, grain length, attack, release in
   seconds, volume in dB (-99 silent), randPos, prob, separation, fxSend 0..1, random pitch -1..1 */
double mapping_slot_natural(int s, int t, int32_t pos) {
    pos = pos < 0 ? 0 : pos > 65536 ? 65536 : pos;
    const double q = 1.0 / 65536;
    switch (t) {
    case MT_RATE: return lut_at(rate_lut(s < 0 || s >= NUM_SLOTS ? 0 : s), 128, pos) * q;
    case MT_PITCH: { /* a ratio: 12 log2 */
        const int32_t r = lut_at(lut_pitch, 128, pos);
        return r > 0 ? 12 * d_log(r * q) / 0.6931471805599453 : -99;
    }
    case MT_GATE: return lut_at(lut_gate, 128, pos) * q;
    case MT_INTERVAL: return lut_at(lut_interval, 129, pos) * q;
    case MT_AMP: return lut_at(lut_amp, 128, pos) * q;
    case MT_OVERLAP: return lut_at(lut_overlap, 128, pos) * q;
    case MT_RANDPOS: return (double)pos * pos * q * q;
    case MT_RANDOMPITCH: return lut_at(lut_randpitch, 128, pos) * q / 2;
    case MT_PROB: case MT_SEPARATION: case MT_FXSEND: return pos * q;
    case MT_GRAINDUR: return lut_at(lut_graindur_at, 128, pos) * q;
    case MT_VOLUME: { /* a gain: 20 log10 */
        const int32_t g = lut_at(lut_vol, 128, pos);
        return g > 0 ? 20 * d_log(g * q) / 2.302585092994046 : -99;
    }
    case MT_ATTACK: case MT_RELEASE: return lut_at(lut_ar, 128, pos) * q;
    default: return pos * q;
    }
}

int32_t mapping_slot_get(int s, int t) {
    int32_t b;
    if (sysroute_base(SR_KIND_VOICE, s, t, &b)) /* a system route moves it: the knob as set */
        return b;
    return mapping_slot_get_raw(s, t);
}

int32_t mapping_slot_get_raw(int s, int t) {
    if (s < 0 || s >= NUM_SLOTS)
        return 0;
    const struct slot* sl = &g_slots[s];
    switch (t) {
    case MT_BUFNUM: return sl->want_buf < 0 ? 0 : sl->want_buf > 127 ? 127 : sl->want_buf;
    case MT_BANK: return sl->want_bank < 0 ? 0 : sl->want_bank > 127 ? 127 : sl->want_bank;
    case MT_REPEATS: return sl->repeats < 0 ? 0 : sl->repeats > 126 ? 126 : sl->repeats;
    case MT_MAXGRAINS: return sl->max_grains < 1 ? 0 : sl->max_grains > 32 ? 31 : sl->max_grains - 1;
    case MT_NOTEMODE: return sl->note_mode;
    case MT_OUT: return sl->out;
    case MT_PAULSTRETCH: return sl->paul;
    case MT_TEMPOLOCK: return !!sl->tempo_lock;
    case MT_BGADVANCE: return !!sl->bg_advance;
    case MT_ENVHOLD: return !!sl->env_hold;
    case MT_PVTRANSIENT: return !!sl->pv_transient;
    case MT_ALGO: return !!sl->algo;
    case MT_CUTTER: return g_cutter_on[s];
    case MT_RATE: return lut_pos(rate_lut(s), 128, g_base_rate[s]); /* as set (the cutter's factors aside) */
    case MT_PITCH: return lut_pos(lut_pitch, 128, g_base_pitch[s]);
    case MT_GATE: return lut_pos(lut_gate, 128, sl->env_bars_q16);
    case MT_INTERVAL: return lut_pos(lut_interval, 129, sl->interval_q16);
    case MT_AMP: return lut_pos(lut_amp, 128, sl->amp_q16);
    case MT_OVERLAP: return lut_pos(lut_overlap, 128, sl->overlap_q16);
    case MT_RANDPOS: return (int32_t)isqrt64((uint64_t)(sl->randpos_q16 < 0 ? 0 : sl->randpos_q16) << 16);
    case MT_RANDOMPITCH: return lut_pos(lut_randpitch, 128, sl->randompitch_q16);
    case MT_PROB: return sl->prob_q16;
    case MT_SEPARATION: return sl->separation_q16;
    case MT_GRAINDUR: return lut_pos(lut_graindur_at, 128, sl->graindur_q16);
    case MT_FXSEND: return sl->fxsend_q16;
    case MT_VOLUME: return lut_pos(lut_vol, 128, sl->vol_q16);
    case MT_ATTACK: return lut_pos(lut_ar, 128, sl->attack_q16);
    case MT_RELEASE: return lut_pos(lut_ar, 128, sl->release_q16);
    default: return 0;
    }
}

static void ctl_set_pos(int s, int t, int32_t pos);
void mapping_slot_set(int s, int t, int32_t x) {
    if (s < 0 || s >= NUM_SLOTS || t <= MT_NONE || t >= MT_NUM)
        return;
    const int n = mapping_slot_states(t), pi = page_of_voice(s);
    if (n) { /* a state: through the page's own path (bufNum to the cutter, the cutter switch, ...) */
        x = x < 0 ? 0 : x >= n ? n - 1 : x;
        if (t == MT_CUTTER) {
            set_cutter(s, (int)x);
            return;
        }
        int v = (int)((x * 128 + 64) / n);
        v = v > 127 ? 127 : v;
        if (pi >= 0)
            apply(pi, t, v);
        return;
    }
    const int32_t pos = x < 0 ? 0 : x > 65536 ? 65536 : x;
    if (pi >= 0)
        g_pg[pi].last[t] = (int8_t)((pos * 127 + 32768) >> 16);
    if (g_cutter_on[s])
        g_moved[s][t] = 1;
    ctl_set_pos(s, t, pos);
}

/* a system route's value: the control's sound only (its MIDI page's last value stays) */
void mapping_slot_mod(int s, int t, int32_t pos) {
    if (s < 0 || s >= NUM_SLOTS || t <= MT_NONE || t >= MT_NUM || mapping_slot_states(t))
        return;
    ctl_set_pos(s, t, pos < 0 ? 0 : pos > 65536 ? 65536 : pos);
}

/* a continuous control to knob position pos (0..65536) */
static void ctl_set_pos(int s, int t, int32_t pos) {
    if (g_cutter_on[s] && g_cutter_owns[t])
        return;
    switch (t) {
    case MT_RATE: set_speed(s, P_RATE, lut_at(rate_lut(s), 128, pos)); break;
    case MT_PITCH: set_speed(s, P_PITCH, lut_at(lut_pitch, 128, pos)); break;
    case MT_GATE: raw_param(s, P_ENVBARS, lut_at(lut_gate, 128, pos)); break;
    case MT_INTERVAL: raw_param(s, P_INTERVAL, lut_at(lut_interval, 129, pos)); break;
    case MT_AMP: raw_param(s, P_AMP, lut_at(lut_amp, 128, pos)); break;
    case MT_OVERLAP: raw_param(s, P_OVERLAP, lut_at(lut_overlap, 128, pos)); break;
    case MT_RANDPOS: raw_param(s, P_RANDPOS, (int32_t)(((int64_t)pos * pos) >> 16)); break;
    case MT_RANDOMPITCH: raw_param(s, P_RANDOMPITCH, lut_at(lut_randpitch, 128, pos)); break;
    case MT_PROB: raw_param(s, P_PROB, pos); break;
    case MT_SEPARATION: raw_param(s, P_SEPARATION, pos); break;
    case MT_GRAINDUR: raw_param(s, P_GRAINDUR, lut_at(lut_graindur_at, 128, pos)); break;
    case MT_FXSEND: raw_param(s, P_FXSEND, pos); break;
    case MT_VOLUME: g_slots[s].vol_q16 = lut_at(lut_vol, 128, pos); slot_apply_output(s); break;
    case MT_ATTACK: raw_param(s, P_ATTACK, lut_at(lut_ar, 128, pos)); break;
    case MT_RELEASE: raw_param(s, P_RELEASE, lut_at(lut_ar, 128, pos)); break;
    default: break;
    }
}

int mapping_cutter_channel(void) { return g_mm.cutter_chan; }
