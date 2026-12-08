/* The Midi Fighter Twister (2580:0007): a MIDI port of its own on the USB host. Its default
 * channels (1 encoders and rings, 2 switches and their colours, 3 colour animations, 4 system:
 * banks and side buttons, 5 shifted encoders, 6 ring animations, 8 sequencer) would collide with
 * the Machinedrum's pages, so fw/usbh.c hands everything it sends here.
 *
 * The board talks back (its user guide): ch 1 CC n = encoder n's ring (0..127), ch 2 CC n = its
 * colour (1..126 the hue wheel from blue through cyan, green, yellow, orange, red, magenta back to
 * blue), ch 3 CC n its colour's animation / brightness (1..8 strobe, 17..47 brightness), ch 6 CC n
 * the ring's (65..95 brightness), ch 4 CC 0..3 = 127 its bank.
 *
 * Its encoders are relative (Enc 3FH/41H: 65 a step clockwise, 63 one back; CC n = bank * 16 +
 * encoder), so the board owns every value: an instrument's 64 controls (4 banks of 16, related ones
 * in one row, never split over two banks) act on the parameters themselves, finer than MIDI's 128
 * steps where the parameter allows it (the synth's and the reverb's knobs, the sampler voices'
 * curves interpolated; the cutter's CCs keep 128). Turning a pressed encoder takes coarse steps.
 * A continuous control stops at its detents on the way (fw/param_rules.h, from
 * include/param_info.txt as on the E16: centres, 0 and the octaves for semitones, 1 for ratios,
 * 0 dB, powers of two for bars, note lengths at the tempo for the stutter, the LFO's shapes, ...):
 * caught from 6 ticks away, held for 12 (pressed: 3). A stepped control takes 4 ticks a step (2
 * with more than 16 states, the cutter's long ones one a tick): the voices' and synth's choices,
 * the reverb's glide mode, the cutter's phrase bars, phrases per section, silences, sample
 * switch and preset (sent as the smallest CC value the ESP reads as that state); a list steps
 * only as far as it has something (fw/ctl.c ctl_steps: the voice's banks and its bank's samples,
 * the scales, the tunings, the card's wavetable banks and a bank's tables). A tap on the
 * encoder (pressed and let go within 0.4 s, not turned) flips an on / off; a double tap sets the
 * default (the synth's and reverb's power-up values, a voice's centre, the cutter's rhythm page at
 * rest: Messiaen off; an LFO's destination slot: the route removed). Controls without a parameter are dark. Every encoder has the instrument's colour; its brightness tells the parameter's type
 * (TYPE_* below): volume blinks (250 ms half, 125 ms at the least), time breathes (the Twister's
 * own slow pulse), pitch is dim, the others nearly full. A stepped control's ring shows its
 * steps: with n of them (up to 16) state i fills (i + 1) / n of it (two: half or full). The rings
 * follow the parameters
 * whatever moves them (Machinedrum, presets, OSC).
 *
 * The synth's LFO page: bank n is LFO n, as on the E16 (fw/e16_layout.h), with four destination
 * slots in its lower rows: the destination and the amount of the j-th of the synth's eight
 * routes whose source is that LFO. Turning an empty slot's destination up makes a route from the
 * LFO (in the first free one), turning it down to none frees the route; an empty slot is dim, its
 * amount dark. The eight routes themselves are the next instrument.
 *
 * Side buttons (CC Hold, system channel 4): left top CC 8 the next instrument, left bottom CC 10
 * the one before; the middle ones change its bank (it reports CC 0..3). After a bank or instrument
 * change the encoder with the bank's number (1..4 in the top row) blinks for two seconds. Right
 * top CC 11 keeps the synth's patch over preset A or B (the morph's side, synth_keep), right
 * bottom CC 13 undoes that (synth_undo), whatever instrument is showing. */
#include "twister.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../include/sampler_regs.h"
#include "../include/synth_params.h"
#include "ctl.h"
#include "engine.h"
#include "esplink.h"
#include "mapping.h"
#include "midimap.h"
#include "reverb.h"
#include "slot.h"
#include "synth.h"
#include "synth_ctl.h"
#include "usbh.h"

#define NENC 64

/* the pages: the E16's (fw/e16_layout.h), each parameter in one place only, the Machinedrum's
   live controls and presets left out */
#include "e16_layout.h"
_Static_assert(E16_NCTL == NENC, "the E16's pages are the Twister's four banks");

static const struct inst {
    const char* name;
    uint8_t hue;  /* the Twister's colour wheel, 1..126 */
    uint8_t voice;
    const struct ctl* layout;
} g_inst[] = {
    {"drums", 85, 0, E_VOICE},          /* red        */
    {"melody 1", 72, 1, E_VOICE},       /* orange     */
    {"melody 2", 66, 2, E_VOICE},       /* yellow (61 looked green)        */
    {"synth osc", 22, 0, E_OSC},        /* cyan                            */
    {"synth filter+env", 15, 0, E_FILTER}, /* light blue (8 looked dark blue) */
    {"synth mod", 108, 0, E_MOD},       /* violet (116 looked dark blue)   */
    {"synth routes", 116, 0, E_ROUTES}, /* dark blue                       */
    {"harmony", 45, 0, E_HARM},         /* green      */
    {"cutter", 100, 0, E_CUT},          /* magenta    */
    {"reverb", 33, 0, E_REV},           /* sea green  */
};
#define NINST ((int)(sizeof(g_inst) / sizeof(g_inst[0])))
static uint8_t g_hue[NINST]; /* the colours in use: g_inst's, or set from the console (twister colour) */
static uint8_t hue_of(int i) { return g_hue[i] ? g_hue[i] : g_inst[i].hue; }

/* ---- state ---------------------------------------------------------------------------------- */
/* ch 3 values: 17..47 the colour's brightness, 1..8 strobe, 10..16 pulse; ch 6: the ring's 65..95 */
enum { BR_OFF = 17, BR_MIN = 18, BR_HALF = 32, BR_ON = 42, BREATHE = 11 /* pulse every 4 beats */,
       RING_OFF = 65, RING_ON = 95, BLINK = 6 /* strobe 1/4 beat */ };
#define PITCH_BR 23    /* pitch: dim (17 off .. 47 full; 32 was too bright) */
#define VOL_ON_MS 250  /* volume: half bright this long, */
#define VOL_OFF_MS 125 /* then at the least this long */

static struct {
    int on, inst, bank, monitor;
    int dirty;               /* the visible bank's colours, brightness, rings to send again */
    int fine, coarse;        /* ticks for the whole range: turning, turning pressed */
    int hold, snap;          /* detent: ticks it holds a centre, ticks away it catches one */
    int blink;               /* the encoder blinking, -1 none */
    int pitchbr;             /* pitch's brightness */
    uint32_t blink_until, poll_at;
    uint32_t msgs, sent;
} g_tw = {.fine = 512, .coarse = 64, .hold = 12, .snap = 6, .blink = -1, .pitchbr = PITCH_BR};

static struct {
    int8_t pressed, have;    /* have: pos / rd hold */
    int8_t turned;           /* turned while pressed (not a tap) */
    uint32_t down_at, tap_at; /* when pressed, when last tapped (0 none) */
    int16_t acc;             /* ticks not yet a step (stepped controls) / held at the detent */
    int16_t ring, bright, ringbr; /* last sent, -1 not */
    int32_t pos, rd;         /* a continuous control's exact position, and what reading it gave then:
                                while the reading stays, the position is ours (no drift through a
                                voice's curve); a new reading (the Machinedrum, a preset) replaces it */
} g_e[NENC];


static inline uint32_t now(void) { return eng_status(SMP_SG_SAMPLES); }
/* on a centre: a position read back through a voice's curve can be a few units off */
static inline int at(int32_t a, int32_t b) { return a - b <= 16 && b - a <= 16; }

static void cc_out(int ch, int cc, int v) { /* ch 1..16 */
    g_tw.sent += (uint32_t)usbh_twister_send((uint8_t)(0xB0 | ((ch - 1) & 15)), (uint8_t)(cc & 127), (uint8_t)(v & 127));
}

/* encoder n's control for the instrument, the voice filled in, a slot with a route as that route's
   destination or amount; NULL none */
static const struct ctl* ctl_of(int n, struct ctl* tmp) {
    const struct inst* in = &g_inst[g_tw.inst];
    return ctl_resolve(&in->layout[n], in->voice, tmp);
}

/* the ring: a selector's state i of n (up to 16) fills (i + 1) / n of it, so its sections show;
   longer stepped ranges and continuous controls run from empty to full */
static int ring_of(const struct ctl* c) {
    const int n = ctl_steps(c);
    int32_t x = ctl_get(c);
    if (n == 1)
        return 127; /* the only one there is */
    if (n > 1 && x > n - 1)
        x = n - 1; /* past the library's last (the board plays that one) */
    if (n > 1 && n <= 16)
        return (int)(((x + 1) * 254 + n) / (2 * n));
    if (n > 1)
        return (int)(x * 127 / (n - 1));
    return x >= 65536 ? 127 : (int)(x >> 9);
}

/* ---- turning ------------------------------------------------------------------------------- */
static void turn_ctl(int n, int d);
/* a turn, then its ring at once: the Twister moves its own ring on every tick, also when the
   value doesn't change (a step takes 2 or 4 ticks, a detent holds) */
static void turn(int n, int d) {
    if (g_e[n].pressed)
        g_e[n].turned = 1; /* not a tap */
    turn_ctl(n, d);
    struct ctl tmp;
    const struct ctl* c = ctl_of(n, &tmp);
    if (!c)
        return;
    const int r = ring_of(c);
    cc_out(1, n, r);
    g_e[n].ring = (int16_t)r;
}
static void turn_ctl(int n, int d) {
    struct ctl tmp;
    const struct ctl* c = ctl_of(n, &tmp);
    if (!c || !d)
        return;
    const int coarse = g_e[n].pressed;
    const int ns = ctl_steps(c);
    if (ns) { /* stepped (as far as there is something to pick) */
        int steps;
        if (c->kind == TK_CUT && ns > 16) /* the cutter's long ranges: one a tick, 8 pressed */
            steps = coarse ? 8 * d : d;
        else {
            const int big = ns > 16;
            const int tps = coarse ? 1 : big ? 2 : 4; /* ticks a step */
            if ((g_e[n].acc > 0) != (d > 0))
                g_e[n].acc = 0; /* turned back: start over */
            g_e[n].acc = (int16_t)(g_e[n].acc + d);
            steps = g_e[n].acc / tps;
            g_e[n].acc = (int16_t)(g_e[n].acc - steps * tps);
            if (coarse && big)
                steps *= 4;
        }
        if (!steps)
            return;
        int32_t x = ctl_get(c) + steps;
        x = x < 0 ? 0 : x >= ns ? ns - 1 : x;
        ctl_set(c, x);
        const struct ctl* lay = &g_inst[g_tw.inst].layout[n];
        if (lay->kind == TK_SLOT && c->kind == TK_SYN && x == 0)
            ctl_clear_route((c->id - SP_MOD1SRC) / 3); /* a slot's destination to none: the route is free */
        return;
    }
    const int32_t step = 65536 / (coarse ? g_tw.coarse : g_tw.fine);
    int32_t det[CTL_MAXDET];
    const int nd = ctl_detents(c, det);
    const int32_t rd = ctl_get(c);
    int32_t pos = g_e[n].have && at(rd, g_e[n].rd) ? g_e[n].pos : rd;
    int32_t cen = -1; /* the detent it sits on */
    for (int i = 0; i < nd && cen < 0; ++i)
        if (at(pos, det[i]))
            pos = cen = det[i];
    int32_t np = pos + d * (step > 0 ? step : 1);
    if (cen >= 0) {
        const int hold = coarse ? (g_tw.hold + 3) / 4 : g_tw.hold; /* ticks the detent holds (pressed: a quarter) */
        if ((g_e[n].acc > 0) != (d > 0))
            g_e[n].acc = 0;
        g_e[n].acc = (int16_t)(g_e[n].acc + d);
        if (g_e[n].acc < hold && g_e[n].acc > -hold) {
            if (!g_e[n].have || g_e[n].pos != cen) { /* on the detent exactly (a reading was near it) */
                ctl_set(c, cen);
                g_e[n].pos = cen;
                g_e[n].rd = ctl_get(c);
                g_e[n].have = 1;
            }
            return;
        }
        g_e[n].acc = 0;
    }
    if (nd) { /* the next detent on the way: across it, or near it */
        const int32_t snap = (int32_t)g_tw.snap * (step > 0 ? step : 1); /* how near it catches */
        int32_t next = -1;
        for (int i = 0; i < nd; ++i)
            if (d > 0 ? det[i] > pos : det[i] < pos) {
                next = det[i];
                if (d > 0)
                    break; /* ascending: the first above; below: the last */
            }
        if (next >= 0 && (d > 0 ? np >= next || next - np <= snap : np <= next || np - next <= snap)) {
            np = next;
            g_e[n].acc = 0;
        }
    }
    np = np < 0 ? 0 : np > 65536 ? 65536 : np;
    ctl_set(c, np);
    g_e[n].pos = np;
    g_e[n].rd = ctl_get(c);
    g_e[n].have = 1;
}

/* ---- pushes: a tap flips an on / off, a double tap sets the default ----------------------------- */
#define TAP_MAX (400 * 48)    /* samples: pressed no longer than this, not turned */
#define DOUBLE_GAP (350 * 48) /* the second tap this soon after the first (as the E16's) */
static void to_default(int n) {
    struct ctl tmp;
    ctl_default(&g_inst[g_tw.inst].layout[n], ctl_of(n, &tmp));
    g_e[n].have = 0;
    g_e[n].acc = 0;
}
static void tap(int n) {
    const uint32_t t = now();
    if (g_e[n].tap_at && t - g_e[n].tap_at < TAP_MAX + DOUBLE_GAP) {
        g_e[n].tap_at = 0;
        to_default(n);
        return;
    }
    g_e[n].tap_at = t ? t : 1;
    struct ctl tmp;
    const struct ctl* c = ctl_of(n, &tmp);
    if (c && c->kind != TK_SLOT && ctl_states(c) == 2)
        ctl_set(c, !ctl_get(c));
}

/* ---- the encoders' look ----------------------------------------------------------------------- */
static void bank_changed(void) {
    for (int i = 0; i < 16; ++i) {
        const int n = g_tw.bank * 16 + i;
        g_e[n].ring = g_e[n].bright = g_e[n].ringbr = -1;
        cc_out(2, n, hue_of(g_tw.inst));
    }
    if (g_tw.blink >= 0)
        g_e[g_tw.blink].bright = -1; /* its brightness back */
    g_tw.blink = g_tw.bank * 16 + g_tw.bank;  /* the bank's number: its encoder in the top row */
    g_tw.blink_until = now() + 2 * 48000;
    cc_out(3, g_tw.blink, BLINK);
}

/* the visible bank: rings, brightness (dark without a control, brighter on a detent) */
static void refresh(void) {
    for (int i = 0; i < 16; ++i) {
        const int n = g_tw.bank * 16 + i;
        struct ctl tmp;
        const struct ctl* c = ctl_of(n, &tmp);
        int br = BR_OFF, rb = RING_OFF, ring = 0;
        if (c) {
            ring = ring_of(c);
            rb = RING_ON;
            const int ty = ctl_type(c->kind, c->id);
            if (c->kind == TK_SLOT)
                br = BR_MIN; /* an empty destination slot */
            else if (ty == TY_VOLUME)
                br = now() % ((VOL_ON_MS + VOL_OFF_MS) * 48) < VOL_ON_MS * 48 ? BR_HALF : BR_MIN;
            else if (ty == TY_TIME)
                br = BREATHE;
            else
                br = ty == TY_PITCH ? g_tw.pitchbr : BR_ON;
        }
        if (n == g_tw.blink)
            br = -2; /* blinking: left alone */
        if (br != -2 && br != g_e[n].bright) {
            cc_out(3, n, br);
            g_e[n].bright = (int16_t)br;
        }
        if (rb != g_e[n].ringbr) {
            cc_out(6, n, rb);
            g_e[n].ringbr = (int16_t)rb;
        }
        if (c && ring != g_e[n].ring) {
            cc_out(1, n, ring);
            g_e[n].ring = (int16_t)ring;
        }
    }
}

static void set_inst(int i) {
    g_tw.inst = ((i % NINST) + NINST) % NINST;
    memset(g_e, 0, sizeof(g_e));
    g_tw.dirty = 1;
    if (g_tw.monitor)
        printf("[twister] instrument %d %s\n", g_tw.inst, g_inst[g_tw.inst].name);
}

void twister_attach(int on) {
    g_tw.on = on;
    if (on) {
        cc_out(4, g_tw.bank, 127); /* its bank (1 after a power-up, or as saved: fw/state.c) */
        set_inst(g_tw.inst);
    }
}

void twister_midi(uint8_t st, uint8_t d1, uint8_t d2) {
    const int type = st & 0xF0, ch = (st & 15) + 1;
    ++g_tw.msgs;
    if (g_tw.monitor)
        printf("[twister %02x %3u %3u  ch %d]\n", st, d1, d2, ch);
    if (type != 0xB0 && type != 0x90 && type != 0x80)
        return;
    const int on = type != 0x80 && d2 != 0;
    if (ch == 4) {            /* system: banks, side buttons */
        if (d1 <= 3 && on) {
            g_tw.bank = d1;
            bank_changed();
        } else if (d1 == 8 && on)
            set_inst(g_tw.inst + 1);  /* left top: the next instrument */
        else if (d1 == 10 && on)
            set_inst(g_tw.inst - 1);  /* left bottom: the one before */
        else if (d1 == 11 && on)
            synth_keep();             /* right top: the synth's patch over its preset A or B */
        else if (d1 == 13 && on)
            synth_undo();             /* right bottom: that undone */
        return;
    }
    if (d1 >= NENC)
        return;
    if (ch == 1 && type == 0xB0) /* an encoder, relative: 65 a step on, 63 one back */
        turn(d1, (int)d2 - 64);
    else if (ch == 2) {          /* its switch: pressed and turned = coarse; a tap, a double tap */
        if (on && !g_e[d1].pressed) {
            g_e[d1].turned = 0;
            g_e[d1].down_at = now();
        }
        const int was = g_e[d1].pressed;
        g_e[d1].pressed = (int8_t)on;
        if (!on) {               /* released: its colour (it showed the switch's) */
            cc_out(2, d1, hue_of(g_tw.inst));
            g_e[d1].bright = -1;
            if (was && !g_e[d1].turned && now() - g_e[d1].down_at < TAP_MAX)
                tap(d1);
        }
    }
}

void twister_poll(void) {
    if (!g_tw.on)
        return;
    if (g_tw.dirty) {
        g_tw.dirty = 0;
        bank_changed();
    }
    if (g_tw.blink >= 0 && (int32_t)(now() - g_tw.blink_until) >= 0) {
        g_e[g_tw.blink].bright = -1; /* its brightness again (ends the strobe) */
        g_tw.blink = -1;
    }
    if (now() - g_tw.poll_at < 960) /* 20 ms */
        return;
    g_tw.poll_at = now();
    refresh();
}

void twister_state(int* inst, int* bank) {
    *inst = g_tw.inst;
    *bank = g_tw.bank;
}
void twister_state_set(int inst, int bank) {
    g_tw.bank = bank & 3;
    set_inst(inst);
}

void twister_console(int argc, char** argv) {
    const char* c = argc > 1 ? argv[1] : "";
    if (!strcmp(c, "mon") && argc > 2)
        g_tw.monitor = atoi(argv[2]);
    else if (!strcmp(c, "inst") && argc > 2)
        set_inst(atoi(argv[2]));
    else if (!strcmp(c, "colour") && argc > 3) { /* twister colour <instrument> <hue 1..126>: until a reboot */
        const int i = atoi(argv[2]);
        if (i >= 0 && i < NINST)
            g_hue[i] = (uint8_t)(atoi(argv[3]) & 127);
        g_tw.dirty = 1;
    } else if (!strcmp(c, "palette") && argc > 2) { /* the visible encoders: hues first .. first + 15 */
        const int first = atoi(argv[2]);
        for (int i = 0; i < 16; ++i) {
            const int n = g_tw.bank * 16 + i;
            cc_out(2, n, (first + i) & 127);
            cc_out(3, n, BR_ON);
        }
        printf("twister: bank %d encoders 1..16 = hues %d..%d (twister inst <n> puts the colours back)\n",
               g_tw.bank + 1, first, first + 15);
        return;
    } else if (!strcmp(c, "fine") && argc > 2 && atoi(argv[2]) > 0)
        g_tw.fine = atoi(argv[2]);
    else if (!strcmp(c, "detent") && argc > 2) { /* twister detent <hold ticks> [catch ticks] */
        g_tw.hold = atoi(argv[2]) > 0 ? atoi(argv[2]) : 1;
        if (argc > 3)
            g_tw.snap = atoi(argv[3]) < 0 ? 0 : atoi(argv[3]);
    } else if (!strcmp(c, "pitch") && argc > 2) { /* twister pitch <17..47>: pitch's brightness */
        const int b = atoi(argv[2]);
        g_tw.pitchbr = b < BR_OFF ? BR_OFF : b > 47 ? 47 : b;
    } else if (!strcmp(c, "coarse") && argc > 2 && atoi(argv[2]) > 0)
        g_tw.coarse = atoi(argv[2]);
    else if (!strcmp(c, "cc") && argc > 4) /* raw: twister cc <ch 1..16> <cc> <value> */
        cc_out(atoi(argv[2]), atoi(argv[3]), atoi(argv[4]));
    else if (!strcmp(c, "in") && argc > 4) { /* as if it sent: twister in <status> <d1> <d2> (hex) */
        twister_midi((uint8_t)strtoul(argv[2], 0, 16), (uint8_t)strtoul(argv[3], 0, 16), (uint8_t)strtoul(argv[4], 0, 16));
        return;
    }
    else if (*c) {
        printf("twister | mon <0|1> | inst <n> | colour <inst> <hue> | palette <first hue> | fine <ticks a whole range> |"
               " detent <hold ticks> [catch ticks] | pitch <brightness 17..47> |"
               " coarse <ticks, pressed> |"
               " cc <channel 1..16> <cc> <value> | in <status> <d1> <d2> (hex, as from it)\n");
        return;
    }
    printf("twister: %s  instrument %d %s (colour %u)  bank %d  messages in %lu  sent %lu"
           "  (a whole range in %d ticks, %d pressed)\n",
           usbh_twister_ok() ? "attached" : "not attached", g_tw.inst, g_inst[g_tw.inst].name,
           hue_of(g_tw.inst), g_tw.bank + 1, (unsigned long)g_tw.msgs, (unsigned long)g_tw.sent, g_tw.fine,
           g_tw.coarse);
    for (int i = 0; i < NINST; ++i)
        printf("  %d %s colour %u%s\n", i, g_inst[i].name, hue_of(i), i == g_tw.inst ? "  <" : "");
    printf("  types: volume blinks (%d ms half, %d ms least), time breathes, pitch at brightness %d (17 off, 47 full)\n",
           VOL_ON_MS, VOL_OFF_MS, g_tw.pitchbr);
    printf("  detents hold %d ticks (%d pressed), catch from %d ticks away\n", g_tw.hold, (g_tw.hold + 3) / 4, g_tw.snap);
}
