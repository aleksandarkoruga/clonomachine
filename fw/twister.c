/* The Midi Fighter Twister (2580:0007): a MIDI port of its own on the USB host. Its default
 * channels (1 encoders and rings, 2 switches and their colours, 3 colour animations, 4 system:
 * banks and side buttons, 5 shifted encoders, 6 ring animations, 8 sequencer) would collide with
 * the Machinedrum's pages, so fw/usbh.c hands everything it sends here.
 *
 * The board talks back (its user guide): ch 1 CC n = encoder n's ring value, ch 2 CC n = its
 * colour (1..126 the hue wheel from blue through cyan, green, yellow, orange, red, magenta back
 * to blue; 0 / 127 its configured off / on colour), ch 3 / ch 6 CC n animations and brightness,
 * ch 4 CC 0..3 (127) its bank.
 *
 * The left side buttons (CC Hold on ch 4: top CC 8, bottom CC 10) step through the instruments;
 * every encoder takes the instrument's colour (sent again after a press, which shows the switch
 * colour). The encoders' parameters per instrument come next. */
#include "twister.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "usbh.h"

static const struct {
    const char* name;
    uint8_t hue; /* the Twister's colour wheel, 1..126 */
} g_inst[] = {
    {"drums", 85},          /* red          */
    {"melody 1", 72},       /* orange       */
    {"melody 2", 61},       /* yellow       */
    {"synth osc", 22},      /* cyan         */
    {"synth filter", 8},    /* light blue   */
    {"synth mod", 116},     /* violet       */
    {"harmony", 45},        /* green        */
    {"cutter", 100},        /* magenta      */
    {"reverb", 33},         /* sea green    */
};
#define NINST ((int)(sizeof(g_inst) / sizeof(g_inst[0])))
#define NENC 64

static struct {
    int on, inst, bank, monitor;
    int dirty;              /* every encoder's colour to send */
    uint32_t msgs, sent;
} g_tw;

static void cc_out(int ch, int cc, int v) { /* ch 1..16 */
    g_tw.sent += (uint32_t)usbh_twister_send((uint8_t)(0xB0 | ((ch - 1) & 15)), (uint8_t)(cc & 127), (uint8_t)(v & 127));
}

static void color(int enc) { cc_out(2, enc, g_inst[g_tw.inst].hue); }

static void set_inst(int i) {
    g_tw.inst = ((i % NINST) + NINST) % NINST;
    g_tw.dirty = 1;
    if (g_tw.monitor)
        printf("[twister] instrument %d %s\n", g_tw.inst, g_inst[g_tw.inst].name);
}

void twister_attach(int on) {
    g_tw.on = on;
    if (on)
        g_tw.dirty = 1; /* its colours from the board */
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
        if (d1 <= 3 && on)
            g_tw.bank = d1;
        else if (d1 == 8 && on)
            set_inst(g_tw.inst + 1);  /* left top: the next instrument */
        else if (d1 == 10 && on)
            set_inst(g_tw.inst - 1);  /* left bottom: the one before */
        return;
    }
    if (ch == 2 && d1 < NENC && !on) /* a switch released: its colour back */
        color(d1);
}

void twister_poll(void) {
    if (!g_tw.on || !g_tw.dirty)
        return;
    g_tw.dirty = 0;
    for (int e = 0; e < NENC; ++e)
        color(e);
}

void twister_console(int argc, char** argv) {
    const char* c = argc > 1 ? argv[1] : "";
    if (!strcmp(c, "mon") && argc > 2)
        g_tw.monitor = atoi(argv[2]);
    else if (!strcmp(c, "inst") && argc > 2)
        set_inst(atoi(argv[2]));
    else if (!strcmp(c, "cc") && argc > 4) /* raw: twister cc <ch 1..16> <cc> <value> */
        cc_out(atoi(argv[2]), atoi(argv[3]), atoi(argv[4]));
    else if (*c) {
        printf("twister | mon <0|1> | inst <n> | cc <channel 1..16> <cc> <value>\n");
        return;
    }
    printf("twister: %s  instrument %d %s (colour %u)  bank %d  messages in %lu  sent %lu\n",
           usbh_twister_ok() ? "attached" : "not attached", g_tw.inst, g_inst[g_tw.inst].name,
           g_inst[g_tw.inst].hue, g_tw.bank + 1, (unsigned long)g_tw.msgs, (unsigned long)g_tw.sent);
}
