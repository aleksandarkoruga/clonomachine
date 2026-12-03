/* The board's eight LEDs (LiteX's LedChaser: it spins until the first write to leds_out, then
 * shows what is written; on / off only).
 *
 * Boot: one LED per stage done (0 the card mounted, 1 the samples indexed, 2 the MIDI map,
 * 3 the wavetables, 4 the presets, 5 the ESP link, 6 the USB devices, 7 ready); a stage that
 * never comes (no card, the ESP or USB missing) stays dark, and 5 s into the main loop the
 * board is ready anyway. A boot that hangs shows where.
 *
 * Running:
 *   0-3  the beat in the bar (the engine's beat, from the Machinedrum's start); dark while stopped
 *   4    MIDI in: a flash per message (clock and active sensing not counted)
 *   5    the card busy (a read or a write in the last 60 ms); slow blink: a card fault in the
 *        last minute (console sdc), fast blink: the card left alone until a restart
 *   6    the ESP link: on when up, blinking when down
 *   7    a change not yet in the flash (the ~5 s the state waits before saving it); slow blink:
 *        changing all along (an LFO on a CC), saved every 30 s
 *   a bank that takes more than 150 ms to load: a bar across all eight, its share loaded.
 * With 5 and 7 dark, pulling the plug loses nothing.
 */
#include "leds.h"

#include <stdio.h>

#include <generated/csr.h>

#include "../include/sampler_regs.h"
#include "engine.h"
#include "esplink.h"
#include "samples.h"
#include "sdc.h"
#include "state.h"
#include "usbh.h"

#define MS(x) ((uint32_t)(x) * 48u) /* engine samples */

enum { M_BOOT, M_LOOP, M_READY, M_RUN };
static int g_mode = M_BOOT, g_playing = 1;
static uint32_t g_boot, g_t0, g_ready_at, g_midi_at, g_sd_at, g_faults, g_fault_at, g_load_since, g_out = 0x100;
static int g_have_midi, g_have_sd, g_have_fault, g_loading;

static uint32_t now(void) { return eng_status(SMP_SG_SAMPLES); }

static void out(uint32_t v) {
#ifdef CSR_LEDS_BASE
    if (v != g_out) {
        g_out = v;
        leds_out_write(v);
    }
#else
    (void)v;
#endif
}

void leds_init(void) {
    g_out = 0x100;
    out(0);
}

void leds_boot_done(int stage) {
    if (g_mode == M_RUN || stage < 0 || stage > 7)
        return;
    if (!(g_boot & 1u << stage)) {
        static const char* const name[] = {"card", "index", "MIDI map", "wavetables", "presets", "ESP link", "USB", "ready"};
        printf("leds: boot stage %d (%s)\n", stage, name[stage]);
    }
    g_boot |= 1u << stage;
    out(g_boot);
}

void leds_boot_loop(void) {
    g_mode = M_LOOP;
    g_t0 = now();
}

void leds_midi(void) { g_midi_at = now(), g_have_midi = 1; }
void leds_sd(void) { g_sd_at = now(), g_have_sd = 1; }
void leds_transport(int playing) { g_playing = playing; }

void leds_service(void) {
    static uint32_t last;
    const uint32_t t = now();
    if (g_mode == M_BOOT || t - last < MS(5)) /* the main loop runs far faster than LEDs need */
        return;
    last = t;
    if (g_mode == M_LOOP) {
        if (esplink_link_up())
            leds_boot_done(LB_ESP);
        if (usbh_devices() > 0)
            leds_boot_done(LB_USB);
        if ((g_boot & (1u << LB_ESP) && g_boot & (1u << LB_USB)) || t - g_t0 > MS(5000)) {
            leds_boot_done(LB_READY);
            g_ready_at = t;
            g_mode = M_READY;
        }
        return;
    }
    if (g_mode == M_READY) {
        if (t - g_ready_at < MS(600))
            return;
        g_mode = M_RUN;
        g_faults = sdc_faults();
    }
    /* a bank loading for a while: the bar */
    const int p = samples_load_progress();
    if (p < 0)
        g_loading = 0;
    else if (!g_loading)
        g_loading = 1, g_load_since = t;
    if (g_loading && t - g_load_since > MS(150)) {
        const int n = 1 + p * 7 / 256;
        out((1u << n) - 1);
        return;
    }
    uint32_t v = 0;
    if (g_playing)
        v |= 1u << (eng_status(SMP_SG_BEAT_HI) & 3);
    if (g_have_midi && t - g_midi_at < MS(40))
        v |= 1u << 4;
    else if (g_have_midi && t - g_midi_at > MS(1000)) /* keep the wrap from lighting it again */
        g_have_midi = 0;
    const uint32_t f = sdc_faults();
    if (f != g_faults)
        g_faults = f, g_fault_at = t, g_have_fault = 1;
    if (g_have_fault && t - g_fault_at > MS(60000))
        g_have_fault = 0;
    if (sdc_dead())
        v |= ((t / MS(80)) & 1) << 5;
    else if (g_have_fault)
        v |= ((t / MS(300)) & 1) << 5;
    else if (g_have_sd && t - g_sd_at < MS(60))
        v |= 1u << 5;
    else if (g_have_sd && t - g_sd_at > MS(1000))
        g_have_sd = 0;
    if (esplink_link_up())
        v |= 1u << 6;
    else
        v |= ((t / MS(300)) & 1) << 6;
    const int u = state_unsaved();
    if (u == 1)
        v |= 1u << 7;
    else if (u == 2) /* an LFO on a CC: saved every 30 s */
        v |= ((t / MS(500)) & 1) << 7;
    out(v);
}

void leds_report(void) {
    static const char* const mode[] = {"boot", "boot (main loop: ESP, USB)", "ready", "running"};
    const uint32_t v = g_out & 0xff;
    printf("leds: %s, %02lx  ", mode[g_mode], (unsigned long)v);
    for (int i = 0; i < 8; ++i)
        putchar(v >> i & 1 ? '*' : '.');
    printf("  (0-3 beat%s, 4 MIDI, 5 card%s, 6 ESP link %s, 7 %s)\n", g_playing ? "" : " (stopped)",
           sdc_dead() ? " LEFT ALONE" : g_have_fault ? " fault in the last minute" : "", esplink_link_up() ? "up" : "DOWN",
           state_unsaved() == 2 ? "changing all along" : state_unsaved() ? "unsaved change" : "saved");
    printf("      boot stages %02lx\n", (unsigned long)g_boot);
}
