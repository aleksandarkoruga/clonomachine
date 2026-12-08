/* What fw/e16.c asks of the board (fw/e16_board.h): the clock, the USB link, the samples, the
 * wavetables, the plate and the mod sources, read where they live. */
#include "e16_board.h"

#include <string.h>

#include <generated/mem.h>

#include "../include/sampler_regs.h"
#include "engine.h"
#include "reverb.h"
#include "samples.h"
#include "slot.h"
#include "synth.h"
#include "usbh.h"

uint32_t e16b_ms(void) { /* the samples' counter in ms, carried over its wrap */
    static uint32_t last, msec, frac;
    const uint32_t t = eng_status(SMP_SG_SAMPLES);
    frac += t - last;
    last = t;
    msec += frac / 48;
    frac %= 48;
    return msec;
}

int e16b_send(const uint8_t* m, int n) { return usbh_e16_sysex(m, n); }
int e16b_room(void) { return usbh_e16_room(); }

/* ---- samples ---------------------------------------------------------------------------------- */
static const struct sample* voice_sample(int voice, int* lib, int* bank, int* idx) {
    if (voice < 0 || voice >= NUM_SLOTS)
        return 0;
    const struct slot* sl = &g_slots[voice];
    *lib = sl->lib, *bank = sl->want_bank, *idx = sl->want_buf;
    return samples_get(*lib, *bank, *idx);
}

int e16b_sample_count(int voice) {
    if (voice < 0 || voice >= NUM_SLOTS)
        return 0;
    const struct bank* b = samples_bank(g_slots[voice].lib, g_slots[voice].want_bank);
    return b ? b->count : 0;
}
int e16b_bank_count(int voice) {
    if (voice < 0 || voice >= NUM_SLOTS)
        return 0;
    const int l = g_slots[voice].lib;
    return l >= 0 && l < MAX_LIBS ? g_libs[l].nbanks : 0;
}
const char* e16b_sample_name(int voice, int idx) {
    if (voice < 0 || voice >= NUM_SLOTS)
        return 0;
    const struct sample* s = samples_get(g_slots[voice].lib, g_slots[voice].want_bank, idx);
    return s ? s->name : 0;
}

/* the overview: each column's RMS level over a stride of its samples (a loud, compressed loop
   shows its hits), scaled to the loudest column; kept for the sample last measured */
static struct {
    int lib, bank, idx;
    uint32_t base;
    uint8_t cols[128];
} g_ov = {-1, -1, -1, 0, {0}};

static void overview(const struct sample* s, uint32_t base, uint8_t* cols) {
    const volatile int16_t* x = (const volatile int16_t*)MAIN_RAM_BASE + base + SMP_PREPAD;
    const uint32_t n = s->frames;
    uint32_t rms[128], top = 1;
    for (int c = 0; c < 128; ++c) {
        const uint32_t a = (uint32_t)((uint64_t)n * c / 128), b = (uint32_t)((uint64_t)n * (c + 1) / 128);
        const uint32_t len = b > a ? b - a : 1, step = len > 96 ? len / 96 : 1;
        uint64_t sum = 0;
        uint32_t k = 0;
        for (uint32_t i = a; i < b; i += step, ++k) {
            const int32_t v = x[i];
            sum += (uint64_t)((int64_t)v * v);
        }
        uint32_t m = k ? (uint32_t)(sum / k) : 0, r = 0; /* the integer root */
        for (uint32_t bit = 1u << 30; bit; bit >>= 2)
            if (m >= r + bit)
                m -= r + bit, r = (r >> 1) + bit;
            else
                r >>= 1;
        rms[c] = r;
        top = r > top ? r : top;
    }
    for (int c = 0; c < 128; ++c)
        cols[c] = (uint8_t)(rms[c] * 63 / top);
}

int e16b_sample(int voice, char* name, int nname, uint32_t* ms, uint8_t cols[128], uint16_t* tr, int max) {
    int lib, bank, idx;
    const struct sample* s = voice_sample(voice, &lib, &bank, &idx);
    if (!s)
        return -1;
    const uint32_t base = samples_base(lib, bank, idx);
    if (base == NOT_RESIDENT || !s->frames)
        return -1;
    const char* n = strrchr(s->name, '/');
    n = n ? n + 1 : s->name;
    int k = 0;
    while (n[k] && n[k] != '.' && k < nname - 1)
        name[k] = n[k], ++k;
    name[k] = 0;
    *ms = s->sr ? (uint32_t)((uint64_t)s->frames * 1000 / s->sr) : 0;
    if (!max) /* only asking whether it's there */
        return 0;
    if (g_ov.lib != lib || g_ov.bank != bank || g_ov.idx != idx || g_ov.base != base) {
        overview(s, base, g_ov.cols);
        g_ov.lib = lib, g_ov.bank = bank, g_ov.idx = idx, g_ov.base = base;
    }
    memcpy(cols, g_ov.cols, 128);
    const uint32_t* tp;
    int nt = samples_transients(s, &tp), out = 0;
    for (int i = 0; i < nt && out < max; ++i)
        tr[out++] = (uint16_t)((uint64_t)tp[i] * 16384 / s->frames > 16383 ? 16383 : (uint64_t)tp[i] * 16384 / s->frames);
    return out;
}

/* ---- wavetables, the plate, the mod sources ----------------------------------------------------- */
const char* e16b_table_name(int idx) { return synth_table_name(idx); }

int e16b_table(int o, char* name, int nname, int* frame, int* frames, uint8_t data[128]) {
    int16_t x[128];
    if (!synth_table_view(o, name, nname, frame, frames, x))
        return 0;
    int32_t pk = 1;
    for (int k = 0; k < 128; ++k)
        pk = x[k] > pk ? x[k] : -x[k] > pk ? -x[k] : pk;
    for (int k = 0; k < 128; ++k)
        data[k] = (uint8_t)(63 + (x[k] * 63 + (x[k] >= 0 ? pk / 2 : -pk / 2)) / pk);
    return 1;
}

void e16b_plate(uint32_t rails[16], uint32_t* lo, uint32_t* hi) { reverb_view(rails, lo, hi); }

int32_t e16b_source(int src) { return synth_source_value(src); }
int e16b_gen_trace(int l, uint8_t* v, int max, uint32_t* ver) { return synth_gen_trace(l, v, max, ver); }
