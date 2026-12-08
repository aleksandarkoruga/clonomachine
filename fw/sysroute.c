/* The system routes, see sysroute.h and include/sysroute_list.h. */
#include "sysroute.h"

#include <stdio.h>

#include "../include/sysroute_list.h"
#include "esplink.h"
#include "mapping.h"
#include "midimap.h"
#include "reverb.h"

#define SRD_ROW(kind, voice, target, name) {SR_KIND_##kind, voice, target, name},
#define SR_KIND_V SR_KIND_VOICE
#define SR_KIND_R SR_KIND_REVERB
#define SR_KIND_C SR_KIND_CUTTER
static const struct {
    uint8_t kind, a, b;
    const char* name;
} g_dst[SR_NDST + 1] = {{SR_KIND_NONE, 0, 0, "none"}, SR_DESTS(SRD_ROW)};
#undef SRD_ROW
_Static_assert(sizeof(g_dst) / sizeof(g_dst[0]) == SR_NDST + 1, "SR_NDST: include/sysroute_list.h's count");

#define SRC_NAME(n) #n,
static const char* const g_src[] = {SR_SOURCES(SRC_NAME)};
#undef SRC_NAME
#define SR_NSRC ((int)(sizeof(g_src) / sizeof(g_src[0])))

const char* sysroute_dest_name(int d) { return d >= 0 && d <= SR_NDST ? g_dst[d].name : "?"; }
const char* sysroute_source_name(int s) { return s >= 0 && s < SR_NSRC ? g_src[s] : "?"; }
int sysroute_dest(int d, int* kind, int* a, int* b) {
    if (d < 1 || d > SR_NDST)
        return 0;
    *kind = g_dst[d].kind, *a = g_dst[d].a, *b = g_dst[d].b;
    return 1;
}

/* a destination a route reaches: its knob as set (base) and what it held after our last write */
static struct trk {
    int16_t dst;           /* 0: unused */
    int32_t base, last;    /* Q16 positions */
    int16_t sent;          /* the cutter: the CC value last sent, -1 none */
    int32_t off;           /* the routes' sum, last update */
} g_t[SR_ROUTES];
static uint32_t g_updates;

static int32_t clamp16(int64_t v) { return v < 0 ? 0 : v > 65536 ? 65536 : (int32_t)v; }
static int cc7(int32_t q) { return (int)(((int64_t)q * 127 + 32768) >> 16); }

/* what the destination holds now (the cutter: its CC as it came) */
static int32_t held(const struct trk* t) {
    const int k = g_dst[t->dst].kind, a = g_dst[t->dst].a, b = g_dst[t->dst].b;
    switch (k) {
    case SR_KIND_VOICE: return mapping_slot_get_raw(a, b);
    case SR_KIND_REVERB: return reverb_knob_q16_raw(b);
    case SR_KIND_CUTTER: return (esplink_cutter_cc_def(b) * 65536 + 63) / 127;
    default: return 0;
    }
}
/* somebody turned it since our last write: that's the knob now */
static void sync_base(struct trk* t) {
    const int32_t h = held(t);
    if (g_dst[t->dst].kind == SR_KIND_CUTTER || h != t->last)
        t->base = h, t->last = h;
}
static void put(struct trk* t, int32_t v) {
    const int k = g_dst[t->dst].kind, a = g_dst[t->dst].a, b = g_dst[t->dst].b;
    switch (k) {
    case SR_KIND_VOICE:
        mapping_slot_mod(a, b, v);
        t->last = mapping_slot_get_raw(a, b);
        break;
    case SR_KIND_REVERB:
        reverb_knob_q16(b, v);
        t->last = reverb_knob_q16_raw(b);
        break;
    case SR_KIND_CUTTER: {
        const int c = cc7(v);
        if (c != t->sent) {
            esplink_cutter_mod(b, c);
            t->sent = (int16_t)c;
        }
        break;
    }
    default: break;
    }
}
static void release(struct trk* t) { /* no route reaches it any more: the knob as it is set */
    sync_base(t);
    if (g_dst[t->dst].kind != SR_KIND_CUTTER || t->sent >= 0)
        put(t, t->base);
    t->dst = 0;
}

void sysroute_apply(const struct sr_route r[SR_ROUTES], const int32_t* src) {
    int dst[SR_ROUTES], nd = 0;
    int64_t off[SR_ROUTES];
    for (int i = 0; i < SR_ROUTES; ++i) { /* the routes' sum per destination */
        const int s = r[i].src, d = r[i].dst;
        if (s <= 0 || s >= SR_NSRC || d <= 0 || d > SR_NDST)
            continue;
        const int64_t o = ((int64_t)r[i].amt * src[s]) >> 16;
        int k = 0;
        while (k < nd && dst[k] != d)
            ++k;
        if (k == nd)
            dst[nd] = d, off[nd++] = 0;
        off[k] += o;
    }
    for (int j = 0; j < SR_ROUTES; ++j) { /* destinations left alone now */
        int k = 0;
        while (g_t[j].dst && k < nd && dst[k] != g_t[j].dst)
            ++k;
        if (g_t[j].dst && k == nd)
            release(&g_t[j]);
    }
    ++g_updates;
    for (int k = 0; k < nd; ++k) {
        struct trk* t = 0;
        for (int j = 0; j < SR_ROUTES && !t; ++j)
            if (g_t[j].dst == dst[k])
                t = &g_t[j];
        for (int j = 0; j < SR_ROUTES && !t; ++j)
            if (!g_t[j].dst) { /* a new one: its knob as it is */
                t = &g_t[j];
                t->dst = (int16_t)dst[k];
                t->sent = -1;
                t->base = t->last = held(t);
            }
        if (!t)
            continue;
        t->off = (int32_t)(off[k] > 65536 ? 65536 : off[k] < -65536 ? -65536 : off[k]);
        /* the reverb recomputes its plate from the knobs (doubles, no FPU): a quarter as often */
        if (g_dst[t->dst].kind == SR_KIND_REVERB && (g_updates & 3))
            continue;
        sync_base(t);
        put(t, clamp16((int64_t)t->base + t->off));
    }
}

int sysroute_base(int kind, int a, int b, int32_t* pos) {
    for (int j = 0; j < SR_ROUTES; ++j) {
        struct trk* t = &g_t[j];
        if (t->dst && g_dst[t->dst].kind == kind && g_dst[t->dst].a == a && g_dst[t->dst].b == b) {
            sync_base(t);
            *pos = t->base;
            return 1;
        }
    }
    return 0;
}

void sysroute_status(void) {
    int n = 0;
    for (int j = 0; j < SR_ROUTES; ++j) {
        const struct trk* t = &g_t[j];
        if (!t->dst)
            continue;
        ++n;
        const int hold = g_dst[t->dst].kind == SR_KIND_CUTTER ? t->sent * 100 / 127
                                                              : (int)((int64_t)t->last * 100 / 65536);
        printf("route to %-18s knob %3d %%  moved by %+4d %%  holds %3d %%\n", g_dst[t->dst].name,
               (int)((int64_t)t->base * 100 / 65536), (int)((int64_t)t->off * 100 / 65536), hold);
    }
    if (!n)
        printf("routes: no system route reaches anything (synth sr1..4 Src / Dst / Amt)\n");
}
