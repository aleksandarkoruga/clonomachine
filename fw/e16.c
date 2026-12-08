/* The OXI E16 running our firmware (e16/, the link in e16/proto.h): the board's side. The pages are
 * fw/e16_layout.h's (the Twister's banks), the controls' values the board's own (fw/ctl.c, shared
 * with fw/twister.c), how each one reads, its description, list and view fw/e16_info.h's
 * (generated from what host/e16_sim.py's stand-in shows: include/param_info.txt). This is the
 * stand-in's board in C; host/e16_sim.py --board c runs this file on the PC against the E16's own
 * core (e16/core/ui.c), and host/e16_test.py checks it there.
 *
 * What the E16 sends: channel 1 CC i = encoder i turned (64 + steps, accelerated), note i its push,
 * note 16 Shift; channel 2 CC i what a push meant (tap, double tap, long push), CC 16 Shift alone;
 * the HELLO answer. What the board sends: the page (PAGE, CTRL, VALUE), a control's description
 * when it's first touched (DESC), Shift's page (instruments, keep / undo, the pages), lists while a
 * choice turns, ticks (detents, ends), pulses, the modulation's band and dot, the views' content,
 * the beat, notes as flashes.
 *
 * Turning: a continuous control moves 1/200 of its range a step (push + turn a tenth of that, not
 * accelerated), stopping at its detents (3 steps to leave one, 1 fine); a stepped one a state a
 * step, a list with push + turn by group. A tap flips an on / off, a double tap sets the default, a
 * long push pins the control's view (or, on an LFO's destination slot or a route, starts assigning:
 * then turning a target sets the source's amount on it; Shift alone ends it). Shift held shows its
 * page: an instrument, keep, undo or a page picked with a push. */
#include "e16.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../e16/proto.h"
#include "../include/sampler_regs.h"
#include "../include/synth_params.h"
#include "ctl.h"
#include "dmath.h"
#include "e16_board.h"
#include "esplink.h"
#include "mapping.h"
#include "midimap.h"
#include "reverb.h"
#include "scales.h"
#include "slot.h"
#include "synth.h"
#include "synth_ctl.h"

#include "e16_layout.h"
#include "e16_info.h"

#define NINST ((int)(sizeof(g_e16_inst) / sizeof(g_e16_inst[0])))
_Static_assert(NINST == E16_INFO_INSTS, "fw/e16_info.h is for these instruments (host/e16_info_gen.py)");

#define STEP_Q 327.68 /* a plain step of a continuous control: 1/E16_COARSE_STEPS of 65536 */
#define FINE_Q 32.768 /* push + turn */
#define HOLD 3        /* plain steps a detent holds */
#define LN10 2.302585092994046
#define LN2 0.6931471805599453

/* ---- state ------------------------------------------------------------------------------------- */
enum { RB_ROUTES1, RB_ROUTES5, RB_MACROS, RB_SYS }; /* the routes' view's lanes: routes 1-4, 5-8, ... */
static struct {
    int attached, hello;          /* USB: it's there; it answered HELLO (then everything was sent) */
    int inst, page, shift, shift_for;
    int assign;                   /* the source being assigned (SYS_*), 0 none */
    int pinned;                   /* the pinned view, E16_NO_VIEW none */
    uint16_t pressed, desc_due;   /* encoders held; descriptions not sent yet */
    /* the views' contexts: which voice's sample, envelope n and its touched segment, oscillator,
       LFO, the routes' lanes (RB_*), the touched lane (-1 none) and what of it (E16_RP_*) */
    int vx_voice, vx_env, vx_seg, vx_osc, vx_lfo, vx_rbank, vx_lane, vx_part;
    int own, tview;               /* the page's own view; the last touched control's, when */
    uint32_t tview_at, gen_ver, next_gen; /* a generator LFO's view: its trace's version sent, when next */
    uint32_t next_fp;             /* the next encoder's check (fp_check), which */
    int fp_j;
    int sample_pending;           /* the sample view waits for its file: the voice, -1 none */
    uint32_t next_mark, next_plate, next_cut, next_live, hello_at;
    uint32_t step;                /* the 32nd clock */
    int beat_sent;
    uint32_t sent, dropped, rx, errors, held;
    int monitor;
} g_e = {.pinned = E16_NO_VIEW, .own = E16_NO_VIEW, .tview = E16_NO_VIEW, .shift_for = -1, .sample_pending = -1, .vx_env = 1, .vx_seg = 0x7F, .vx_lfo = 1,
         .vx_lane = -1};

static struct {
    int32_t pos, rd;   /* a continuous control's exact position, and the reading it gave then */
    int32_t det;       /* the detent it sits on (-1 none) */
    int16_t push;      /* steps pushed against it */
    int8_t have, fine; /* pos / rd hold; the last turn was fine */
} g_enc[16];

/* the cutter's bar (the shown voice's hits, by 16th) and the harmony's last chords */
static uint8_t g_cells[3][16];
static uint8_t g_route_fresh; /* bit r: route r made here and its amount not turned yet (it leaves 0 at once) */
static int g_bar;
#define SCORE_N (E16_SCORE_CHORDS - 1)
static struct {
    uint8_t n[SCORE_N][E16_SCORE_VOICES], m[SCORE_N];
    int count;
    uint8_t cur[E16_SCORE_VOICES], ncur;
    uint32_t at;              /* when the chord being gathered started */
    char cap[E16_CAPTION_MAX + 1];
} g_sc;

static inline uint32_t ms(void) { return e16b_ms(); }

/* ---- sending ----------------------------------------------------------------------------------- */
/* The extras (playheads, flashes, beats, hits, the modulation's marks, the plate's and the steps'
   updates: each comes again soon) go only while the USB queue keeps room for a page's values
   (fw/usbh.c's queue holds 3 KB; a page switch sends up to ~2 KB): an E16 slow to take them
   holds them back, not the values. */
#define E16_RESERVE 2048
static uint8_t g_tx[256];
static int g_txn, g_txbad, g_extras, g_extra; /* g_extras: what's sent now is extras; g_extra: this one */
static void sx(int cmd) {
    g_tx[0] = 0xF0, g_tx[1] = E16_SX_ID, g_tx[2] = E16_SX_TAG0, g_tx[3] = E16_SX_TAG1, g_tx[4] = (uint8_t)cmd;
    g_txn = 5, g_txbad = 0, g_extra = g_extras;
}
static void b7(int v) {
    if (v < 0 || v > 127)
        g_txbad = 1, v = v < 0 ? 0 : 127;
    if (g_txn < (int)sizeof(g_tx) - 1)
        g_tx[g_txn++] = (uint8_t)v;
    else
        g_txbad = 1;
}
static void b14(int32_t v) {
    v = v < 0 ? 0 : v > 16383 ? 16383 : v;
    b7(v >> 7), b7(v & 127);
}
static void b21(int32_t v) {
    v = v < 0 ? 0 : v > (1 << 21) - 1 ? (1 << 21) - 1 : v;
    b7(v >> 14), b7((v >> 7) & 127), b7(v & 127);
}
static void str(const char* s, int max) {
    int n = 0;
    while (s && s[n] && n < max)
        ++n;
    b7(n);
    for (int i = 0; i < n; ++i)
        b7(s[i] >= 32 && s[i] <= 126 ? s[i] : '?');
}
/* What the E16 holds of each encoder on the page: a fingerprint of the last CTRL, VALUE, PULSE,
   BAND and DESC it took (a BAND off counts as none: PAGE clears it). A dry run fingerprints what
   would be sent now instead of sending it: e16_poll checks an encoder at a time (fp_check) and sends
   again what isn't so any more, whatever moved it (a control it depends on, the Twister, MIDI, a
   message the link dropped). */
enum { FP_CTRL, FP_VALUE, FP_PULSE, FP_BAND, FP_DESC, FP_N };
static uint32_t g_fp[16][FP_N], g_fpdry[16][FP_N];
static int g_dry;
static int fp_kind(int cmd) {
    switch (cmd) {
    case E16_CTRL: return FP_CTRL;
    case E16_VALUE: return FP_VALUE;
    case E16_PULSE: return FP_PULSE;
    case E16_BAND: return FP_BAND;
    case E16_DESC: return FP_DESC;
    default: return -1;
    }
}
static void end(void) {
    g_tx[g_txn++] = 0xF7;
    const int k = g_txn > 8 && g_tx[5] == 0 && g_tx[6] < 16 ? fp_kind(g_tx[4]) : -1;
    uint32_t h = 0;
    if (k >= 0 && !(k == FP_BAND && g_tx[7] == 0)) {
        h = 2166136261u;
        for (int j = 0; j < g_txn; ++j)
            h = (h ^ g_tx[j]) * 16777619u;
    }
    if (g_dry) {
        if (k >= 0)
            g_fpdry[g_tx[6]][k] = h;
        return;
    }
    if (g_txbad)
        ++g_e.errors;
    if (!g_e.attached)
        return;
    if (g_extra && e16b_room() < E16_RESERVE + g_txn) {
        ++g_e.held;
        return;
    }
    if (e16b_send(g_tx, g_txn)) {
        ++g_e.sent;
        if (k >= 0)
            g_fp[g_tx[6]][k] = h;
    } else
        ++g_e.dropped;
}
static void note(int tenths, const char* text) {
    sx(E16_NOTE), b7(tenths), str(text, E16_NOTE_MAX), end();
}

/* ---- numbers as text (host/e16_sim.py value_text) ------------------------------------------------ */
static int decimals(double res, int cap) { /* the digits that show a change of res */
    if (res <= 0 || res >= 1)
        return 0;
    int d = 0;
    while (res < 1 - 1e-9 && d < cap)
        res *= 10, ++d;
    return d;
}
static int64_t round_ll(double x) { return (int64_t)(x < 0 ? x - 0.5 : x + 0.5); }
static double pow10i(int d) {
    double p = 1;
    while (d-- > 0)
        p *= 10;
    return p;
}
/* x with d decimals; sign: '+' always signed, '-' only when negative */
static char* fixed(char* o, double x, int d, char sign) {
    d = d < 0 ? 0 : d > 6 ? 6 : d;
    const double p = pow10i(d);
    int64_t v = round_ll(x * p);
    if (v < 0)
        *o++ = '-', v = -v;
    else if (sign == '+' && v)
        *o++ = '+';
    const int64_t ip = v / (int64_t)p, fp = v % (int64_t)p;
    o += sprintf(o, "%lu", (unsigned long)ip);
    if (d) {
        char f[12];
        snprintf(f, sizeof(f), "%0*lu", d, (unsigned long)(uint32_t)fp); /* fp < 10^6 */
        *o++ = '.';
        strcpy(o, f);
        o += d;
    }
    *o = 0;
    return o;
}
static double ln10(double x) { return d_log(x) / LN10; }

/* a power of two (or a third of one) as a fraction: 0.125 -> 1/8 */
static void frac_name(char* o, double v, const char* unit) {
    static const int den[] = {1, 2, 3, 4, 6, 8, 12, 16, 24, 32, 48, 64};
    for (unsigned i = 0; i < sizeof(den) / sizeof(den[0]); ++i) {
        const double num = v * den[i];
        const int64_t n = round_ll(num);
        const double err = num - (double)n;
        if ((err < 0 ? -err : err) < 2e-3 * (num > 1 ? num : 1) && n >= 1) {
            if (den[i] == 1)
                sprintf(o, "%ld%s", (long)n, unit);
            else if (den[i] % 3 == 0)
                sprintf(o, "%ld/%dt%s", (long)n, den[i] / 3 * 2, unit);
            else
                sprintf(o, "%ld/%d%s", (long)n, den[i], unit);
            return;
        }
    }
    o = fixed(o, v, 3, '-');
    strcpy(o, unit);
}

static const char* const SHAPES[] = {"sine", "tri", "saw dn", "saw up", "square", "S&H"};
static const char* list_item(int l, int i) {
    const struct e16_list* L = &E16_LISTS[l];
    return L->n ? L->item[i < 0 ? 0 : i >= L->n ? L->n - 1 : i] : "";
}

/* the value x (natural units) as format f reads, with the digits a step of res shows */
static void value_text(char* o, const struct e16_cinfo* in, int fmt, double x, double res, int neg) {
    if (x == 0)
        res = 1;
    char* p = o;
    const int64_t r = round_ll(x);
    switch (fmt) {
    case EF_NNAMED: { /* n(127:no limit): a count with named values */
        const struct e16_list* L = &E16_LISTS[in->list];
        for (int i = 0; i < L->n; ++i)
            if (atol(L->item[i]) == r) {
                strcpy(o, strchr(L->item[i], '=') + 1);
                return;
            }
        sprintf(o, "%ld", (long)r);
        return;
    }
    case EF_CHOICE: case EF_LIST: strcpy(o, list_item(in->list, (int)r)); return;
    case EF_SHAPE: {
        if (x >= SY_GEN_SHAPE - 0.5) {
            int g = (int)round_ll(x) - SY_GEN_SHAPE;
            strcpy(o, list_item(EL_GENS, g > 5 ? 5 : g));
            return;
        }
        const double k = x < 0 ? 0 : x > 5 ? 5 : x;
        const int lo = (int)k;
        if (k - lo < 0.05 || lo == 5)
            strcpy(o, SHAPES[lo]);
        else if (k - lo < 0.95)
            sprintf(o, "%s>%s", SHAPES[lo], SHAPES[lo + 1]);
        else
            strcpy(o, SHAPES[lo + 1]);
        return;
    }
    case EF_ONOFF: strcpy(o, x >= 0.5 ? "on" : "off"); return;
    case EF_PCT: p = fixed(p, x * 100, decimals(res * 100, 2), '-'), strcpy(p, "%"); return;
    case EF_PMPCT: case EF_SLOT_AMT: p = fixed(p, x * 100, decimals(res * 100, 2), '+'), strcpy(p, "%"); return;
    case EF_N: fixed(p, x, 0, neg ? '+' : '-'); return;
    case EF_BEATS: sprintf(o, "%ld beat%s", (long)r, r != 1 ? "s" : ""); return;
    case EF_HZ: p = fixed(p, x, decimals(res, 3), '-'), strcpy(p, " Hz"); return;
    case EF_S:
        if (x < 1)
            p = fixed(p, x * 1000, decimals(res * 1000, 2), '-'), strcpy(p, " ms");
        else
            p = fixed(p, x, decimals(res, 3), '-'), strcpy(p, " s");
        return;
    case EF_ST: case EF_CT: case EF_OCT:
        p = fixed(p, x, decimals(res, 2), neg ? '+' : '-');
        strcpy(p, fmt == EF_ST ? " st" : fmt == EF_CT ? " ct" : " oct");
        return;
    case EF_X: {
        const int d = decimals(res, 3);
        p = fixed(p, x, d > 2 ? d : 2, '-'), strcpy(p, "x");
        return;
    }
    case EF_DB:
        if (x <= -39.95)
            strcpy(o, "-inf dB");
        else
            p = fixed(p, x, decimals(res, 2), '+'), strcpy(p, " dB");
        return;
    case EF_Q: {
        const int d = decimals(res, 3);
        *p++ = 'Q', *p++ = ' ';
        fixed(p, x, d > 2 ? d : 2, '-');
        return;
    }
    case EF_BARS:
        p = fixed(p, x, decimals(res, 3), '-');
        strcpy(p, x >= 1.0005 ? " bars" : " bar");
        return;
    default: fixed(p, x, decimals(res, 3), '-'); return;
    }
}

/* ---- the controls on the page ------------------------------------------------------------------ */
struct ec {
    int i, lp;                    /* the encoder; its place in the instrument's 64 */
    const struct ctl* lay;        /* the layout's */
    const struct e16_cinfo* in;   /* how it reads */
    struct ctl tmp;
    const struct ctl* c;          /* the board's control (a slot with a route: the route's), NULL none */
    int slot;                     /* 1 an LFO's destination slot, 2 its amount */
};

static int npages(int inst) {
    int n = 0;
    for (int p = 0; p < E16_PAGES_MAX; ++p)
        for (int i = 0; i < 16; ++i)
            if (g_e16_inst[inst].layout[16 * p + i].kind != TK_NONE) {
                ++n;
                break;
            }
    return n;
}
static int layout_page(int inst, int page) { /* the shown page's place in the layout (pages with controls) */
    for (int p = 0, k = 0; p < E16_PAGES_MAX; ++p)
        for (int i = 0; i < 16; ++i)
            if (g_e16_inst[inst].layout[16 * p + i].kind != TK_NONE) {
                if (k++ == page)
                    return p;
                break;
            }
    return 0;
}

/* encoder i on the page shown; 0 when it has no control */
static int ctl_at(int i, struct ec* e) {
    memset(e, 0, sizeof(*e));
    e->i = i;
    e->lp = 16 * layout_page(g_e.inst, g_e.page) + i;
    e->lay = &g_e16_inst[g_e.inst].layout[e->lp];
    e->in = e16_info(g_e.inst, e->lp);
    if (!e->in->label || e->lay->kind == TK_NONE)
        return 0;
    if (e->lay->kind == TK_SLOT) {
        if (!synth_present())
            return 0;
        e->slot = e->lay->voice & SLOT_AMT ? 2 : 1;
        e->c = ctl_resolve(e->lay, 0, &e->tmp); /* NULL: an empty slot's amount */
        if (e->c && e->c->kind == TK_SLOT)
            e->c = 0; /* an empty destination: no route yet */
        return 1;
    }
    e->c = ctl_resolve(e->lay, g_e16_inst[g_e.inst].voice, &e->tmp);
    return e->c != 0;
}

/* the cutter's plain CCs (the ESP reads 0..127) that read as an amount are continuous here
   (positions), as the stand-in's; the ones that read as a number step by one */
static int cut_plain(const struct ec* e) {
    const struct ctl* c = e->c;
    return c && c->kind == TK_CUT && ctl_cut_states(c->id) == 128 &&
           (e->in->fmt == EF_PCT || e->in->fmt == EF_PMPCT || e->in->fmt == EF_PLAIN);
}
static int count_of(const struct ec* e) {
    if (e->slot == 1)
        return E16_LISTS[EL_DST].n;
    if (!e->c || cut_plain(e))
        return 0;
    /* as far as there is something to pick (fw/ctl.c ctl_steps: the library's banks and samples, the
       scales, the tunings, the wavetables): a turn stops at the last one, where the board would
       wrap past it to the first; the raw count while the card says none */
    const int n = ctl_steps(e->c);
    if (n && e->in->fmt == EF_LIST && n > E16_LISTS[e->in->list].n) /* a list: no further than its names */
        return E16_LISTS[e->in->list].n;
    return n;
}
static int fmt_of(const struct ec* e) { return e->in->fmt; }

/* the reading: a state, or a position (the cutter's CC as one) */
static int32_t reading(const struct ec* e) {
    if (!e->c)
        return 0;
    if (cut_plain(e))
        return (ctl_cut_cc(e->c->id) * 65536 + 63) / 127;
    return ctl_get(e->c);
}
static int32_t q_of(const struct ec* e) { /* a continuous control's position, the exact one we set if it holds */
    const int32_t rd = reading(e);
    return g_enc[e->i].have && rd == g_enc[e->i].rd ? g_enc[e->i].pos : rd;
}
static int st_of(const struct ec* e) {
    if (e->slot == 1 && !e->c)
        return 0;
    return (int)reading(e);
}

/* natural units: a continuous control at a position, a stepped one at a state */
#define CUT_Q64 ((64 * 65536 + 63) / 127) /* a cutter CC's position at 64 (as fw/ctl.c reads them) */
static double range_at(const struct e16_cinfo* in, double k) {
    k = k < 0 ? 0 : k > 1 ? 1 : k;
    switch (in->curve) {
    case EC_TRI: return k < 0.5 ? in->lo + (in->mid - in->lo) * k * 2 : in->mid + (in->hi - in->mid) * (k - 0.5) * 2;
    case EC_EXP: return in->lo > 0 ? in->lo * d_exp(k * d_log((double)in->hi / in->lo)) : in->lo + k * (in->hi - in->lo);
    case EC_CUBE: return in->lo + (in->hi - in->lo) * k * k * k;
    case EC_LIN: return in->lo + k * (in->hi - in->lo);
    default: return k;
    }
}
static double nat_q(const struct ec* e, int32_t q) {
    const struct ctl* c = e->c;
    q = q < 0 ? 0 : q > 65536 ? 65536 : q;
    switch (c->kind) {
    case TK_SYN: return sy_natural_of(c->id, q);
    case TK_VOICE: return mapping_slot_natural(c->voice, c->id, q);
    case TK_CUT: /* a signed CC (the forecast): its centre where CC 64 is, the ESP's "nothing" */
        if (e->in->curve == EC_TRI)
            return q < CUT_Q64 ? e->in->lo + (e->in->mid - e->in->lo) * q / CUT_Q64
                               : e->in->mid + (e->in->hi - e->in->mid) * (q - CUT_Q64) / (65536 - CUT_Q64);
        return range_at(e->in, q / 65536.0);
    default: return range_at(e->in, q / 65536.0);
    }
}
static double nat_st(const struct ec* e, int st) {
    if (e->c && e->c->kind == TK_SYN) {
        const double lo = sy_natural_of(e->c->id, 0);
        return (double)round_ll(lo) + st;
    }
    return (e->in->curve == EC_NONE ? 0 : (double)round_ll(e->in->lo)) + st;
}
static int can_neg(const struct ec* e) {
    if (e->c && e->c->kind == TK_SYN)
        return sy_natural_of(e->c->id, 0) < 0;
    return (e->in->flags & EI_NEG) != 0;
}
static double natural(const struct ec* e) { return count_of(e) ? nat_st(e, st_of(e)) : nat_q(e, q_of(e)); }

/* an LFO's mode: its shape's list */
static int lfo_of_mode(const struct ec* e) {
    return e->c && e->c->kind == TK_SYN && e->c->id >= SP_LFO1MODE && e->c->id <= SP_LFO4MODE &&
           (e->c->id - SP_LFO1MODE) % 7 == 0 ? 1 + (e->c->id - SP_LFO1MODE) / 7 : 0;
}
static int mode_list(int lfo) { /* lfoNMode's list for its shape now */
    const double x = sy_natural_of(SP_LFO1SHAPE + 7 * (lfo - 1), synth_knob_get(SP_LFO1SHAPE + 7 * (lfo - 1)));
    if (x < SY_GEN_SHAPE - 0.5)
        return EL_LFOMODE;
    int g = (int)round_ll(x) - SY_GEN_SHAPE;
    return EL_GEN0 + (g > 5 ? 5 : g);
}

/* the list's names (0 none): a choice, a firmware list, a sample's or a table's names */
enum { IT_NONE, IT_LIST, IT_SAMPLES, IT_TABLES, IT_SHAPES }; /* IT_SHAPES: an LFO's shapes, then its
                                                                 generators (a continuous control: the
                                                                 menu marks the nearest) */
static int items(const struct ec* e, int* list) {
    *list = 0;
    if (e->slot == 1) {
        *list = EL_DST;
        return IT_LIST;
    }
    if (!e->c)
        return IT_NONE;
    if (lfo_of_mode(e)) {
        *list = mode_list(lfo_of_mode(e));
        return IT_LIST;
    }
    const int f = fmt_of(e);
    if ((f == EF_LIST || f == EF_CHOICE) && count_of(e) >= 2) {
        *list = e->in->list;
        return IT_LIST;
    }
    if (e->c->kind == TK_VOICE && e->c->id == MT_BUFNUM)
        return IT_SAMPLES;
    if (e->c->kind == TK_SYN && (e->c->id == SP_A_TABLE || e->c->id == SP_B_TABLE))
        return IT_TABLES;
    if (f == EF_SHAPE)
        return IT_SHAPES;
    return IT_NONE;
}
static const char* number(int k) { /* a name that isn't there: its number (a few at a time) */
    static char b[4][8];
    static int at;
    char* o = b[at++ & 3];
    snprintf(o, sizeof(b[0]), "%d", k);
    return o;
}
static const char* item(const struct ec* e, int it, int list, int k) {
    if (it == IT_SHAPES) {
        const int ns = E16_LISTS[EL_SHAPES].n;
        return k < 0 ? "" : k < ns ? E16_LISTS[EL_SHAPES].item[k]
               : k - ns < E16_LISTS[EL_GENS].n ? E16_LISTS[EL_GENS].item[k - ns] : "";
    }
    if (it == IT_LIST)
        return k >= 0 && k < E16_LISTS[list].n ? E16_LISTS[list].item[k] : "";
    if (it == IT_SAMPLES) {
        const char* n = e16b_sample_name(e->c->voice, k);
        return n ? n : number(k);
    }
    if (it == IT_TABLES) {
        const int bank = ctl_syn_int(e->c->id == SP_A_TABLE ? SP_A_BANK : SP_B_BANK);
        const char* n = e16b_table_name(bank * 128 + k);
        return n ? n : number(k);
    }
    return "";
}
static int item_count(const struct ec* e, int it, int list) {
    if (it == IT_SHAPES)
        return E16_LISTS[EL_SHAPES].n + E16_LISTS[EL_GENS].n;
    if (it == IT_LIST)
        return list == e->in->list || e->slot == 1 || lfo_of_mode(e) ? (count_of(e) < E16_LISTS[list].n && count_of(e)
                                                                            ? count_of(e) : E16_LISTS[list].n)
                                                                     : E16_LISTS[list].n;
    return count_of(e);
}

/* a sample's or a table's name for the value: without its folder and extension */
static void short_name(char* o, const char* n, int max) {
    const char* s = strrchr(n, '/');
    s = s ? s + 1 : n;
    int k = 0;
    while (s[k] && k < max)
        o[k] = s[k], ++k;
    o[k] = 0;
    char* dot = strrchr(o, '.');
    if (dot && (!strcmp(dot, ".wav") || !strcmp(dot, ".WAV") || !strcmp(dot, ".wtl")))
        *dot = 0;
}

static int detent_list(const struct ec* e, int32_t* det) {
    if (e->c && cut_plain(e) && e->in->curve == EC_TRI) /* a signed CC: its centre, CC 64 */
        return det[0] = CUT_Q64, 1;
    return e->c && !count_of(e) && !cut_plain(e) ? ctl_detents(e->c, det) : 0;
}
static int32_t on_detent(const struct ec* e, int32_t q) { /* the detent q sits on, -1 none */
    int32_t det[CTL_MAXDET];
    const int n = detent_list(e, det);
    for (int k = 0; k < n; ++k)
        if (q - det[k] <= 16 && det[k] - q <= 16)
            return det[k];
    return -1;
}

/* how the value reads (VALUE's text) */
static void text_of(const struct ec* e, char* o) {
    char t[64];
    t[0] = 0;
    if (e->slot && !e->c) {
        strcpy(o, "--");
        return;
    }
    const int n = count_of(e);
    int list;
    const int it = items(e, &list);
    if (lfo_of_mode(e)) {
        const int st = st_of(e);
        strcpy(t, list_item(list, st));
    } else if (n) {
        const int st = st_of(e);
        if (it == IT_SAMPLES || it == IT_TABLES)
            short_name(t, item(e, it, list, st), 40);
        else if (e->slot == 1)
            strcpy(t, list_item(EL_DST, st));
        else
            value_text(t, e->in, fmt_of(e), nat_st(e, st), 1, can_neg(e));
    } else {
        const int32_t q0 = q_of(e), dt = on_detent(e, q0), q = dt >= 0 ? dt : q0; /* on a detent: its value */
        const double x = nat_q(e, q);
        if (dt >= 0 && (e->in->flags & (EI_DET_TEMPO | EI_DET_POW2))) {
            if (e->in->flags & EI_DET_TEMPO) {
                const double whole = g_bpm_milli ? 240000.0 / g_bpm_milli : 2.0;
                frac_name(t, x / whole, "");
                sprintf(t + strlen(t), " %ldms", (long)round_ll(x * 1000));
            } else
                frac_name(t, x, x < 1.5 ? " bar" : " bars");
        } else {
            /* the digits a plain step shows; fine: one 16-bit step; a cutter CC: one CC (7 bits) */
            const int32_t r = cut_plain(e) ? 65536 / 127 : g_enc[e->i].fine ? 1 : (int32_t)(STEP_Q + 0.5);
            double res = nat_q(e, q + r) - x;
            if (res < 0)
                res = -res;
            if (res == 0 || q + r > 65536) {
                res = x - nat_q(e, q - r);
                if (res < 0)
                    res = -res;
            }
            if (fmt_of(e) == EF_DB && e->c->kind == TK_SYN) { /* a gain shown in dB */
                const double g = x > 1e-6 ? x : 1e-6;
                const double db = g > 0.01 ? 20 * ln10(g) : -99;
                double rd = 20 * ln10((g + res) / g);
                value_text(t, e->in, EF_DB, db, rd < 0 ? -rd : rd, 1);
            } else
                value_text(t, e->in, fmt_of(e), x, res, can_neg(e));
        }
    }
    t[E16_TEXT_MAX] = 0;
    strcpy(o, t);
}

static int32_t v14_of(const struct ec* e) {
    if (e->slot && !e->c)
        return e->slot == 1 ? 0 : 8192;
    const int n = count_of(e);
    if (n)
        return n > 1 ? (int32_t)(((int64_t)st_of(e) * 16383 + (n - 1) / 2) / (n - 1)) : 0;
    return (int32_t)(((int64_t)q_of(e) * 16383 + 32768) >> 16);
}
static int vflags_of(const struct ec* e) {
    return e->c && !count_of(e) && on_detent(e, q_of(e)) >= 0 ? E16_V_DETENT : 0;
}

/* names on the grid: an LFO's slot shows its destination */
static void grid_label(char* o, const char* name) { /* host/e16_sim.py grid_label */
    const char* n = name;
    if (!strncmp(n, "harm", 4) && n[4] >= 'A' && n[4] <= 'Z')
        n += 4;
    else if ((!strncmp(n, "lfo", 3) || !strncmp(n, "mod", 3)) && n[3] >= '0' && n[3] <= '9' && n[4] >= 'A' && n[4] <= 'Z')
        n += 4;
    else if ((n[0] == 'a' || n[0] == 'b') && n[1] >= 'A' && n[1] <= 'Z')
        n += 1;
    char w[48];
    int k = 0;
    for (; n[k] && k < 47; ++k)
        w[k] = n[k];
    w[k] = 0;
    if (w[0] >= 'A' && w[0] <= 'Z')
        w[0] = (char)(w[0] - 'A' + 'a');
    if (k <= E16_LABEL_MAX) {
        strcpy(o, w);
        return;
    }
    /* words with the inner vowels left out, then the longest cut until it fits */
    char words[8][24];
    int nw = 0, j = 0;
    for (int a = 0; w[a] && nw < 8;) {
        j = 0;
        if (w[a] >= '0' && w[a] <= '9')
            while (w[a] >= '0' && w[a] <= '9' && j < 23)
                words[nw][j++] = w[a++];
        else if (w[a] >= 'A' && w[a] <= 'Z') {
            words[nw][j++] = w[a++];
            while (w[a] >= 'a' && w[a] <= 'z' && j < 23)
                words[nw][j++] = w[a++];
        } else if (w[a] >= 'a' && w[a] <= 'z')
            while (w[a] >= 'a' && w[a] <= 'z' && j < 23)
                words[nw][j++] = w[a++];
        else {
            ++a;
            if (w[a - 1] == ' ')
                continue;
            words[nw][j++] = w[a - 1];
        }
        words[nw++][j] = 0;
    }
    int total = 0;
    for (int a = 0; a < nw; ++a) {
        char* s = words[a];
        const int len = (int)strlen(s);
        const int alpha = s[0] && !(s[0] >= '0' && s[0] <= '9');
        if (alpha && len > 2) {
            int m = 1;
            for (int b = 1; b < len; ++b)
                if (!strchr("aeiou", s[b]))
                    s[m++] = s[b];
            s[m] = 0;
        }
        total += (int)strlen(s);
    }
    while (total > E16_LABEL_MAX) {
        int best = -1, bl = 0;
        for (int a = 0; a < nw; ++a) {
            const int len = (int)strlen(words[a]);
            if (!(words[a][0] >= '0' && words[a][0] <= '9') && len > bl)
                best = a, bl = len;
        }
        if (best < 0 || bl <= 1)
            break;
        words[best][bl - 1] = 0;
        --total;
    }
    o[0] = 0;
    for (int a = 0; a < nw; ++a)
        strcat(o, words[a]);
    o[E16_LABEL_MAX] = 0;
}

static void label_of(const struct ec* e, char* o) {
    if (e->slot == 1) {
        if (e->c)
            grid_label(o, list_item(EL_DST, st_of(e)));
        else
            strcpy(o, "+dest");
    } else if (e->slot == 2)
        strcpy(o, e->c ? "amt" : "");
    else
        strcpy(o, e->in->label);
}

/* ---- the synth's routes ---------------------------------------------------------------------- */
static uint8_t g_dst_of[SP_NUM]; /* a synth parameter's place in the destinations' list, 0 none */
static void dst_init(void) {
    const struct e16_list* L = &E16_LISTS[EL_DST];
    for (int p = 0; p < SP_NUM; ++p) {
        g_dst_of[p] = 0;
        const char* n = sy_param_name(p);
        for (int k = 1; n && k < L->n; ++k)
            if (!strcmp(L->item[k], n))
                g_dst_of[p] = (uint8_t)k;
    }
}
static int dst_of(const struct ec* e) { /* the control as a mod destination, 0 not one */
    return e->c && e->c->kind == TK_SYN && !e->slot ? g_dst_of[e->c->id] : 0;
}
static double amt_nat(int r) { return sy_natural_of(RT(r, 2), synth_knob_get(RT(r, 2))); }
static int route_of(int src, int dst) { /* the route from src to dst, -1 none */
    for (int r = 0; r < 8; ++r)
        if (ctl_syn_int(RT(r, 0)) == src && ctl_syn_int(RT(r, 1)) == dst)
            return r;
    return -1;
}
static const char* src_name(int s) { return list_item(EL_SRC, s); }
static int inst_named(const char* n);
static const struct e16_cinfo* route_amt_info(int r) { /* route r's amount, as the routes page reads it */
    static int routes = -1;
    if (routes < 0)
        routes = inst_named("synth routes");
    return e16_info(routes, 4 * r + 2);
}

/* ---- a control's messages ---------------------------------------------------------------------- */
static void send_pulse(const struct ec* e);
static void send_band(const struct ec* e, int fresh);

/* LFO n's generator (0..5: its place from SY_GEN_SHAPE), -1 a classic shape */
static int lfo_gen(int n) {
    const double x = sy_natural_of(SP_LFO1SHAPE + 7 * (n - 1), synth_knob_get(SP_LFO1SHAPE + 7 * (n - 1)));
    if (x < SY_GEN_SHAPE - 0.5)
        return -1;
    const int g = (int)round_ll(x) - SY_GEN_SHAPE;
    return g > 5 ? 5 : g;
}
/* an LFO's control whose words change on a generator (EG_*), its LFO in *n; -1 none */
static int gen_part(const struct ec* e, int* n) {
    if (!e->c || e->c->kind != TK_SYN)
        return -1;
    const int p = e->c->id;
    if (p >= SP_LFO1BOUNCE && p <= SP_LFO4BOUNCE)
        return *n = 1 + p - SP_LFO1BOUNCE, EG_BOUNCE;
    if (p < SP_LFO1SHAPE || p > SP_LFO4PHASE)
        return -1;
    *n = 1 + (p - SP_LFO1SHAPE) / 7;
    switch ((p - SP_LFO1SHAPE) % 7) {
    case 1: return EG_RATE;
    case 2: return EG_SYNC;
    case 3: return EG_MODE;
    case 6: return EG_PHASE;
    default: return -1;
    }
}

static const char* desc_of(const struct ec* e, char* buf) {
    if (e->slot) {
        const int n = e->lay->id, k = (e->lay->voice & (SLOT_AMT - 1)) + 1;
        if (e->slot == 1) {
            if (!e->c)
                sprintf(buf, "LFO %d's destination %d: turn to pick one; long push: turn the targets themselves", n, k);
            else
                sprintf(buf, "LFO %d moves %s: turn for another, double tap to remove; long push: assign by turning targets",
                        n, list_item(EL_DST, st_of(e)));
        } else {
            if (!e->c)
                sprintf(buf, "the amount of LFO %d's destination %d: pick the destination first", n, k);
            else {
                const int r = (e->c->id - SP_MOD1SRC) / 3;
                sprintf(buf, "how much LFO %d moves %s, either way", n, list_item(EL_DST, ctl_syn_int(RT(r, 1))));
            }
        }
        return buf;
    }
    const char* d = e->in->desc;
    int ln;
    const int gp = gen_part(e, &ln);
    if (gp >= 0 && lfo_gen(ln) >= 0) /* on a generator: what it does there */
        d = E16_GEN_DESC[gp][lfo_gen(ln)];
    if (!strchr(d, '#'))
        return d;
    /* a family's (env#, mod#): its number from the name (host/e16_info_gen.py checks the rule) */
    const char* n = e->in->name;
    while (*n && (*n < '0' || *n > '9'))
        ++n;
    int k = 0;
    for (; *d && k < E16_DESC_MAX; ++d)
        if (*d != '#')
            buf[k++] = *d;
        else
            for (const char* q = n; *q >= '0' && *q <= '9' && k < E16_DESC_MAX; ++q)
                buf[k++] = *q;
    buf[k] = 0;
    return buf;
}

static int style_of(const struct ec* e) {
    if (e->lay->kind == TK_SLOT)
        return E16_S_PLAIN;
    switch (ctl_type(e->lay->kind, e->lay->id)) {
    case TY_PITCH: return E16_S_DIM;
    case TY_VOLUME: return E16_S_BLINK;
    case TY_TIME: return E16_S_BREATHE;
    default: return E16_S_PLAIN;
    }
}

static void send_value(const struct ec* e) {
    char t[64];
    if (g_e.assign && dst_of(e)) {
        const int r = route_of(g_e.assign, dst_of(e));
        sx(E16_VALUE), b7(0), b7(e->i);
        if (r < 0)
            b14(8192), b7(0), str("--", E16_TEXT_MAX);
        else {
            struct ec a = *e;
            a.tmp = (struct ctl){TK_SYN, (uint8_t)RT(r, 2), 0};
            a.c = &a.tmp;
            a.in = route_amt_info(r);
            text_of(&a, t);
            b14(v14_of(&a)), b7(0), str(t, E16_TEXT_MAX);
        }
        end();
        return;
    }
    text_of(e, t);
    sx(E16_VALUE), b7(0), b7(e->i), b14(v14_of(e)), b7(vflags_of(e)), str(t, E16_TEXT_MAX), end();
}

static void ctl_msgs(const struct ec* e, int fresh) {
    const struct e16_inst* in = &g_e16_inst[g_e.inst];
    int r = in->r, g = in->g, b = in->b;
    int flags = E16_F_ON, style = style_of(e), view = e->in->view;
    const int n = count_of(e);
    int steps = n >= 2 && n <= 127 ? n : 0, list;
    if (e->in->flags & EI_BIPOLAR)
        flags |= E16_F_BIPOLAR;
    if (items(e, &list))
        flags |= E16_F_LIST;
    if (fmt_of(e) == EF_ONOFF)
        flags |= E16_F_SWITCH;
    char lab[E16_LABEL_MAX + 1], d[200];
    label_of(e, lab);
    const char* desc = desc_of(e, d);
    if (g_e.assign) {
        if (dst_of(e)) {
            flags = E16_F_ON | E16_F_BIPOLAR, steps = 0, style = 0;
            r = 107, g = 18, b = 121;
            snprintf(d, sizeof(d), "%s > %s: turn sets the amount, double tap removes it", src_name(g_e.assign), e->in->name);
        } else {
            style = E16_S_DIM;
            snprintf(d, sizeof(d), "not a modulation target of %s", src_name(g_e.assign));
        }
        desc = d;
        view = E16_NO_VIEW;
    }
    sx(E16_CTRL), b7(0), b7(e->i), b7(flags), b7(steps), b7(style), b7(r), b7(g), b7(b), b7(view);
    str(lab, E16_LABEL_MAX), str(e->in->name, E16_NAME_MAX), end();
    send_value(e);
    if (desc && desc[0])
        g_e.desc_due |= (uint16_t)(1u << e->i);
    else
        g_e.desc_due &= (uint16_t)~(1u << e->i);
    send_pulse(e);
    send_band(e, fresh);
}

static void desc_msg(const struct ec* e) {
    char d[200];
    const char* desc = desc_of(e, d);
    if (g_e.assign) {
        if (dst_of(e))
            snprintf(d, sizeof(d), "%s > %s: turn sets the amount, double tap removes it", src_name(g_e.assign), e->in->name);
        else
            snprintf(d, sizeof(d), "not a modulation target of %s", src_name(g_e.assign));
        desc = d;
    }
    sx(E16_DESC), b7(0), b7(e->i), str(desc, E16_DESC_MAX), end();
}
static void send_desc(int i) {
    if (!(g_e.desc_due & (1u << i)))
        return;
    g_e.desc_due &= (uint16_t)~(1u << i);
    struct ec e;
    if (!ctl_at(i, &e) && !(e.lay && e.lay->kind == TK_SLOT && e.in->label))
        return;
    desc_msg(&e);
}

/* encoder j as the E16 holds it against what it would be told now: what differs goes again (a
   description not sent yet goes at the next touch anyway) */
static void fp_check(int j) {
    struct ec e;
    if (!ctl_at(j, &e))
        return;
    const uint16_t due = g_e.desc_due, bit = (uint16_t)(1u << j);
    memset(g_fpdry[j], 0, sizeof(g_fpdry[j]));
    g_dry = 1;
    ctl_msgs(&e, 0);
    if (!(due & bit))
        desc_msg(&e);
    g_dry = 0;
    g_e.desc_due = due;
    const uint32_t* a = g_fp[j];
    const uint32_t* b = g_fpdry[j];
    if (a[FP_CTRL] != b[FP_CTRL]) { /* all of it, its description at the next touch */
        ctl_msgs(&e, 0);
        return;
    }
    if (a[FP_VALUE] != b[FP_VALUE])
        send_value(&e);
    if (a[FP_PULSE] != b[FP_PULSE])
        send_pulse(&e);
    if (a[FP_BAND] != b[FP_BAND])
        send_band(&e, 0);
    if (!(due & bit) && a[FP_DESC] != b[FP_DESC])
        desc_msg(&e);
}

/* ---- pulses: the rings breathe with rates and periods ----------------------------------------- */
static void lfo_period(int n, int* unit, int32_t* per) {
    const double rate = sy_natural_of(SP_LFO1RATE + 7 * (n - 1), synth_knob_get(SP_LFO1RATE + 7 * (n - 1)));
    const int sync = sy_natural_of(SP_LFO1SYNC + 7 * (n - 1), synth_knob_get(SP_LFO1SYNC + 7 * (n - 1))) >= 0.5;
    if (sync) {
        const double l2 = rate > 0 ? d_log(rate) / LN2 : 0;
        const int ex = (int)(l2 + (rate >= 1 ? 0.5 : -0.5));
        double p = E16_PU_BEAT_DIV;
        for (int k = 0; k < ex; ++k)
            p /= 2;
        for (int k = 0; k > ex; --k)
            p *= 2;
        *unit = E16_PU_BEAT, *per = (int32_t)round_ll(p) < 1 ? 1 : (int32_t)round_ll(p);
    } else
        *unit = E16_PU_MS, *per = rate > 0 && 1000 / rate >= 1 ? (int32_t)round_ll(1000 / rate) : 1;
}
static void send_pulse(const struct ec* e) {
    if (!(e->in->flags & EI_PULSE) || !e->c)
        return;
    int shape = E16_W_PULSE, unit = E16_PU_OFF;
    int32_t per = 0;
    const double x = natural(e);
    if (e->c->kind == TK_SYN && e->c->id >= SP_LFO1RATE && e->c->id <= SP_LFO4RATE && (e->c->id - SP_LFO1RATE) % 7 == 0) {
        const int n = 1 + (e->c->id - SP_LFO1RATE) / 7;
        const int sh = (int)round_ll(sy_natural_of(SP_LFO1SHAPE + 7 * (n - 1), synth_knob_get(SP_LFO1SHAPE + 7 * (n - 1))));
        shape = E16_W_SINE + (sh > 5 ? 5 : sh);
        lfo_period(n, &unit, &per);
    } else if (fmt_of(e) == EF_S) {
        unit = x > 0 ? E16_PU_MS : E16_PU_OFF, per = (int32_t)round_ll(x * 1000);
    } else if (fmt_of(e) == EF_BARS) {
        unit = E16_PU_BEAT, per = (int32_t)round_ll(x * 4 * E16_PU_BEAT_DIV);
    } else if (fmt_of(e) == EF_BEATS) {
        unit = E16_PU_BEAT, per = (int32_t)round_ll(x * E16_PU_BEAT_DIV);
    }
    sx(E16_PULSE), b7(0), b7(e->i), b7(shape), b7(unit), b21(per), end();
}

/* ---- the modulation's reach (a band) and the modulated value (a dot) ---------------------------- */
static int routes_into(const struct ec* e, int* src, double* amt) {
    const int di = dst_of(e);
    int n = 0;
    if (!di)
        return 0;
    for (int r = 0; r < 8; ++r) {
        const int s = ctl_syn_int(RT(r, 0));
        const double a = amt_nat(r);
        if (ctl_syn_int(RT(r, 1)) == di && s && (a > 1e-4 || a < -1e-4))
            src[n] = s, amt[n++] = a;
    }
    return n;
}
static void send_band(const struct ec* e, int fresh) {
    int src[8];
    double amt[8];
    const int n = g_e.assign ? 0 : routes_into(e, src, amt);
    if (!n) {
        if (fresh)
            return; /* PAGE cleared it */
        sx(E16_BAND), b7(0), b7(e->i), b7(0), b14(0), b14(0), end();
        sx(E16_MARK), b7(0), b7(e->i), b7(0), b14(0), end();
        return;
    }
    double reach = 0;
    for (int k = 0; k < n; ++k)
        reach += amt[k] < 0 ? -amt[k] : amt[k];
    const int32_t v = v14_of(e), rr = (int32_t)round_ll(reach * 16383);
    sx(E16_BAND), b7(0), b7(e->i), b7(1), b14(v - rr), b14(v + rr), end();
}
static void send_marks(void) {
    if (g_e.assign)
        return;
    for (int i = 0; i < 16; ++i) {
        struct ec e;
        int src[8];
        double amt[8];
        if (!ctl_at(i, &e))
            continue;
        const int n = routes_into(&e, src, amt);
        if (!n)
            continue;
        double m = v14_of(&e);
        for (int k = 0; k < n; ++k)
            m += amt[k] * e16b_source(src[k]) / 65536.0 * 16383;
        sx(E16_MARK), b7(0), b7(i), b7(1), b14((int32_t)round_ll(m)), end();
    }
}

/* ---- views ------------------------------------------------------------------------------------- */
static void send_view(int v);
static int shown_lfo(void) { return g_e.vx_lfo; }

static void view_ctx_for(const struct ec* e, int own) {
    const int v = e->in->view;
    const struct ctl* c = e->c;
    const char* nm = e->in->name;
    if (v == E16V_SAMPLE && c && c->kind == TK_VOICE)
        g_e.vx_voice = c->voice;
    else if (v == E16V_ENV && c) {
        const int p = c->id;
        /* envN A H D S R: SP_ENVnX */
        static const uint8_t env[3][5] = {{SP_ENV1A, SP_ENV1H, SP_ENV1D, SP_ENV1S, SP_ENV1R},
                                          {SP_ENV2A, SP_ENV2H, SP_ENV2D, SP_ENV2S, SP_ENV2R},
                                          {SP_ENV3A, SP_ENV3H, SP_ENV3D, SP_ENV3S, SP_ENV3R}};
        for (int n = 0; n < 3; ++n)
            for (int k = 0; k < 5; ++k)
                if (env[n][k] == p)
                    g_e.vx_env = n + 1, g_e.vx_seg = own ? 0x7F : k;
    } else if (v == E16V_TABLE && c && c->kind == TK_SYN)
        g_e.vx_osc = sy_param_name(c->id) && sy_param_name(c->id)[0] == 'b';
    else if (v == E16V_LFO)
        g_e.vx_lfo = e->lay->kind == TK_SLOT ? e->lay->id : nm[3] >= '1' && nm[3] <= '4' ? nm[3] - '0' : g_e.vx_lfo;
    else if (v == E16V_ROUTES && c && c->kind == TK_SYN) {
        const int p = c->id;
        int lane = -1, part = E16_RP_SRC;
        if (p >= SP_SR1SRC && p <= SP_SR4AMT)
            g_e.vx_rbank = RB_SYS, lane = (p - SP_SR1SRC) / 3, part = (p - SP_SR1SRC) % 3;
        else if (p >= SP_MOD1SRC && p <= SP_MOD8AMT)
            g_e.vx_rbank = (p - SP_MOD1SRC) / 12, lane = (p - SP_MOD1SRC) / 3 % 4, part = (p - SP_MOD1SRC) % 3;
        else if (p >= SP_MACRO1 && p <= SP_MACRO4)
            g_e.vx_rbank = RB_MACROS, lane = p - SP_MACRO1;
        g_e.vx_lane = own ? -1 : lane, g_e.vx_part = part;
    }
}
static void view_for(const struct ec* e) {
    view_ctx_for(e, 0);
    g_e.tview = e->in->view, g_e.tview_at = ms();
    if (e->in->view != E16_NO_VIEW)
        send_view(e->in->view);
}
/* the page's own view: its first control's that has one (a page without: the instrument's first page's) */
static int own_view(void) {
    const int pages[2] = {layout_page(g_e.inst, g_e.page), layout_page(g_e.inst, 0)};
    for (int k = 0; k < 2; ++k)
        for (int i = 0; i < 16; ++i) {
            const int lp = 16 * pages[k] + i;
            const struct e16_cinfo* in = e16_info(g_e.inst, lp);
            if (in->label && in->view != E16_NO_VIEW && g_e16_inst[g_e.inst].layout[lp].kind != TK_NONE) {
                struct ec e;
                memset(&e, 0, sizeof(e));
                e.lp = lp, e.lay = &g_e16_inst[g_e.inst].layout[lp], e.in = in;
                e.c = ctl_resolve(e.lay, g_e16_inst[g_e.inst].voice, &e.tmp);
                view_ctx_for(&e, 1);
                return in->view;
            }
        }
    return E16_NO_VIEW;
}

static int syn_nat100(int p) { return (int)round_ll(sy_natural_of(p, synth_knob_get(p)) * 1000); } /* ms */
static int32_t syn_v14(int p) { return (int32_t)(((int64_t)synth_knob_get(p) * 16383 + 32768) >> 16); }

static void view_sample(void) {
    char name[24], cap[E16_CAPTION_MAX + 8];
    uint8_t cols[128];
    uint16_t tr[E16_VMARKS];
    uint32_t len = 0;
    const int nt = e16b_sample(g_e.vx_voice, name, 14, &len, cols, tr, E16_VMARKS);
    if (nt < 0) { /* not in SDRAM yet: an empty view saying so, the real one when it's there */
        g_e.sample_pending = g_e.vx_voice;
        sx(E16_VIEW), b7(E16V_SAMPLE), b7(E16_K_WAVE), str("loading ...", E16_CAPTION_MAX), b14(128);
        for (int k = 0; k < 128; ++k)
            b7(0);
        end();
        sx(E16_VMARK), b7(E16V_SAMPLE), b7(0), end();
        return;
    }
    g_e.sample_pending = -1;
    char* p = cap;
    p += sprintf(p, "%.13s ", name);
    p = fixed(p, len / 1000.0, 1, '-');
    strcpy(p, "s");
    sx(E16_VIEW), b7(E16V_SAMPLE), b7(E16_K_WAVE), str(cap, E16_CAPTION_MAX), b14(128);
    for (int k = 0; k < 128; ++k)
        b7(cols[k] > 63 ? 63 : cols[k]);
    end();
    sx(E16_VMARK), b7(E16V_SAMPLE), b7(nt);
    for (int k = 0; k < nt; ++k)
        b14(tr[k]);
    end();
}

static void view_env(void) {
    const int n = g_e.vx_env;
    static const uint8_t env[3][5] = {{SP_ENV1A, SP_ENV1H, SP_ENV1D, SP_ENV1S, SP_ENV1R},
                                      {SP_ENV2A, SP_ENV2H, SP_ENV2D, SP_ENV2S, SP_ENV2R},
                                      {SP_ENV3A, SP_ENV3H, SP_ENV3D, SP_ENV3S, SP_ENV3R}};
    const uint8_t* p = env[(n < 1 ? 1 : n > 3 ? 3 : n) - 1];
    char cap[24];
    sprintf(cap, "env %d%s", n, n == 1 ? " (amp)" : "");
    sx(E16_VIEW), b7(E16V_ENV), b7(E16_K_ENV), str(cap, E16_CAPTION_MAX);
    b14(syn_nat100(p[0])), b14(syn_nat100(p[1])), b14(syn_nat100(p[2]));
    b7((int)round_ll(sy_natural_of(p[3], synth_knob_get(p[3])) * 127));
    b14(syn_nat100(p[4])), b7(g_e.vx_seg);
    end();
}

static void view_xy(void) {
    static const char* const types[] = {"LP", "BP", "HP", "notch"};
    static const char* const models[] = {"", "Moog", "TB-303", "LPG"};
    sx(E16_VIEW), b7(E16V_XY), b7(E16_K_XY), b7(0), b14(syn_v14(SP_MORPHX)), b14(syn_v14(SP_MORPHY));
    for (int t = 0; t < 4; ++t) {
        const int model = ctl_syn_int(SP_SLOT1 + (SP_SLOT2 - SP_SLOT1) * t);
        const int ty = ctl_syn_int(SP_SLOT1TYPE + (SP_SLOT2TYPE - SP_SLOT1TYPE) * t);
        str(model == 0 ? types[ty & 3] : models[model > 3 ? 3 : model], 8);
    }
    end();
}

static void view_table(void) {
    char name[24], cap[E16_CAPTION_MAX + 16];
    uint8_t data[128];
    int frame = 0, frames = 0;
    const int o = g_e.vx_osc;
    if (!e16b_table(o, name, 13, &frame, &frames, data)) {
        sprintf(cap, "%c (no table)", o ? 'b' : 'a');
        memset(data, 63, sizeof(data));
    } else
        sprintf(cap, "%c %.12s %d/%d", o ? 'b' : 'a', name, frame + 1, frames);
    sx(E16_VIEW), b7(E16V_TABLE), b7(E16_K_TABLE), str(cap, E16_CAPTION_MAX), b14(128);
    for (int k = 0; k < 128; ++k)
        b7(data[k] > 126 ? 126 : data[k]);
    end();
}

static void view_lfo(void) {
    const int n = shown_lfo(), g = lfo_gen(n);
    int unit;
    int32_t per;
    lfo_period(n, &unit, &per);
    char cap[E16_CAPTION_MAX + 1];
    if (g >= 0)
        snprintf(cap, sizeof(cap), "lfo %d %s", n, list_item(EL_GENS, g));
    else
        sprintf(cap, "lfo %d", n);
    sx(E16_VIEW), b7(E16V_LFO), b7(E16_K_LFO), str(cap, E16_CAPTION_MAX);
    /* the shape knob over its places (E16_LFO_SHAPES), the bounce (a generator's character) */
    b14(syn_v14(SP_LFO1SHAPE + 7 * (n - 1))), b7(unit), b21(per), b14(syn_v14(SP_LFO1BOUNCE + (n - 1)));
    if (g >= 0) { /* a generator: its last steps */
        uint8_t v[E16_GEN_TRACE];
        const int k = e16b_gen_trace(n - 1, v, E16_GEN_TRACE, &g_e.gen_ver);
        b7(k);
        for (int j = 0; j < k; ++j)
            b7(v[j]);
    }
    end();
}
/* the LFO view may be on the screen: pinned, the page's own, or a control's touched lately */
static int lfo_may_show(uint32_t t) {
    return g_e.pinned == E16V_LFO || g_e.own == E16V_LFO ||
           (g_e.tview == E16V_LFO && (g_e.pressed || t - g_e.tview_at < 2000));
}

static void view_harm(void) {
    const int k = g_sc.count < SCORE_N ? g_sc.count : SCORE_N;
    int m = 0;
    for (int c = 0; c < k; ++c)
        if (g_sc.m[c] > m)
            m = g_sc.m[c];
    m = m > E16_SCORE_VOICES ? E16_SCORE_VOICES : m;
    sx(E16_VIEW), b7(E16V_HARM), b7(E16_K_SCORE), str(g_sc.cap, E16_CAPTION_MAX), b7(k), b7(m), b7(0);
    for (int c = 0; c < k; ++c) {
        const int at = (g_sc.count - k + c) % SCORE_N;
        for (int j = 0; j < m; ++j)
            b7(j < g_sc.m[at] ? g_sc.n[at][j] : 0);
    }
    end();
}

static int cut_voice(void) { /* whose bar the cutter view shows: the first voice its cutter plays, else the drums */
    for (int v = 0; v < 3; ++v)
        if (g_cutter_on[v])
            return v;
    return 0;
}
static void view_cut(void) {
    const int ph = ctl_cut_reads(25, ctl_cut_cc(25)) + 1, v = cut_voice();
    const int more = g_cutter_on[0] + g_cutter_on[1] + g_cutter_on[2] - 1;
    char cap[48];
    const int n = snprintf(cap, sizeof(cap), "%s bar %d/%d", v == 0 ? "drums" : v == 1 ? "mel1" : "mel2",
                           g_bar % ph + 1, ph);
    if (more > 0 && n > 0 && n < (int)sizeof(cap))
        snprintf(cap + n, sizeof(cap) - (size_t)n, " +%d", more);
    sx(E16_VIEW), b7(E16V_CUT), b7(E16_K_STEPS), str(cap, E16_CAPTION_MAX), b7(16), b7(4);
    for (int k = 0; k < 16; ++k)
        b7(g_cells[v][k]);
    end();
}

static void view_plate(void) {
    uint32_t rails[16], lo = 0, hi = 0;
    e16b_plate(rails, &lo, &hi);
    uint64_t sum = 0;
    for (int r = 0; r < 16; ++r)
        sum += rails[r];
    char cap[E16_CAPTION_MAX + 16], *p = cap;
    p += sprintf(p, "T60 ");
    p = lo >= 1000 ? fixed(p, lo / 1000.0, 1, '-') : p + sprintf(p, "%lu", (unsigned long)lo);
    p += sprintf(p, lo >= 1000 ? "s/" : "ms/");
    p = hi >= 1000 ? fixed(p, hi / 1000.0, 1, '-') : p + sprintf(p, "%lu", (unsigned long)hi);
    p += sprintf(p, hi >= 1000 ? "s " : "ms ");
    sprintf(p, "%lums", (unsigned long)((sum / 16 + (24u << 20)) / (48u << 20))); /* the rails' mean, rounded */
    sx(E16_VIEW), b7(E16V_PLATE), b7(E16_K_PLATE), str(cap, E16_CAPTION_MAX), b14((int32_t)(lo / 4)), b14((int32_t)(hi / 4));
    b7((int)((reverb_knob_q16_value(RK_SHIMMER) * 127 + 32768) >> 16));
    for (int r = 0; r < 16; ++r)
        b14((int32_t)(rails[r] >> 22) < 1 ? 1 : (int32_t)(rails[r] >> 22));
    end();
}

/* ---- the routes as lanes (E16_K_ROUTES): routes 1-4, 5-8, the macros, the system routes ------- */
struct lane {
    int src;         /* the source to read (SYS_*), 0 none */
    int dst, neg, off; /* a destination; the amount below 0 (the trace upside down), at 0 */
    double amt;
    char s[E16_RL_SRC_MAX + 1], a[E16_RL_AMT_MAX + 1], d[E16_RL_DST_MAX + 1];
};
static int sys_source(int s) { return s <= 0 ? 0 : s <= 4 ? SYS_LFO1 + s - 1 : SYS_MACRO1 + s - 5; } /* SR_SOURCES */
static void lane_text(char* out, int max, const char* s) { snprintf(out, (size_t)max + 1, "%s", s); }
/* lane k of a bank (host/e16_sim.py Board.lane): what it reads, where it goes, how much; its
   texts too when asked (the view, not the live readings) */
static void lane_of(int bank, int k, struct lane* L, int texts) {
    memset(L, 0, sizeof(*L));
    int ps = -1, sl = EL_SRC_SHORT, dl = EL_DST_SHORT, more = 0, s = 0;
    if (bank == RB_SYS)
        ps = SP_SR1SRC + 3 * k, sl = EL_SYSSRC_SHORT, dl = EL_SYSDST_SHORT;
    else if (bank != RB_MACROS)
        ps = RT(4 * bank + k, 0);
    if (ps >= 0) {
        s = ctl_syn_int(ps);
        L->src = bank == RB_SYS ? sys_source(s) : s, L->dst = ctl_syn_int(ps + 1);
        L->amt = sy_natural_of(ps + 2, synth_knob_get(ps + 2));
    } else { /* macro k: what it moves (the synth's routes first, then the system's) */
        L->src = s = SYS_MACRO1 + k;
        for (int r = 0; r < 12; ++r) {
            const int sys = r >= 8, p = sys ? SP_SR1SRC + 3 * (r - 8) : RT(r, 0);
            const int rs = ctl_syn_int(p), d = ctl_syn_int(p + 1);
            if ((sys ? sys_source(rs) : rs) != L->src || !d)
                continue;
            if (L->dst) {
                ++more;
                continue;
            }
            L->dst = d, L->amt = sy_natural_of(p + 2, synth_knob_get(p + 2)), dl = sys ? EL_SYSDST_SHORT : EL_DST_SHORT;
        }
    }
    const int pct = (int)round_ll(L->amt * 100);
    L->neg = pct < 0, L->off = !pct;
    if (!texts)
        return;
    lane_text(L->s, E16_RL_SRC_MAX, list_item(sl, s));
    lane_text(L->d, E16_RL_DST_MAX, list_item(dl, L->dst));
    if (more) { /* cutoff+2 */
        char m[8];
        const int n = sprintf(m, "+%d", more), at = (int)strlen(L->d);
        snprintf(L->d + (at > E16_RL_DST_MAX - n ? E16_RL_DST_MAX - n : at), (size_t)n + 1, "%s", m);
    }
    if (pct)
        sprintf(L->a, "%+d", pct);
    else
        strcpy(L->a, "0");
}
static int lane_uni(int src) { return src < SYS_LFO1 || src > SYS_LFO4; } /* 0..1, the LFOs -1..1 */
static int lane_rest(const struct lane* L) { return lane_uni(L->src) ? (L->neg ? 126 : 0) : 63; }
static int lane_pos(const struct lane* L) { /* the source now, 0..126 up the lane */
    const int32_t v = e16b_source(L->src);
    int y = lane_uni(L->src) ? (int)(((int64_t)v * 126 + 32768) >> 16) : 63 + (int)(((int64_t)v * 63 + 32768) >> 16);
    y = y < 0 ? 0 : y > 126 ? 126 : y;
    return L->neg ? 126 - y : y;
}
static void view_routes(void) {
    sx(E16_VIEW), b7(E16V_ROUTES), b7(E16_K_ROUTES), str("", E16_CAPTION_MAX), b7(E16_ROUTE_LANES);
    b7(g_e.vx_lane < 0 ? 127 : g_e.vx_lane), b7(g_e.vx_part);
    for (int k = 0; k < E16_ROUTE_LANES; ++k) {
        struct lane L;
        lane_of(g_e.vx_rbank, k, &L, 1);
        b7((L.src ? E16_RL_SRC : 0) | (L.dst ? E16_RL_DST : 0) | (L.off ? E16_RL_OFF : 0)), b7(lane_rest(&L));
        str(L.s, E16_RL_SRC_MAX), str(L.a, E16_RL_AMT_MAX), str(L.d, E16_RL_DST_MAX);
    }
    end();
}
/* The lanes live: the sources read every LIVE_READ ms, the spans sent every LIVE_SEND (VLIVE).
   Light: what each lane reads is looked up once a send, a reading is the 4 sources' values
   (integer); and only while an E16 is attached and the routes' view may show. Readings between
   the sends keep a fast LFO honest: a band, not a slow wave that isn't there. */
#define LIVE_READ 5
#define LIVE_SEND 40
static struct {
    uint32_t at;
    int n;
    struct lane L[E16_ROUTE_LANES];
    uint8_t lo[E16_ROUTE_LANES], hi[E16_ROUTE_LANES];
} g_lv;
static void live_read(uint32_t t) {
    if (g_lv.n && t - g_lv.at < LIVE_READ)
        return;
    if (!g_lv.n) /* a new span: the lanes as they are now */
        for (int k = 0; k < E16_ROUTE_LANES; ++k)
            lane_of(g_e.vx_rbank, k, &g_lv.L[k], 0);
    g_lv.at = t;
    for (int k = 0; k < E16_ROUTE_LANES; ++k) {
        const int y = g_lv.L[k].src ? lane_pos(&g_lv.L[k]) : 63;
        if (!g_lv.n || y < g_lv.lo[k])
            g_lv.lo[k] = (uint8_t)y;
        if (!g_lv.n || y > g_lv.hi[k])
            g_lv.hi[k] = (uint8_t)y;
    }
    ++g_lv.n;
}
static void send_live(void) {
    sx(E16_VLIVE), b7(E16V_ROUTES), b7(E16_ROUTE_LANES);
    for (int k = 0; k < E16_ROUTE_LANES; ++k)
        b7(g_lv.lo[k]), b7(g_lv.hi[k]);
    end();
    g_lv.n = 0;
}

static void send_view(int v) {
    switch (v) {
    case E16V_SAMPLE: view_sample(); break;
    case E16V_ENV: view_env(); break;
    case E16V_XY: view_xy(); break;
    case E16V_TABLE: view_table(); break;
    case E16V_LFO: view_lfo(); break;
    case E16V_HARM: view_harm(); break;
    case E16V_CUT: view_cut(); break;
    case E16V_PLATE: view_plate(); break;
    case E16V_ROUTES: view_routes(); break;
    default: break;
    }
}

static int inst_named(const char* n) {
    for (int k = 0; k < NINST; ++k)
        if (!strcmp(g_e16_inst[k].name, n))
            return k;
    return -1;
}
static int view_shown(int v) { /* the page's own view or the pinned one is v */
    if (g_e.pinned == v)
        return 1;
    static const char* const own[E16V_NUM] = {0, 0, 0, 0, 0, "harmony", "cutter", "reverb", "synth routes"};
    return own[v] && g_e.inst == inst_named(own[v]);
}

/* ---- the page and Shift's page --------------------------------------------------------------- */
static void send_title(void) {
    char t[40];
    if (g_e.assign) {
        snprintf(t, sizeof(t), "%s > turn targets", src_name(g_e.assign));
        sx(E16_TITLE), b7(0), b7(E16_TT_INVERT), str(t, E16_TITLE_MAX), end();
    } else
        sx(E16_TITLE), b7(0), b7(0), b7(0), end();
}

static void send_shift_page(int full) {
    const int np = npages(g_e.inst);
    if (!full) {
        for (int k = 0; k < NINST && k < 10; ++k) {
            const int cur = k == g_e.inst;
            sx(E16_VALUE), b7(1), b7(k), b14(cur ? 16383 : 0), b7(0), str(cur ? "playing" : "", 12), end();
        }
        for (int p = 0; p < np; ++p) {
            const int cur = p == g_e.page;
            sx(E16_VALUE), b7(1), b7(12 + p), b14(cur ? 16383 : 0), b7(0), str(cur ? "showing" : "", 12), end();
        }
        return;
    }
    g_e.shift_for = g_e.inst;
    char t[40], *p = t;
    p = fixed(p, g_bpm_milli / 1000.0, 1, '-');
    strcpy(p, " bpm | instruments");
    sx(E16_PAGE), b7(1), b7(90), b7(90), b7(90), str(t, E16_TITLE_MAX), end();
    for (int k = 0; k < NINST && k < 10; ++k) {
        const struct e16_inst* in = &g_e16_inst[k];
        const char* n = !strncmp(in->name, "synth ", 6) ? in->name + 6 : in->name;
        char lab[E16_LABEL_MAX + 1];
        grid_label(lab, n);
        if (!strcmp(n, "filter+env"))
            strcpy(lab, "fltr+n"); /* the stand-in's short() keeps the '+' */
        const int cur = k == g_e.inst;
        sx(E16_CTRL), b7(1), b7(k), b7(E16_F_ON | E16_F_SWITCH), b7(2), b7(0), b7(in->r), b7(in->g), b7(in->b);
        b7(E16_NO_VIEW), str(lab, 6), str(in->name, 20), end();
        sx(E16_VALUE), b7(1), b7(k), b14(cur ? 16383 : 0), b7(0), str(cur ? "playing" : "", 12), end();
    }
    for (int k = 10; k < 12; ++k) {
        const int keep = k == 10;
        sx(E16_CTRL), b7(1), b7(k), b7(E16_F_ON | E16_F_SWITCH), b7(2), b7(0), b7(127), b7(127), b7(127), b7(E16_NO_VIEW);
        str(keep ? "keep" : "undo", 6), str(keep ? "synth keep" : "synth undo", 20), end();
        sx(E16_VALUE), b7(1), b7(k), b14(0), b7(0), str("push", 12), end();
        sx(E16_DESC), b7(1), b7(k);
        str(keep ? "keep: the synth's patch as it is now; undo: back to the last keep" : "the synth's patch back to the last keep",
            E16_DESC_MAX);
        end();
    }
    const struct e16_inst* in = &g_e16_inst[g_e.inst];
    for (int q = 0; q < np; ++q) {
        char lab[16], nm[40];
        snprintf(lab, sizeof(lab), "page %d", q + 1);
        snprintf(nm, sizeof(nm), "%s page %d", in->name, q + 1);
        const int cur = q == g_e.page;
        sx(E16_CTRL), b7(1), b7(12 + q), b7(E16_F_ON | E16_F_SWITCH), b7(2), b7(0), b7(in->r), b7(in->g), b7(in->b);
        b7(E16_NO_VIEW), str(lab, 6), str(nm, 20), end();
        sx(E16_VALUE), b7(1), b7(12 + q), b14(cur ? 16383 : 0), b7(0), str(cur ? "showing" : "", 12), end();
    }
}

static void send_page(void) {
    g_e.desc_due = 0;
    memset(g_fp, 0, sizeof(g_fp)); /* PAGE clears the E16's controls */
    memset(g_enc, 0, sizeof(g_enc));
    const struct e16_inst* in = &g_e16_inst[g_e.inst];
    const int own = own_view();
    g_e.own = own;
    char t[40];
    snprintf(t, sizeof(t), "%s  %d/%d", in->name, g_e.page + 1, npages(g_e.inst));
    sx(E16_PAGE), b7(0), b7(in->r), b7(in->g), b7(in->b), str(t, E16_TITLE_MAX), b7(own), end();
    if (g_e.assign)
        send_title();
    for (int i = 0; i < 16; ++i) {
        struct ec e;
        if (ctl_at(i, &e))
            ctl_msgs(&e, 1);
    }
    if (own != E16_NO_VIEW)
        send_view(own);
    send_shift_page(g_e.shift_for != g_e.inst);
}

static void send_all(void) {
    g_e.shift_for = -1;
    sx(E16_CONFIG), b7(80), b7(2), b7(15), b7(1), end();
    send_page();
    for (int v = 0; v < E16V_NUM; ++v)
        send_view(v);
    sx(E16_SHOW), b7(g_e.pinned), end();
}

/* ---- turning ----------------------------------------------------------------------------------- */
static void tick_msg(int i, int kind) { sx(E16_TICK), b7(0), b7(i), b7(kind), end(); }

static void send_list(const struct ec* e) {
    int list;
    const int it = items(e, &list);
    if (!it)
        return;
    const int n = item_count(e, it, list);
    int sel = st_of(e);
    if (it == IT_SHAPES) { /* the shape its text names first (a crossfade "A>B": A until 0.95 of the
                              way, as value_text's EF_SHAPE); from 5.5 on the generator */
        const double x = sy_natural_of(e->c->id, synth_knob_get(e->c->id));
        int k = x >= 5.5 ? (int)(x + 0.5) : (int)((x < 0 ? 0 : x) + 0.05);
        k = x < 5.5 && k > 5 ? 5 : k;
        sel = k < 0 ? 0 : k > n - 1 ? n - 1 : k;
    }
    int first = sel - 1;
    first = first > n - E16_LIST_ROWS ? n - E16_LIST_ROWS : first;
    first = first < 0 ? 0 : first;
    const int k = n - first < E16_LIST_ROWS ? n - first : E16_LIST_ROWS;
    sx(E16_LIST), b7(0), b7(e->i), b14(sel), b14(n), b14(first), b7(k);
    for (int j = 0; j < k; ++j) {
        char nm[E16_ITEM_MAX + 1];
        if (it == IT_SAMPLES || it == IT_TABLES)
            short_name(nm, item(e, it, list, first + j), E16_ITEM_MAX);
        else {
            strncpy(nm, item(e, it, list, first + j), E16_ITEM_MAX);
            nm[E16_ITEM_MAX] = 0;
        }
        str(nm, E16_ITEM_MAX);
    }
    end();
}

/* where push + turn jumps in a list: the named groups (sources, destinations), else every 8th in a
   long list; a short one steps one by one */
static int group_next(const struct ec* e, int list, int st, int d) {
    const struct e16_list* L = &E16_LISTS[list];
    const int n = count_of(e);
    if (n <= 16 && list != EL_DST && list != EL_SRC && list != EL_SYSSRC && list != EL_SYSDST)
        return st + d; /* a short list without groups: one by one, pushed or not */
    int prev = -1, next = -1;
    for (int k = 0; k < n; ++k) {
        int g;
        const char* nm = k < L->n ? L->item[k] : "";
        if (list == EL_DST)
            g = !strcmp(nm, "volume") || !strcmp(nm, "aLevel") || !strcmp(nm, "bLevel") || !strcmp(nm, "subLevel") ||
                !strcmp(nm, "cutoff");
        else if (list == EL_SRC)
            g = !strcmp(nm, "none") || !strcmp(nm, "env1") || !strcmp(nm, "lfo1") || !strcmp(nm, "vel") ||
                !strcmp(nm, "macro1") || !strcmp(nm, "modwheel");
        else if (list == EL_SYSSRC)
            g = !strcmp(nm, "none") || !strcmp(nm, "lfo1") || !strcmp(nm, "macro1");
        else if (list == EL_SYSDST) {
            const int len = (int)strlen(nm);
            g = !strcmp(nm, "none") || (len > 5 && !strcmp(nm + len - 5, " rate")) || !strcmp(nm, "reverb size") ||
                !strcmp(nm, "cut energy");
        } else
            g = k % 8 == 0;
        if (!g)
            continue;
        if (k < st)
            prev = k;
        if (k > st && next < 0)
            next = k;
    }
    if (d > 0)
        return next >= 0 ? next : n - 1;
    return prev >= 0 ? prev : 0;
}

/* one turn of d steps; returns E16_T_* ticks (bits) */
/* a route's amount (its control), -1 for any other control */
static int amount_route(const struct ec* e) {
    if (!e->c || e->c->kind != TK_SYN || e->c->id < RT(0, 2) || e->c->id > RT(7, 2) || (e->c->id - SP_MOD1SRC) % 3 != 2)
        return -1;
    return (e->c->id - SP_MOD1SRC) / 3;
}

static int turn_ctl(const struct ec* e, int d, int fine) {
    int ev = 0;
    const int n = count_of(e);
    if (n) {
        const int st = st_of(e);
        int list, to;
        if (fine && items(e, &list) == IT_LIST)
            to = group_next(e, list, st, d);
        else
            to = st + d;
        if (to < 0 || to > n - 1)
            ev |= 1 << E16_T_END;
        to = to < 0 ? 0 : to > n - 1 ? n - 1 : to;
        if (to != st)
            ctl_set(e->c, to);
        return ev;
    }
    const int32_t rd = reading(e);
    __typeof__(&g_enc[0]) s = &g_enc[e->i];
    int32_t q;
    if (s->have && rd == s->rd)
        q = s->pos;
    else { /* fresh: on a detent if it sits on one */
        q = rd;
        s->det = on_detent(e, q);
        const int r = amount_route(e);
        if (r >= 0 && (g_route_fresh >> r & 1)) /* a route just made here: its amount leaves 0 at once */
            s->det = -1;
        if (s->det >= 0)
            q = s->det;
        s->push = 0;
    }
    if (s->det >= 0 && q == s->det) {
        s->push = (int16_t)(s->push + d);
        if (s->push < (fine ? 1 : HOLD) && s->push > -(fine ? 1 : HOLD)) {
            s->pos = q, s->rd = rd, s->have = 1; /* the detent holds: the next turn pushes on from here */
            return ev;
        }
        s->det = -1, s->push = 0;
    }
    s->fine = (int8_t)fine;
    const double dq = d * (fine ? FINE_Q : STEP_Q);
    double tq = q + dq;
    int32_t target = (int32_t)round_ll(tq < 0 ? 0 : tq > 65536 ? 65536 : tq);
    int32_t det[CTL_MAXDET];
    const int nd = detent_list(e, det);
    for (int k = 0; k < nd; ++k) {
        const int32_t p = dq > 0 ? det[k] : det[nd - 1 - k];
        if ((dq > 0 && q < p && p <= target) || (dq < 0 && target <= p && p < q)) {
            target = p, s->det = p, s->push = 0;
            ev |= 1 << E16_T_DETENT;
            break;
        }
    }
    if ((target == 0 || target == 65536) && (tq < 0 || tq > 65536))
        ev |= 1 << E16_T_END;
    if (amount_route(e) >= 0 && target != q) /* turned: from now on it holds at 0 as any other */
        g_route_fresh &= (uint8_t)~(1u << amount_route(e));
    if (cut_plain(e)) {
        const int v = (int)((target * 127 + 32768) >> 16);
        esplink_forward_midi((uint8_t)(0xB0 | (mapping_cutter_channel() - 1)), e->c->id, (uint8_t)v);
    } else
        ctl_set(e->c, target);
    s->pos = target;
    s->rd = reading(e);
    s->have = 1;
    return ev;
}

static void refresh_slots(int changed);
static void after_change(const struct ec* e) {
    send_value(e);
    send_pulse(e);
    send_band(e, 0);
    if (e->in->view != E16_NO_VIEW)
        view_for(e);
    const int p = e->c && e->c->kind == TK_SYN ? e->c->id : -1;
    if (p >= SP_LFO1SHAPE && p <= SP_LFO4SYNC + 1 && ((p - SP_LFO1SHAPE) % 7 == 0 || (p - SP_LFO1SYNC) % 7 == 0)) {
        const int n = 1 + (p - SP_LFO1SHAPE) / 7, rate = SP_LFO1RATE + 7 * (n - 1);
        for (int j = 0; j < 16; ++j) { /* the rate's pulse follows its shape and sync */
            struct ec r;
            if (ctl_at(j, &r) && r.c && r.c->kind == TK_SYN && r.c->id == rate)
                send_pulse(&r);
        }
    }
    const int is_route = p >= SP_MOD1SRC && p <= SP_MOD8AMT;
    if (is_route || p >= 0)
        for (int j = 0; j < 16; ++j) { /* the routes' reach on the page */
            struct ec x;
            if (j != e->i && ctl_at(j, &x) && dst_of(&x))
                send_band(&x, 0);
        }
    if (e->slot || is_route)
        refresh_slots(e->slot ? e->i : -1);
    if (e->c && e->c->kind == TK_VOICE && (e->c->id == MT_BANK || e->c->id == MT_BUFNUM)) {
        g_e.vx_voice = e->c->voice;
        send_view(E16V_SAMPLE);
        if (e->c->id == MT_BANK) /* the bank's samples: as many steps as it has */
            for (int j = 0; j < 16; ++j) {
                struct ec t;
                if (ctl_at(j, &t) && t.c && t.c->kind == TK_VOICE && t.c->id == MT_BUFNUM && t.c->voice == e->c->voice)
                    ctl_msgs(&t, 0);
            }
    }
    if (e->slot || is_route || (p >= SP_SR1SRC && p <= SP_SR4AMT))
        send_view(E16V_ROUTES);
    if (p == SP_A_BANK || p == SP_B_BANK)
        for (int j = 0; j < 16; ++j) {
            struct ec t;
            if (ctl_at(j, &t) && t.c && t.c->kind == TK_SYN && t.c->id == (p == SP_A_BANK ? SP_A_TABLE : SP_B_TABLE))
                ctl_msgs(&t, 0);
        }
}

/* the slots on the page shown (a route came, went or moved: their routes shift) */
static void refresh_slots(int changed) {
    for (int j = 0; j < 16; ++j) {
        struct ec x;
        ctl_at(j, &x);
        if (!x.slot)
            continue;
        ctl_msgs(&x, 0);
        if (j == changed && x.slot == 1 && x.c)
            send_desc(j);
    }
}

static void set_route(int r, int src, int dst) {
    ctl_syn_int_set(RT(r, 0), src);
    ctl_syn_int_set(RT(r, 1), dst);
    synth_knob_set(RT(r, 2), sy_default_knob(RT(r, 2)));
    g_route_fresh |= (uint8_t)(1u << r);
    send_view(E16V_ROUTES);
}
static void clear_route(int r) {
    ctl_clear_route(r);
    g_route_fresh &= (uint8_t)~(1u << r);
    send_view(E16V_ROUTES);
}

static int slot_turn(const struct ec* e, int d, int fine) {
    const int n = e->lay->id;
    if (e->slot == 2) {
        if (!e->c) {
            note(10, "pick a destination first");
            return 0;
        }
        return turn_ctl(e, d, fine);
    }
    if (!e->c) { /* an empty slot ("none", the list's start): turned up, a new route from this LFO */
        if (d < 0)
            return 1 << E16_T_END;
        const int r = ctl_free_route();
        if (r < 0) {
            note(15, "all 8 routes in use");
            return 0;
        }
        const int nd = E16_LISTS[EL_DST].n;
        set_route(r, SYS_LFO1 + n - 1, d < 1 ? 1 : d > nd - 1 ? nd - 1 : d);
        return 0;
    }
    const int ev = turn_ctl(e, d, fine);
    const int r = (e->c->id - SP_MOD1SRC) / 3;
    if (ctl_syn_int(RT(r, 1)) == 0) /* turned to none: the route is free again */
        clear_route(r);
    return ev;
}

static void ticks(int i, int ev) {
    if (ev & (1 << E16_T_DETENT))
        tick_msg(i, E16_T_DETENT);
    if (ev & (1 << E16_T_END))
        tick_msg(i, E16_T_END);
}

static void assign_turn(const struct ec* e, int d, int fine) {
    const int di = dst_of(e);
    if (!di) {
        note(10, "not a target; Shift: done");
        return;
    }
    int r = route_of(g_e.assign, di);
    if (r < 0) {
        r = ctl_free_route();
        if (r < 0) {
            note(15, "all 8 routes in use");
            return;
        }
        set_route(r, g_e.assign, di);
        g_enc[e->i].have = 0;
        g_enc[e->i].det = -1;
    }
    struct ec a = *e;
    a.tmp = (struct ctl){TK_SYN, (uint8_t)RT(r, 2), 0};
    a.c = &a.tmp;
    a.in = route_amt_info(r);
    a.slot = 0;
    if (!g_enc[e->i].have) { /* the route's amount moves at once, even from its 0 (no detent hold) */
        g_enc[e->i].pos = reading(&a), g_enc[e->i].rd = reading(&a), g_enc[e->i].have = 1, g_enc[e->i].det = -1;
    }
    ticks(e->i, turn_ctl(&a, d, fine));
    send_value(e);
    send_view(E16V_ROUTES);
}

static void on_turn(int i, int d) {
    struct ec e;
    if (!ctl_at(i, &e) && !e.slot)
        return;
    const int fine = (g_e.pressed >> i) & 1;
    if (g_e.assign) {
        assign_turn(&e, d, fine);
        return;
    }
    const int ev = e.slot ? slot_turn(&e, d, fine) : turn_ctl(&e, d, fine);
    ctl_at(i, &e); /* a slot's route may have come or gone */
    after_change(&e);
    ticks(i, ev);
    int list;
    if (items(&e, &list))
        send_list(&e);
}

/* ---- pushes and gestures -------------------------------------------------------------------- */
static void enter_assign(int src) {
    g_e.assign = src;
    send_page();
    note(20, "Shift alone: done");
}
static void leave_assign(void) {
    g_e.assign = 0;
    send_page();
}
/* the source a long push assigns from: a destination slot's LFO, a route's source (-1 when it has
   none); 0 for any other control */
static int slot_source(const struct ec* e) {
    if (e->slot)
        return SYS_LFO1 + e->lay->id - 1;
    if (e->c && e->c->kind == TK_SYN && e->c->id >= SP_MOD1SRC && e->c->id <= SP_MOD8AMT) {
        const int s = ctl_syn_int(RT((e->c->id - SP_MOD1SRC) / 3, 0));
        return s ? s : -1;
    }
    return 0;
}
static void assign_pick(const struct ec* e) { /* a target pushed: its route from the source, made at 0 */
    if (route_of(g_e.assign, dst_of(e)) < 0) {
        const int r = ctl_free_route();
        if (r < 0) {
            note(15, "all 8 routes in use");
            return;
        }
        set_route(r, g_e.assign, dst_of(e));
    }
    send_value(e);
}

static void pick(int enc) { /* a push while Shift is held */
    if (enc < NINST && enc < 10) {
        g_e.inst = enc, g_e.page = 0;
        send_page();
    } else if (enc == 10) {
        note(15, synth_keep() ? "kept" : "nothing to keep");
    } else if (enc == 11) {
        note(15, synth_undo() ? "undone" : "nothing to undo");
    } else if (enc >= 12 && enc < 12 + npages(g_e.inst)) {
        g_e.page = enc - 12;
        send_page();
    }
}

static void on_gesture(int i, int g) {
    if (i == E16_SHIFT_NOTE) { /* Shift alone: the way back */
        if (g == E16_G_TAP) {
            if (g_e.assign)
                leave_assign();
            else if (g_e.pinned != E16_NO_VIEW) {
                g_e.pinned = E16_NO_VIEW;
                sx(E16_SHOW), b7(g_e.pinned), end();
                note(10, "view unpinned");
            }
        }
        return;
    }
    if (g_e.shift || i >= 16)
        return;
    struct ec e;
    if (!ctl_at(i, &e) && !e.slot)
        return;
    if (g_e.assign && dst_of(&e) && (g == E16_G_TAP || g == E16_G_LONG)) {
        assign_pick(&e);
        return;
    }
    if (g == E16_G_LONG) {
        const int src = slot_source(&e);
        if (g_e.assign)
            leave_assign();
        else if (src > 0)
            enter_assign(src);
        else if (src < 0)
            note(12, "the route has no source");
        else if (e.in->view != E16_NO_VIEW) {
            g_e.pinned = g_e.pinned == e.in->view ? E16_NO_VIEW : e.in->view;
            view_for(&e);
            sx(E16_SHOW), b7(g_e.pinned), end();
            note(15, g_e.pinned != E16_NO_VIEW ? "view pinned; Shift alone: off" : "view unpinned");
        }
        return;
    }
    if (g_e.assign) {
        if (g == E16_G_DOUBLE && dst_of(&e)) {
            const int r = route_of(g_e.assign, dst_of(&e));
            if (r >= 0)
                ctl_clear_route(r), g_route_fresh &= (uint8_t)~(1u << r);
            ctl_msgs(&e, 0);
            char t[40];
            snprintf(t, sizeof(t), "%s > %s: removed", src_name(g_e.assign), e.in->name);
            note(10, t);
            send_view(E16V_ROUTES);
        }
        return;
    }
    if (g == E16_G_TAP && e.c && !e.slot && ctl_states(e.c) == 2) { /* a switch (not a bank of two) */
        ctl_set(e.c, !st_of(&e));
        after_change(&e);
    } else if (g == E16_G_DOUBLE) {
        if (e.slot) {
            if (e.c) {
                const int r = (e.c->id - SP_MOD1SRC) / 3;
                if (e.slot == 1)
                    clear_route(r);
                else
                    synth_knob_set(RT(r, 2), sy_default_knob(RT(r, 2)));
            }
        } else if (!ctl_default(e.lay, e.c) && e.c) {
            /* no default of its own: the stand-in's (a voice's natural default, the range's start, a
               choice's first) */
            if (count_of(&e))
                ctl_set(e.c, 0);
            else if (cut_plain(&e))
                esplink_forward_midi((uint8_t)(0xB0 | (mapping_cutter_channel() - 1)), e.c->id,
                                     (uint8_t)esplink_cutter_default(e.c->id));
            else if (e.c->kind == TK_VOICE) { /* at the range's start: there (1 ms is no Q16 number) */
                const int32_t p = e.in->curve != EC_TRI && e.in->dflt <= e.in->lo
                                      ? 0
                                      : mapping_slot_pos(e.c->voice, e.c->id, (int32_t)round_ll(e.in->dflt * 65536));
                ctl_set(e.c, p < 0 ? 0 : p);
            }
        }
        g_enc[i].have = 0, g_enc[i].fine = 0;
        ctl_at(i, &e);
        if (amount_route(&e) >= 0) /* the amount back to its default: it holds there again */
            g_route_fresh &= (uint8_t)~(1u << amount_route(&e));
        after_change(&e);
        if (e.slot)
            refresh_slots(i);
        tick_msg(i, E16_T_DETENT);
    }
}

/* ---- from the E16 ------------------------------------------------------------------------------ */
void e16_midi(uint8_t st, uint8_t d1, uint8_t d2) {
    ++g_e.rx;
    if (g_e.monitor)
        printf("[e16 %02x %3u %3u]\n", st, d1, d2);
    if (!g_e.hello)
        return;
    const int type = st & 0xF0, ch = st & 15;
    if (type == 0xB0 && ch == 0 && d1 < 16) {
        if (g_e.shift)
            return;
        send_desc(d1);
        on_turn(d1, (int)d2 - 64);
    } else if ((type == 0x90 || type == 0x80) && ch == 0) {
        const int down = type == 0x90 && d2 > 0;
        if (d1 == E16_SHIFT_NOTE)
            g_e.shift = down;
        else if (d1 < 16 && down) {
            g_e.pressed |= (uint16_t)(1u << d1);
            if (g_e.shift)
                pick(d1);
            else {
                send_desc(d1);
                struct ec e;
                if (ctl_at(d1, &e) || e.slot)
                    view_for(&e);
            }
        } else if (d1 < 16)
            g_e.pressed &= (uint16_t)~(1u << d1);
    } else if (type == 0xB0 && ch == 1)
        on_gesture(d1, d2);
}

void e16_sysex(const uint8_t* m, int n) {
    ++g_e.rx;
    if (n > 6 && m[1] == E16_SX_ID && m[2] == E16_SX_TAG0 && m[3] == E16_SX_TAG1 && m[4] == E16_HELLO_REPLY) {
        if (g_e.monitor)
            printf("[e16 hello: protocol %u, firmware %u.%u]\n", m[5], n > 7 ? m[6] : 0, n > 8 ? m[7] : 0);
        if (m[5] != E16_PROTO_VERSION)
            printf("e16: its firmware speaks protocol %u, the board %u: upload build/e16/clono_e16.syx\n", m[5],
                   E16_PROTO_VERSION);
        g_e.hello = 1;
        send_all();
    }
}

static void hello(void) {
    sx(E16_HELLO), b7(E16_PROTO_VERSION), end();
    g_e.hello_at = ms();
}

void e16_attach(int on) {
    g_e.attached = on;
    g_e.hello = 0;
    g_e.shift = 0, g_e.pressed = 0, g_e.assign = 0;
    if (on) {
        static int once;
        if (!once)
            dst_init(), once = 1;
        hello();
    }
}
int e16_attached(void) { return g_e.attached && g_e.hello; }

/* ---- the board's events ------------------------------------------------------------------------ */
void e16_voice_trig(int voice, uint32_t pos_q30, int rate_neg) {
    if (!e16_attached() || voice < 0 || voice > 2)
        return;
    g_extras = 1;
    const int32_t pos14 = (int32_t)(pos_q30 >> 16);
    /* the cutter's view: where in the bar, and whether it played the loop's own 16th or a cut */
    const int k = (int)((g_e.step / 2) % 16);
    const int n16 = (int)slot_sixteenths(voice);
    const int32_t want = n16 > 0 ? (int32_t)(((g_e.step / 2) % (uint32_t)n16) * 16384 / (uint32_t)n16) : pos14;
    const int32_t dd = pos14 > want ? pos14 - want : want - pos14;
    g_cells[voice][k] = dd > 16384 / 64 && dd < 16384 - 16384 / 64 ? 3 : k % 4 == 0 ? 2 : 1;
    if (g_e.vx_voice == voice) {
        sx(E16_VPLAY), b7(E16V_SAMPLE), b14(pos14), b21(0), b7(E16_P_NOTE | (rate_neg ? E16_P_BACK : 0)), end();
    }
    sx(E16_FLASH), b7(1), b7(voice), b7(k % 4 == 0 ? 90 : 50), end();
    if (g_cutter_on[voice])
        sx(E16_FLASH), b7(1), b7(8), b7(40), end();
    if (view_shown(E16V_PLATE)) {
        const int lv = (int)((mapping_slot_get(voice, MT_FXSEND) * 127 + 32768) >> 16) * 7 / 10;
        if (lv >= 1)
            sx(E16_VHIT), b7(E16V_PLATE), b7(lv > 127 ? 127 : lv), end();
    }
    g_extras = 0;
}

static const char* const NOTE_NAMES[] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
static void chord_done(void) { /* the notes gathered: a chord into the score */
    if (!g_sc.ncur)
        return;
    uint8_t* n = g_sc.cur;
    for (int a = 1; a < g_sc.ncur; ++a) /* bass first */
        for (int b = a; b > 0 && n[b] < n[b - 1]; --b) {
            const uint8_t t = n[b];
            n[b] = n[b - 1], n[b - 1] = t;
        }
    const int at = g_sc.count % SCORE_N;
    memcpy(g_sc.n[at], n, g_sc.ncur);
    g_sc.m[at] = g_sc.ncur;
    ++g_sc.count;
    /* the name: the bass's note, a third and a fifth above it if they're there */
    int third = 0, fifth = 0;
    for (int k = 1; k < g_sc.ncur; ++k) {
        const int iv = (n[k] - n[0]) % 12;
        third = third ? third : iv == 3 || iv == 4 ? iv : 0;
        fifth = fifth ? fifth : iv == 6 || iv == 7 || iv == 8 ? iv : 0;
    }
    const char* q = third == 3 && fifth == 6 ? "dim" : third == 4 && fifth == 8 ? "+" : third == 3 ? "m" : "";
    snprintf(g_sc.cap, sizeof(g_sc.cap), "%s%s bass %s%d", NOTE_NAMES[n[0] % 12], q, NOTE_NAMES[n[0] % 12], n[0] / 12 - 1);
    g_sc.ncur = 0;
    send_view(E16V_HARM);
}
void e16_synth_note(int note_, int vel) {
    if (!e16_attached() || !vel)
        return;
    g_extras = 1;
    const uint32_t t = ms();
    if (g_sc.ncur && t - g_sc.at > 30)
        chord_done();
    if (!g_sc.ncur)
        g_sc.at = t;
    if (g_sc.ncur < E16_SCORE_VOICES)
        g_sc.cur[g_sc.ncur++] = (uint8_t)(note_ < 0 ? 0 : note_ > 127 ? 127 : note_);
    for (int enc = 3; enc <= 7; ++enc)
        sx(E16_FLASH), b7(1), b7(enc), b7(45), end();
    if (view_shown(E16V_PLATE)) {
        const int lv = (int)round_ll(127 * sy_natural_of(SP_FXSEND, synth_knob_get(SP_FXSEND)) * 0.5);
        if (lv >= 1)
            sx(E16_VHIT), b7(E16V_PLATE), b7(lv > 127 ? 127 : lv), end();
    }
    g_extras = 0;
}

void e16_tick32(uint32_t step, int playing) {
    if (!e16_attached())
        return;
    g_extras = 1;
    const uint32_t old = g_e.step;
    g_e.step = step;
    if (step / 2 != old / 2) { /* a 16th */
        const int k = (int)((step / 2) % 16);
        if (k % 4 == 0 && playing)
            sx(E16_BEAT), b7(k / 4), end();
        if (k == 0) {
            g_bar = (int)(step / 32);
            if (view_shown(E16V_CUT))
                send_view(E16V_CUT);
            for (int v = 0; v < 3; ++v) /* the new bar starts empty */
                memset(g_cells[v], 0, 16);
        }
    }
    g_extras = 0;
}

/* ---- the main loop ----------------------------------------------------------------------------- */
void e16_poll(void) {
    if (!g_e.attached)
        return;
    const uint32_t t = ms();
    if (!g_e.hello) {
        if (t - g_e.hello_at > 1000) /* it may still be starting: ask again */
            hello();
        return;
    }
    if (g_e.sample_pending >= 0 && g_e.sample_pending == g_e.vx_voice) {
        char n[4];
        uint32_t l;
        uint8_t c[128];
        uint16_t tr[1];
        if (e16b_sample(g_e.vx_voice, n, 4, &l, c, tr, 0) >= 0)
            send_view(E16V_SAMPLE);
    }
    g_extras = 1;
    if (g_sc.ncur && t - g_sc.at > 30)
        chord_done();
    if (t - g_e.next_mark < 0x80000000u) {
        g_e.next_mark = t + 40;
        send_marks();
    }
    if (t - g_e.next_plate < 0x80000000u) {
        g_e.next_plate = t + 100;
        if (view_shown(E16V_PLATE))
            send_view(E16V_PLATE);
    }
    if (t - g_e.next_cut < 0x80000000u) {
        g_e.next_cut = t + 250;
        if (view_shown(E16V_CUT))
            send_view(E16V_CUT);
    }
    if (t - g_e.next_fp < 0x80000000u) { /* an encoder every 5 ms: the page every 80 */
        g_e.next_fp = t + 5;
        fp_check(g_e.fp_j);
        g_e.fp_j = (g_e.fp_j + 1) & 15;
    }
    if (t - g_e.next_gen < 0x80000000u && lfo_may_show(t) && lfo_gen(shown_lfo()) >= 0) {
        uint8_t v[1];
        uint32_t ver;
        e16b_gen_trace(shown_lfo() - 1, v, 0, &ver);
        if (ver != g_e.gen_ver) { /* new steps: the trace again, at most 10 times a second */
            g_e.next_gen = t + 100;
            send_view(E16V_LFO);
        }
    }
    if (view_shown(E16V_ROUTES)) {
        live_read(t);
        if (t - g_e.next_live < 0x80000000u) {
            g_e.next_live = t + LIVE_SEND;
            send_live();
        }
    }
    g_extras = 0;
}

/* ---- the console ------------------------------------------------------------------------------- */
void e16_console(int argc, char** argv) {
    const char* c = argc > 1 ? argv[1] : "";
    if (!strcmp(c, "mon") && argc > 2)
        g_e.monitor = atoi(argv[2]);
    else if (!strcmp(c, "hello"))
        hello();
    else if (!strcmp(c, "inst") && argc > 2) {
        const int k = atoi(argv[2]);
        if (k >= 0 && k < NINST)
            g_e.inst = k, g_e.page = 0;
        if (e16_attached())
            send_page();
    } else if (!strcmp(c, "in") && argc > 4) { /* as if it sent: e16 in <status> <d1> <d2> (hex) */
        e16_midi((uint8_t)strtoul(argv[2], 0, 16), (uint8_t)strtoul(argv[3], 0, 16), (uint8_t)strtoul(argv[4], 0, 16));
        return;
    } else if (*c) {
        printf("e16 | mon <0|1> | hello | inst <n> | in <status> <d1> <d2> (hex, as from it)\n");
        return;
    }
    printf("e16: %s  instrument %d %s page %d/%d  messages in %lu  sent %lu  dropped %lu  extras held %lu  bad bytes %lu%s\n",
           !g_e.attached ? "not attached" : g_e.hello ? "attached, talking" : "attached, waiting for its HELLO",
           g_e.inst, g_e16_inst[g_e.inst].name, g_e.page + 1, npages(g_e.inst), (unsigned long)g_e.rx,
           (unsigned long)g_e.sent, (unsigned long)g_e.dropped, (unsigned long)g_e.held, (unsigned long)g_e.errors,
           g_e.assign ? "  (assigning)" : "");
}
