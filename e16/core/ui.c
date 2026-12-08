/* The E16's side of the link: see ui.h and e16/proto.h.
 *
 * The screen:
 *   upper half    a view, always: the touched control's (the sample, the envelope, the filter's
 *                 XY ...), else the pinned one (SHOW), else the page's own (PAGE). Tags over it,
 *                 inverted: at the top left the page's title (after a page change, while Shift is
 *                 held; a mode's: assign ...) or else the view's caption; at the top right the
 *                 touched control's value; at the foot its description as a ribbon, scrolled once
 *                 when it is first touched, or a status line from the board. While a list control
 *                 turns: its choices around the selected one instead of the view.
 *                 No view at all: the title, the description scrolling and the value, large.
 *   lower half    the 16 labels as the encoders sit, each with its value as a thin bar, the
 *                 touched one inverted; always.
 * Holding Shift shows page 1 (the board fills it: instruments, keep / undo, pages).
 *
 * The rings: the control's colour, a dim track all around and the value lit over it: from the
 * start of the arc, from its middle for a bipolar control, in sections for one with up to 16
 * steps (a switch, off / on: dark / full). Over that: the modulation's reach (a pale band) and the modulated value (a white dot);
 * a white tip on a detent, a flash when one is reached or an end is hit; a pulse with the
 * parameter's own rate or period (an LFO's rate in its shape); while held and turned, a vernier
 * dot for where the value sits inside one plain step; while held still, a fill towards the
 * long push.
 *
 * The pushes are timed here: tap, double tap, long push go to the board on channel 2. */
#include "ui.h"

#include <string.h>

#include "../proto.h"
#include "font.h" /* the SDK's 5x7 font (examples/common), public domain */

/* Where the arc starts on the ring and which way it runs (LED numbers): to check on the unit. */
#define ARC_START 0
#define ARC_DIR 1

#define E16_FW_MAJOR 0 /* this firmware's version, in the HELLO answer */
#define E16_FW_MINOR 2

#define TRACK 14        /* the dim track, of 256 */
#define TRACK_FOCUS 40  /* the touched ring's */
#define ACCEL_STATES 32 /* a choice of up to this many states turns a state a click */
#define QN 48
#define RT_COLS 80      /* a ROUTES lane's trace: the spans kept */
#define RT_NONE 0xFF

/* push timing, ms */
#define TAP_MAX 400     /* a push let go sooner is a tap */
#define DOUBLE_GAP 350  /* a second tap this soon after the first is a double tap */
#define LONG_MS 550     /* held still this long: a long push */
#define LONG_SHOW 180   /* the ring starts filling towards it after this */

/* haptic pulses, ms */
#define BUZZ_DETENT 12
#define BUZZ_END 25
#define BUZZ_LONG 18

struct ctl {
    uint8_t flags, steps, style, r, g, b, view, vflags;
    uint8_t mark_on, band_on, pulse_unit, pulse_shape, tick_kind, flash_lvl;
    uint16_t v, mark, band_lo, band_hi;
    uint32_t pulse_p, tick_ms, flash_ms;
    char label[E16_LABEL_MAX + 1], name[E16_NAME_MAX + 1], text[E16_TEXT_MAX + 1];
    char desc[E16_DESC_MAX + 1];
};
struct page {
    uint8_t set, r, g, b, tflags, view;
    char title[E16_TITLE_MAX + 1], mode[E16_TITLE_MAX + 1];
    struct ctl c[E16_ENCODERS];
};
struct view {
    uint8_t kind, n, b0, b1, b2;               /* n: columns or cells (WAVE / TABLE: 0 is 128) */
    char caption[E16_CAPTION_MAX + 1];
    uint8_t d[E16_VIEW_COLS];                  /* WAVE peaks, TABLE samples, STEPS cells, SCORE
                                                  notes, ROUTES lanes (RL_* below) */
    uint16_t a[5];                             /* ENV times, XY x y, LFO shape, DECAY / PLATE t60s */
    uint16_t rail[E16_PLATE_RAILS];            /* PLATE: the rails' lengths, samples/4 */
    uint32_t p;                                /* LFO period */
    char lab[4][E16_ITEM_MAX + 1];             /* XY corners; TEXT: lab[0] big, lab[1] small */
    uint8_t nmarks, play_fl;
    uint16_t marks[E16_VMARKS], play_pos;
    uint32_t play_p, play_ms;
};
struct list {
    int page, i;
    uint16_t sel, count, first;
    uint8_t k;
    char item[E16_LIST_ROWS][E16_ITEM_MAX + 1];
};
struct hand { /* one encoder's push */
    uint8_t down, turned, long_sent;
    uint32_t down_ms, tap_ms;
};

static struct {
    ui_send_fn send;
    struct page p[E16_PAGES];
    struct view vw[E16_VIEWS];
    struct list ls;
    struct hand h[E16_ENCODERS];
    int usb, hello, shift, shift_used, focus, focus_page, reply, pinned, views;
    uint32_t touch_ms, note_until, beat_ms, beat_len, beat_count, scroll_ms, shift_ms, buzz_until;
    uint32_t title_ms, ribbon_ms; /* the last page change, the description's ribbon's start */
    int ribbon_on;
    int bar_beat; /* the beat in the bar from BEAT, -1 unknown */
    char note[E16_NOTE_MAX + 1];
    uint8_t bright, accel, focus_tenths;
    uint32_t step_ms[E16_ENCODERS];
    int pend[E16_ENCODERS]; /* steps not sent yet */
    uint8_t q[QN][3];       /* notes and gestures waiting, in order */
    int qh, qn;
    struct { /* a ROUTES view's traces (VLIVE): each lane's spans, newest at [head] */
        int8_t id;
        uint8_t head, lo[E16_ROUTE_LANES][RT_COLS], hi[E16_ROUTE_LANES][RT_COLS];
        char src[E16_ROUTE_LANES][E16_RL_SRC_MAX + 1];
    } tr;
} u;

void ui_init(ui_send_fn send) {
    memset(&u, 0, sizeof(u));
    u.tr.id = -1;
    u.send = send;
    u.focus = -1, u.pinned = E16_NO_VIEW, u.views = 1, u.bar_beat = -1, u.ls.page = -1;
    u.bright = 80, u.accel = 2, u.focus_tenths = 15, u.beat_len = 500;
}

static int shown(void) { return u.shift && u.p[1].set; }

static void buzz(uint32_t ms, uint32_t len) {
    if ((int32_t)(ms + len - u.buzz_until) > 0)
        u.buzz_until = ms + len;
}

int ui_haptic(uint32_t ms) { return (int32_t)(u.buzz_until - ms) > 0; }

/* ---- a PLATE view's pulses: a hit enters at junction 0 and runs along the rails ---- */

/* Each pulse runs along one rail at the rail's length (slowed down to be seen: 40 ms of rail
   take a second) and fades with the plate's T60s: its dot with the lows', its trail with the
   highs'. At a junction it goes on into the other three waveguides (the reflection isn't drawn);
   with the pool full, into one of them. A pulse reaching a pickup (junctions 1 and 3) with the
   shimmer up sends a climber upwards. */
#define PULSES 32
#define PL_FLOOR 0.04f
struct pulse {
    uint8_t on, rail; /* on: 1 on a rail, 2 a shimmer climber */
    float f, lo, hi;  /* how far along the rail (0..1); the lows' and the highs' levels */
    float x, y;       /* a climber's place */
};
static struct {
    struct pulse p[PULSES];
    int id;
    uint32_t ms, rng;
} g_pl = {.id = -1, .rng = 0x9E3779B9u};

static uint32_t pl_rand(void) {
    g_pl.rng ^= g_pl.rng << 13;
    g_pl.rng ^= g_pl.rng >> 17;
    g_pl.rng ^= g_pl.rng << 5;
    return g_pl.rng;
}

/* the rail's end: junction J's rails 4J+0 from J^1, 4J+1 from J^2 arrive at J; 4J+2, 4J+3 leave J */
static int rail_to(int r) { return (r & 3) < 2 ? r >> 2 : (r >> 2) ^ ((r & 3) == 2 ? 1 : 2); }

static void pl_spawn(int rail, float lo, float hi, int replace) {
    int k = -1;
    for (int j = 0; j < PULSES && k < 0; ++j)
        if (!g_pl.p[j].on)
            k = j;
    if (k < 0 && replace) { /* full: the weakest gives way to a stronger one */
        for (int j = 0; j < PULSES; ++j)
            if (k < 0 || g_pl.p[j].lo < g_pl.p[k].lo)
                k = j;
        if (g_pl.p[k].lo >= lo)
            return;
    }
    if (k < 0)
        return;
    struct pulse* q = &g_pl.p[k];
    q->on = 1, q->rail = (uint8_t)rail, q->f = 0.f, q->lo = lo, q->hi = hi;
}

static void plate_hit(int id, int lvl, uint32_t ms) {
    if (g_pl.id != id)
        memset(g_pl.p, 0, sizeof(g_pl.p)), g_pl.id = id, g_pl.ms = ms;
    const float a = (float)lvl / 127.f;
    static const uint8_t out0[4] = {2, 3, 4, 9}; /* junction 0's outgoing rails */
    for (int k = 0; k < 4; ++k)
        pl_spawn(out0[k], a, a, 1);
}

/* 2^-x, x >= 0 (no libm): the whole octaves as a division, the rest as a cubic */
static float exp2_neg(float x) {
    if (x > 24.f)
        return 0.f;
    const int i = (int)x;
    const float f = x - (float)i;
    return (1.f - f * (0.6931472f - f * (0.2402265f - f * 0.0555041f))) / (float)(1u << i);
}

/* ---- what the board says ---- */

static int byte(const uint8_t** p, const uint8_t* end) { return *p < end ? *(*p)++ : -1; }

static int v14(const uint8_t** p, const uint8_t* end) {
    const int hi = byte(p, end), lo = byte(p, end);
    return hi < 0 || lo < 0 ? -1 : (hi << 7) | lo;
}

static int32_t v21(const uint8_t** p, const uint8_t* end) {
    const int a = byte(p, end), b = byte(p, end), c = byte(p, end);
    return a < 0 || b < 0 || c < 0 ? -1 : (a << 14) | (b << 7) | c;
}

/* a string into out (max characters); -1 if the message ends inside it; *len its length */
static int str(const uint8_t** p, const uint8_t* end, char* out, int max, int* len) {
    const int n = byte(p, end);
    if (n < 0 || *p + n > end)
        return -1;
    int k = 0;
    for (int j = 0; j < n; ++j) {
        const uint8_t c = (*p)[j];
        if (k < max && c >= 32 && c < 127)
            out[k++] = (char)c;
    }
    out[k] = 0;
    *p += n;
    if (len)
        *len = n;
    return 0;
}

static struct ctl* ctl_at(int page, int i) {
    return page >= 0 && page < E16_PAGES && i >= 0 && i < E16_ENCODERS ? &u.p[page].c[i] : 0;
}

static struct view* view_at(int id) { return id >= 0 && id < E16_VIEWS ? &u.vw[id] : 0; }

/* a ROUTES lane in view.d: its flags, its rest, its three texts */
#define RL_SIZE 24
#define RL_FLAGS 0
#define RL_REST 1
#define RL_SRC 2
#define RL_AMT (RL_SRC + E16_RL_SRC_MAX + 1)
#define RL_DST (RL_AMT + E16_RL_AMT_MAX + 1)
#if RL_DST + E16_RL_DST_MAX + 1 > RL_SIZE || RL_SIZE * E16_ROUTE_LANES > E16_VIEW_COLS
#error "a ROUTES lane doesn't fit"
#endif

/* the traces belong to the view and each lane to its source: a new one starts afresh */
static void trace_follow(int id, const struct view* V) {
    const int fresh = u.tr.id != id;
    u.tr.id = (int8_t)id;
    for (int k = 0; k < E16_ROUTE_LANES; ++k) {
        const char* s = k < V->n ? (const char*)V->d + k * RL_SIZE + RL_SRC : "";
        if (fresh || strcmp(u.tr.src[k], s)) {
            strcpy(u.tr.src[k], s);
            memset(u.tr.lo[k], RT_NONE, RT_COLS), memset(u.tr.hi[k], RT_NONE, RT_COLS);
        }
    }
}

static void rx_view(const uint8_t* p, const uint8_t* end) {
    struct view* V = view_at(byte(&p, end));
    const int kind = byte(&p, end);
    struct view n;
    if (!V || kind < 0)
        return;
    memset(&n, 0, sizeof(n));
    n.kind = (uint8_t)kind;
    if (str(&p, end, n.caption, E16_CAPTION_MAX, 0))
        return;
    switch (kind) {
    case E16_K_WAVE:
    case E16_K_TABLE: {
        const int c = v14(&p, end);
        if (c < 0 || c > E16_VIEW_COLS || p + c > end)
            return;
        n.n = (uint8_t)(c == E16_VIEW_COLS ? 0 : c); /* 0: all 128 */
        memcpy(n.d, p, (size_t)c);
        /* a new sample keeps no marks or playhead of the old one; a table has none */
        break;
    }
    case E16_K_ENV: {
        const int a = v14(&p, end), h = v14(&p, end), d = v14(&p, end), s = byte(&p, end), r = v14(&p, end),
                  seg = byte(&p, end);
        if (seg < 0)
            return;
        n.a[0] = (uint16_t)a, n.a[1] = (uint16_t)h, n.a[2] = (uint16_t)d, n.a[3] = (uint16_t)r;
        n.b0 = (uint8_t)s, n.b1 = (uint8_t)seg;
        break;
    }
    case E16_K_XY: {
        const int x = v14(&p, end), y = v14(&p, end);
        if (y < 0)
            return;
        n.a[0] = (uint16_t)x, n.a[1] = (uint16_t)y;
        for (int k = 0; k < 4; ++k)
            if (str(&p, end, n.lab[k], 8, 0))
                return;
        break;
    }
    case E16_K_STEPS: {
        const int c = byte(&p, end), per = byte(&p, end);
        if (per < 0 || c > 32 || p + c > end)
            return;
        n.n = (uint8_t)c, n.b0 = (uint8_t)(per ? per : 4);
        memcpy(n.d, p, (size_t)c);
        break;
    }
    case E16_K_TEXT:
        if (str(&p, end, n.lab[0], 10, 0) || str(&p, end, n.lab[1], E16_ITEM_MAX, 0))
            return;
        break;
    case E16_K_LFO: {
        const int sh = v14(&p, end), unit = byte(&p, end);
        const int32_t per = v21(&p, end);
        if (per < 0)
            return;
        const int bounce = p < end ? v14(&p, end) : 8192;
        n.a[0] = (uint16_t)sh, n.b0 = (uint8_t)unit, n.p = (uint32_t)per;
        n.a[1] = (uint16_t)(bounce < 0 ? 8192 : bounce);
        const int k = p < end ? byte(&p, end) : 0; /* a generator's last steps */
        if (k > 0 && k <= E16_GEN_TRACE && p + k <= end) {
            n.n = (uint8_t)k;
            for (int j = 0; j < k; ++j)
                n.d[j] = p[j] > 126 ? 126 : p[j];
        }
        break;
    }
    case E16_K_DECAY: {
        const int lo = v14(&p, end), hi = v14(&p, end);
        if (hi < 0)
            return;
        n.a[0] = (uint16_t)lo, n.a[1] = (uint16_t)hi;
        break;
    }
    case E16_K_SCORE: {
        const int c = byte(&p, end), m = byte(&p, end), fl = byte(&p, end);
        if (fl < 0 || c > E16_SCORE_CHORDS || m > E16_SCORE_VOICES || p + c * m > end)
            return;
        n.n = (uint8_t)c, n.b0 = (uint8_t)m, n.b1 = (uint8_t)fl;
        memcpy(n.d, p, (size_t)(c * m));
        break;
    }
    case E16_K_ROUTES: {
        const int k = byte(&p, end), sel = byte(&p, end), part = byte(&p, end);
        if (part < 0 || k > E16_ROUTE_LANES)
            return;
        n.n = (uint8_t)k, n.b0 = (uint8_t)sel, n.b1 = (uint8_t)part;
        for (int j = 0; j < k; ++j) {
            uint8_t* L = n.d + j * RL_SIZE;
            const int fl = byte(&p, end), rest = byte(&p, end);
            if (rest < 0 || str(&p, end, (char*)L + RL_SRC, E16_RL_SRC_MAX, 0) ||
                str(&p, end, (char*)L + RL_AMT, E16_RL_AMT_MAX, 0) || str(&p, end, (char*)L + RL_DST, E16_RL_DST_MAX, 0))
                return;
            L[RL_FLAGS] = (uint8_t)fl, L[RL_REST] = (uint8_t)(rest > 126 ? 126 : rest);
        }
        trace_follow((int)(V - u.vw), &n);
        break;
    }
    case E16_K_PLATE: {
        const int lo = v14(&p, end), hi = v14(&p, end), sh = byte(&p, end);
        if (sh < 0)
            return;
        n.a[0] = (uint16_t)lo, n.a[1] = (uint16_t)hi, n.b0 = (uint8_t)sh;
        for (int r = 0; r < E16_PLATE_RAILS; ++r) {
            const int l = v14(&p, end);
            if (l < 0)
                return;
            n.rail[r] = (uint16_t)(l ? l : 1);
        }
        break;
    }
    default: break;
    }
    if (kind == E16_K_WAVE && V->kind == E16_K_WAVE && !strcmp(V->caption, n.caption)) {
        /* the same sample again (a new overview): its marks and playhead stay */
        n.nmarks = V->nmarks, n.play_fl = V->play_fl, n.play_pos = V->play_pos;
        n.play_p = V->play_p, n.play_ms = V->play_ms;
        memcpy(n.marks, V->marks, sizeof(n.marks));
    }
    *V = n;
}

void ui_rx(const uint8_t* m, int len, uint32_t ms) {
    if (len < E16_SX_HDR + 1 || m[0] != 0xF0 || m[1] != E16_SX_ID || m[2] != E16_SX_TAG0 ||
        m[3] != E16_SX_TAG1 || m[len - 1] != 0xF7)
        return; /* the board's own channel messages mean nothing here */
    const uint8_t *p = m + E16_SX_HDR, *end = m + len - 1;
    switch (m[4]) {
    case E16_HELLO:
        u.hello = 1, u.reply = 1;
        break;
    case E16_PAGE: {
        const int pg = byte(&p, end);
        if (pg < 0 || pg >= E16_PAGES)
            return;
        struct page* P = &u.p[pg];
        const int r = byte(&p, end), g = byte(&p, end), b = byte(&p, end);
        char title[E16_TITLE_MAX + 1];
        if (b < 0 || str(&p, end, title, E16_TITLE_MAX, 0))
            return;
        const int vw = byte(&p, end); /* the page's own view (left out: none) */
        memset(P, 0, sizeof(*P));
        P->set = 1, P->r = (uint8_t)r, P->g = (uint8_t)g, P->b = (uint8_t)b;
        P->view = (uint8_t)(vw < 0 ? E16_NO_VIEW : vw);
        memcpy(P->title, title, sizeof(title));
        if (pg == 0)
            u.title_ms = ms; /* a page change: its title shows for a moment */
        if (u.focus_page == pg)
            u.focus = -1;
        if (u.ls.page == pg)
            u.ls.page = -1;
        break;
    }
    case E16_CTRL: {
        const int pg = byte(&p, end), i = byte(&p, end);
        struct ctl* c = ctl_at(pg, i);
        if (!c)
            return;
        struct ctl n = *c;
        const int fl = byte(&p, end), st = byte(&p, end), sy = byte(&p, end);
        const int r = byte(&p, end), g = byte(&p, end), b = byte(&p, end), vw = byte(&p, end);
        if (vw < 0 || str(&p, end, n.label, E16_LABEL_MAX, 0) || str(&p, end, n.name, E16_NAME_MAX, 0))
            return;
        n.flags = (uint8_t)fl, n.steps = (uint8_t)st, n.style = (uint8_t)sy, n.view = (uint8_t)vw;
        n.r = (uint8_t)r, n.g = (uint8_t)g, n.b = (uint8_t)b;
        *c = n;
        break;
    }
    case E16_VALUE: {
        const int pg = byte(&p, end), i = byte(&p, end);
        struct ctl* c = ctl_at(pg, i);
        const int v = v14(&p, end), vf = byte(&p, end);
        char text[E16_TEXT_MAX + 1];
        int n = 0;
        if (!c || vf < 0 || str(&p, end, text, E16_TEXT_MAX, &n))
            return;
        c->v = (uint16_t)v, c->vflags = (uint8_t)vf;
        if (n)
            memcpy(c->text, text, sizeof(text));
        break;
    }
    case E16_DESC: {
        const int pg = byte(&p, end), i = byte(&p, end);
        struct ctl* c = ctl_at(pg, i);
        if (!c || str(&p, end, c->desc, E16_DESC_MAX, 0))
            return;
        break;
    }
    case E16_NOTE: {
        const int t = byte(&p, end);
        if (t < 0 || str(&p, end, u.note, E16_NOTE_MAX, 0))
            return;
        u.note_until = ms + (uint32_t)t * 100u;
        break;
    }
    case E16_CONFIG: {
        const int br = byte(&p, end), ac = byte(&p, end), fo = byte(&p, end), vw = byte(&p, end);
        if (fo < 0)
            return;
        u.bright = (uint8_t)br, u.accel = (uint8_t)(ac > 3 ? 3 : ac), u.focus_tenths = (uint8_t)fo;
        if (vw >= 0)
            u.views = vw & 1;
        break;
    }
    case E16_BEAT: {
        const uint32_t d = ms - u.beat_ms;
        if (d >= 150 && d <= 2000)
            u.beat_len = d;
        u.beat_ms = ms, ++u.beat_count;
        const int n = byte(&p, end);
        u.bar_beat = n >= 0 ? n : u.bar_beat >= 0 ? (u.bar_beat + 1) & 15 : -1;
        break;
    }
    case E16_MARK: {
        const int pg = byte(&p, end), i = byte(&p, end), on = byte(&p, end);
        struct ctl* c = ctl_at(pg, i);
        const int v = v14(&p, end);
        if (!c || v < 0)
            return;
        c->mark_on = (uint8_t)(on != 0), c->mark = (uint16_t)v;
        break;
    }
    case E16_TICK: {
        const int pg = byte(&p, end), i = byte(&p, end), k = byte(&p, end);
        struct ctl* c = ctl_at(pg, i);
        if (!c || k < 0)
            return;
        c->tick_ms = ms, c->tick_kind = (uint8_t)k;
        buzz(ms, k == E16_T_END ? BUZZ_END : BUZZ_DETENT);
        break;
    }
    case E16_LIST: {
        struct list L;
        L.page = byte(&p, end), L.i = byte(&p, end);
        const int sel = v14(&p, end), cnt = v14(&p, end), first = v14(&p, end), k = byte(&p, end);
        if (!ctl_at(L.page, L.i) || k < 0 || k > E16_LIST_ROWS)
            return;
        L.sel = (uint16_t)sel, L.count = (uint16_t)cnt, L.first = (uint16_t)first, L.k = (uint8_t)k;
        for (int j = 0; j < k; ++j)
            if (str(&p, end, L.item[j], E16_ITEM_MAX, 0))
                return;
        u.ls = L;
        break;
    }
    case E16_TITLE: {
        const int pg = byte(&p, end), fl = byte(&p, end);
        if (pg < 0 || pg >= E16_PAGES || fl < 0)
            return;
        struct page* P = &u.p[pg];
        if (str(&p, end, P->mode, E16_TITLE_MAX, 0))
            return;
        P->tflags = (uint8_t)fl;
        break;
    }
    case E16_PULSE: {
        const int pg = byte(&p, end), i = byte(&p, end), sh = byte(&p, end), unit = byte(&p, end);
        struct ctl* c = ctl_at(pg, i);
        const int32_t per = v21(&p, end);
        if (!c || per < 0)
            return;
        c->pulse_shape = (uint8_t)sh, c->pulse_unit = (uint8_t)unit, c->pulse_p = (uint32_t)per;
        break;
    }
    case E16_BAND: {
        const int pg = byte(&p, end), i = byte(&p, end), on = byte(&p, end);
        struct ctl* c = ctl_at(pg, i);
        const int lo = v14(&p, end), hi = v14(&p, end);
        if (!c || hi < 0)
            return;
        c->band_on = (uint8_t)(on != 0);
        c->band_lo = (uint16_t)(lo < hi ? lo : hi), c->band_hi = (uint16_t)(lo < hi ? hi : lo);
        break;
    }
    case E16_VIEW:
        rx_view(p, end);
        break;
    case E16_VMARK: {
        struct view* V = view_at(byte(&p, end));
        const int n = byte(&p, end);
        if (!V || n < 0 || n > E16_VMARKS)
            return;
        for (int k = 0; k < n; ++k) {
            const int x = v14(&p, end);
            if (x < 0)
                return;
            V->marks[k] = (uint16_t)x;
        }
        V->nmarks = (uint8_t)n;
        break;
    }
    case E16_VPLAY: {
        struct view* V = view_at(byte(&p, end));
        const int pos = v14(&p, end);
        const int32_t per = v21(&p, end);
        const int fl = byte(&p, end);
        if (!V || fl < 0)
            return;
        V->play_pos = (uint16_t)pos, V->play_p = (uint32_t)per, V->play_ms = ms, V->play_fl = (uint8_t)fl;
        break;
    }
    case E16_FLASH: {
        const int pg = byte(&p, end), i = byte(&p, end), lvl = byte(&p, end);
        struct ctl* c = ctl_at(pg, i);
        if (!c || lvl < 0)
            return;
        c->flash_ms = ms, c->flash_lvl = (uint8_t)lvl;
        break;
    }
    case E16_SHOW: {
        const int v = byte(&p, end);
        if (v >= 0)
            u.pinned = v;
        break;
    }
    case E16_VHIT: {
        const int id = byte(&p, end), lvl = byte(&p, end);
        if (view_at(id) && lvl > 0 && u.vw[id].kind == E16_K_PLATE)
            plate_hit(id, lvl, ms);
        break;
    }
    case E16_VLIVE: { /* the lanes' spans: the traces move on a pixel */
        const int id = byte(&p, end), k = byte(&p, end);
        if (!view_at(id) || u.vw[id].kind != E16_K_ROUTES || u.tr.id != id || k < 0 || k > E16_ROUTE_LANES ||
            p + 2 * k > end)
            return;
        u.tr.head = (uint8_t)((u.tr.head + RT_COLS - 1) % RT_COLS);
        for (int j = 0; j < E16_ROUTE_LANES; ++j) {
            const int lo = j < k ? p[2 * j] : RT_NONE, hi = j < k ? p[2 * j + 1] : RT_NONE;
            u.tr.lo[j][u.tr.head] = (uint8_t)(lo > 126 ? RT_NONE : lo);
            u.tr.hi[j][u.tr.head] = (uint8_t)(hi > 126 ? RT_NONE : hi < lo ? lo : hi);
        }
        break;
    }
    default: break;
    }
}

/* ---- what the hands do ---- */

void ui_usb(int connected, uint32_t ms) {
    (void)ms;
    if (connected == u.usb)
        return;
    u.usb = connected;
    if (!connected) { /* the board sends it all again after its HELLO */
        u.hello = 0, u.reply = 0, u.focus = -1, u.qn = 0, u.note_until = 0, u.pinned = E16_NO_VIEW;
        u.ls.page = -1, u.bar_beat = -1;
        memset(u.p, 0, sizeof(u.p));
        memset(u.vw, 0, sizeof(u.vw));
        memset(u.pend, 0, sizeof(u.pend));
        memset(u.h, 0, sizeof(u.h));
    }
}

static void touch(int enc, uint32_t ms) {
    const int again = enc == u.focus && u.focus_page == shown() && ms - u.touch_ms < u.focus_tenths * 100u;
    if (enc != u.focus || u.focus_page != shown())
        u.scroll_ms = ms; /* another control: its line starts from the beginning */
    if (!again) /* a first touch: its description's ribbon, once */
        u.ribbon_on = 1, u.ribbon_ms = ms;
    u.focus = enc, u.focus_page = shown(), u.touch_ms = ms;
    u.note_until = ms; /* the hands moved on: a status line about the last move gives way (the
                          board sends a new one if this move has one) */
}

static void queue(uint8_t a, uint8_t b, uint8_t c) {
    if (u.qn >= QN)
        return;
    uint8_t* e = u.q[(u.qh + u.qn++) % QN];
    e[0] = a, e[1] = b, e[2] = c;
}

static void turns_to_queue(void) { /* before a press, a release or a gesture: the order stays */
    for (int i = 0; i < E16_ENCODERS; ++i)
        while (u.pend[i] && u.qn < QN) {
            const int d = u.pend[i] > 63 ? 63 : u.pend[i] < -63 ? -63 : u.pend[i];
            queue(0xB0, (uint8_t)i, (uint8_t)(64 + d));
            u.pend[i] -= d;
        }
}

static void gesture(int enc, int g) {
    turns_to_queue();
    queue(0xB1, (uint8_t)enc, (uint8_t)g);
}

void ui_turn(int enc, int steps, uint32_t ms) {
    if (enc < 0 || enc >= E16_ENCODERS || !steps)
        return;
    /* acceleration: quick steps count more; none while pushed (the fine steps), none on a short
       choice (up to ACCEL_STATES states: a source, a shape; a click a state, nothing skipped) */
    const uint32_t dt = ms - u.step_ms[enc];
    u.step_ms[enc] = ms;
    static const uint8_t fast[4][3] = {{0, 0, 0}, {0, 0, 20}, {0, 10, 25}, {8, 15, 30}};
    int f = dt < fast[u.accel][0] ? 8 : dt < fast[u.accel][1] ? 4 : dt < fast[u.accel][2] ? 2 : 1;
    const uint8_t states = u.p[shown()].c[enc].steps;
    if (states >= 2 && states <= ACCEL_STATES)
        f = 1;
    if (u.h[enc].down)
        f = 1, u.h[enc].turned = 1;
    int s = u.pend[enc] + steps * f;
    u.pend[enc] = s > 1000 ? 1000 : s < -1000 ? -1000 : s;
    if (u.shift)
        u.shift_used = 1;
    touch(enc, ms);
}

void ui_push(int enc, int down, uint32_t ms) {
    if (enc < 0 || enc >= E16_ENCODERS)
        return;
    struct hand* h = &u.h[enc];
    turns_to_queue();
    if (u.shift)
        u.shift_used = 1;
    if (down) {
        queue(0x90, (uint8_t)enc, 127), touch(enc, ms);
        h->down = 1, h->turned = 0, h->long_sent = 0, h->down_ms = ms;
        return;
    }
    queue(0x80, (uint8_t)enc, 0);
    if (h->down && !h->turned && !h->long_sent && ms - h->down_ms < TAP_MAX) {
        if (h->tap_ms && ms - h->tap_ms < DOUBLE_GAP + TAP_MAX)
            gesture(enc, E16_G_DOUBLE), h->tap_ms = 0;
        else
            gesture(enc, E16_G_TAP), h->tap_ms = ms;
    } else
        h->tap_ms = 0;
    h->down = 0;
}

void ui_shift(int down, uint32_t ms) {
    turns_to_queue();
    if (down)
        u.shift_used = 0, u.shift_ms = ms;
    else if (u.shift && !u.shift_used && ms - u.shift_ms < TAP_MAX)
        queue(0xB1, E16_SHIFT_NOTE, E16_G_TAP); /* Shift alone: the way back (out of a mode) */
    u.shift = down;
    if (down)
        queue(0x90, E16_SHIFT_NOTE, 127);
    else
        queue(0x80, E16_SHIFT_NOTE, 0);
    if (u.shift && u.p[1].set)
        u.focus = -1; /* Shift's page: nothing touched yet */
}

void ui_tick(uint32_t ms) {
    if (!u.usb) {
        u.qn = 0;
        memset(u.pend, 0, sizeof(u.pend));
        return;
    }
    for (int i = 0; i < E16_ENCODERS; ++i) { /* held still long enough: a long push */
        struct hand* h = &u.h[i];
        if (h->down && !h->turned && !h->long_sent && ms - h->down_ms >= LONG_MS) {
            h->long_sent = 1;
            gesture(i, E16_G_LONG);
            buzz(ms, BUZZ_LONG);
            if (u.shift)
                u.shift_used = 1;
        }
    }
    if (u.reply) {
        const uint8_t r[] = {0xF0, E16_SX_ID, E16_SX_TAG0, E16_SX_TAG1, E16_HELLO_REPLY, E16_PROTO_VERSION,
                             E16_FW_MAJOR, E16_FW_MINOR, 0xF7};
        if (!u.send(r, sizeof(r)))
            return;
        u.reply = 0;
    }
    while (u.qn) {
        if (!u.send(u.q[u.qh], 3))
            return;
        u.qh = (u.qh + 1) % QN, --u.qn;
    }
    for (int i = 0; i < E16_ENCODERS; ++i)
        while (u.pend[i]) {
            const int d = u.pend[i] > 63 ? 63 : u.pend[i] < -63 ? -63 : u.pend[i];
            const uint8_t m[3] = {0xB0, (uint8_t)i, (uint8_t)(64 + d)};
            if (!u.send(m, 3))
                return;
            u.pend[i] -= d;
        }
}

/* ---- time ---- */

/* where a pulse or an LFO view is in its cycle, 0..1; the period folded by octaves into
   0.25..4 s (too quick or too slow to see otherwise). Beat units run on the clock. */
static float cycle(int unit, uint32_t per, uint32_t ms, int fold) {
    if (unit == E16_PU_OFF || !per)
        return 0.f;
    const float beat = (float)u.beat_len;
    float P = unit == E16_PU_BEAT ? (float)per * beat / E16_PU_BEAT_DIV : (float)per;
    if (fold) {
        while (P < 250.f)
            P *= 2.f;
        while (P > 4000.f)
            P *= 0.5f;
    }
    float t;
    if (unit == E16_PU_BEAT) {
        float f = (float)(ms - u.beat_ms) / beat;
        f = f > 1.f ? 1.f : f; /* the clock stopped: so does the pulse */
        t = ((float)u.beat_count + f) * beat;
    } else
        t = (float)ms;
    const float c = t / P;
    return c - (float)(int32_t)c;
}

/* an LFO shape at phase x (0..1), 0..1; S&H steps from a hash of the step */
static float shape1(int w, float x, int k) {
    switch (w) {
    case E16_W_SINE: { /* a parabola pair close to a sine, peak at 0.25 */
        const float y = x < 0.5f ? 16.f * x * (0.5f - x) : -16.f * (x - 0.5f) * (1.f - x);
        return 0.5f + 0.5f * y;
    }
    case E16_W_TRI: return x < 0.25f ? 0.5f + 2.f * x : x < 0.75f ? 1.5f - 2.f * x : 2.f * x - 1.5f;
    case E16_W_SAWDN: return 1.f - x;
    case E16_W_SAWUP: return x;
    case E16_W_SQUARE: return x < 0.5f ? 1.f : 0.f;
    case E16_W_SH: {
        uint32_t h = (uint32_t)k * 2654435761u;
        h ^= h >> 15;
        return (float)(h & 255) / 255.f;
    }
    default: return (1.f - x) * (1.f - x) * (1.f - x); /* a pulse: struck, then dying */
    }
}

/* ---- the screen ---- */

typedef uint8_t fb_t[UI_PAGES][UI_WIDTH];

static int text_w(const char* s, int scale) { return (int)strlen(s) * FONT_WIDTH * scale - scale; }

/* bits 0..6 of a font column doubled into 14 of 16 */
static uint16_t tall(uint8_t col) {
    uint16_t w = 0;
    for (int k = 0; k < 8; ++k)
        if (col & (1u << k))
            w |= (uint16_t)(3u << (2 * k));
    return w;
}

/* text on display page pg (two pages at scale 2) from column x, clipped to [x0, x1) */
static void text(fb_t fb, int pg, int x, const char* s, int scale, int x0, int x1) {
    for (; *s; ++s) {
        const char ch = *s >= FONT_FIRST && *s <= FONT_LAST ? *s : '?';
        for (int c = 0; c < FONT_WIDTH; ++c) {
            const uint8_t col = font[ch - FONT_FIRST][c];
            for (int d = 0; d < scale; ++d, ++x) {
                if (x < x0 || x >= x1)
                    continue;
                if (scale == 1)
                    fb[pg][x] |= col;
                else {
                    const uint16_t w = tall(col);
                    fb[pg][x] |= (uint8_t)w;
                    if (pg + 1 < UI_PAGES)
                        fb[pg + 1][x] |= (uint8_t)(w >> 8);
                }
            }
        }
    }
}

static void centred(fb_t fb, int pg, const char* s, int scale) {
    const int w = text_w(s, scale);
    text(fb, pg, w >= UI_WIDTH ? 0 : (UI_WIDTH - w) / 2, s, scale, 0, UI_WIDTH);
}

/* a line on page pg: as it is when it fits, else scrolling round (a pause at the start) */
#define SCROLL_PX_S 40
#define SCROLL_WAIT 900
#define SCROLL_GAP 30
static void scroll(fb_t fb, int pg, const char* s, uint32_t ms) {
    const int w = text_w(s, 1);
    if (w <= UI_WIDTH) {
        text(fb, pg, 0, s, 1, 0, UI_WIDTH);
        return;
    }
    const uint32_t t = ms - u.scroll_ms;
    const int off = t < SCROLL_WAIT ? 0 : (int)((t - SCROLL_WAIT) * SCROLL_PX_S / 1000 % (uint32_t)(w + SCROLL_GAP));
    text(fb, pg, -off, s, 1, 0, UI_WIDTH);
    text(fb, pg, -off + w + SCROLL_GAP, s, 1, 0, UI_WIDTH);
}

/* pixels: x 0..127, y 0..63 */
static void px(fb_t fb, int x, int y) {
    if (x >= 0 && x < UI_WIDTH && y >= 0 && y < UI_PAGES * 8)
        fb[y >> 3][x] |= (uint8_t)(1u << (y & 7));
}
static void pxx(fb_t fb, int x, int y) {
    if (x >= 0 && x < UI_WIDTH && y >= 0 && y < UI_PAGES * 8)
        fb[y >> 3][x] ^= (uint8_t)(1u << (y & 7));
}
static void vline(fb_t fb, int x, int y0, int y1, int every) {
    for (int y = y0; y <= y1; ++y)
        if (!((y - y0) % every))
            px(fb, x, y);
}
static void line(fb_t fb, int x0, int y0, int x1, int y1, int dotted) {
    const int dx = x1 > x0 ? x1 - x0 : x0 - x1, dy = y1 > y0 ? y0 - y1 : y1 - y0;
    const int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
    int err = dx + dy, n = 0;
    for (;;) {
        if (!dotted || !(n++ % dotted))
            px(fb, x0, y0);
        if (x0 == x1 && y0 == y1)
            break;
        const int e2 = 2 * err;
        if (e2 >= dy)
            err += dy, x0 += sx;
        if (e2 <= dx)
            err += dx, y0 += sy;
    }
}
static void clear_box(fb_t fb, int x0, int x1, int pg) {
    for (int x = x0 < 0 ? 0 : x0; x < x1 && x < UI_WIDTH; ++x)
        fb[pg][x] = 0;
}
static void invert_box(fb_t fb, int x0, int x1, int pg) {
    for (int x = x0 < 0 ? 0 : x0; x < x1 && x < UI_WIDTH; ++x)
        fb[pg][x] ^= 0xFF;
}
static void invert_block(fb_t fb, int x0, int x1, int pg) { /* the page's top 7 rows: blocks stacked stay apart */
    for (int x = x0 < 0 ? 0 : x0; x < x1 && x < UI_WIDTH; ++x)
        fb[pg][x] ^= 0x7F;
}

/* a tag: a line of text in a box on display page pg from column x (clipped to [x0, x1)),
   inverted over a view, plain over nothing */
static void tag(fb_t fb, int pg, int x, const char* s, int inv, int x0, int x1) {
    const int w = text_w(s, 1);
    const int a = x - 1 < x0 ? x0 : x - 1, b = x + w + 1 > x1 ? x1 : x + w + 1;
    clear_box(fb, a, b, pg);
    text(fb, pg, x, s, 1, x0, x1);
    if (inv)
        invert_box(fb, a, b, pg);
}

/* The views, in the upper half: y VT..VB; the top row is where the tags go, so most draw their
   content from VC down. */
#define VT 0
#define VC 9
#define VB 31
#define VMID 16

static void draw_wave(fb_t fb, const struct view* V, uint32_t ms) {
    const int n = V->n ? V->n : E16_VIEW_COLS;
    for (int x = 0; x < UI_WIDTH; ++x) {
        const int pk = V->d[x * n / UI_WIDTH], h = pk * 15 / 63;
        vline(fb, x, VMID - h, VMID + h, 1);
    }
    for (int k = 0; k < V->nmarks; ++k) { /* the transients: dotted lines, inverted so they show
                                                 over a loud loop's filled waveform too; a foot */
        const int x = V->marks[k] * UI_WIDTH / 16384;
        for (int y = VC; y < VB - 1; y += 2)
            pxx(fb, x, y);
        px(fb, x, VB - 1), px(fb, x, VB), px(fb, x + 1, VB);
    }
    if (V->play_p || (V->play_fl & E16_P_NOTE)) { /* the playhead, running from the last note */
        int32_t pos = V->play_pos;
        if (V->play_p) {
            const int32_t d = (int32_t)((uint64_t)(ms - V->play_ms) * 16384u / V->play_p);
            pos += V->play_fl & E16_P_BACK ? -d : d;
        }
        const int x = (int)(((pos % 16384) + 16384) % 16384) * UI_WIDTH / 16384;
        for (int y = VT; y <= VB; ++y)
            pxx(fb, x, y);
        if ((V->play_fl & E16_P_NOTE) && ms - V->play_ms < 180) { /* where the note struck */
            const int s = V->play_pos * UI_WIDTH / 16384;
            for (int y = VC; y <= VB; ++y)
                pxx(fb, s - 1, y), pxx(fb, s + 1, y);
        }
    }
}

static void draw_table(fb_t fb, const struct view* V) {
    const int n = V->n ? V->n : E16_VIEW_COLS;
    for (int x = 0; x < UI_WIDTH; x += 2)
        px(fb, x, VMID);
    int py = -1;
    for (int x = 0; x < UI_WIDTH; ++x) {
        const int s = V->d[x * n / UI_WIDTH], y = VT + 1 + (126 - s) * 30 / 126;
        if (py >= 0)
            line(fb, x - 1, py, x, y, 0);
        else
            px(fb, x, y);
        py = y;
    }
}

/* an integer square root, for the envelope's widths */
static int isqrt(uint32_t v) {
    uint32_t r = 0, b = 1u << 30;
    while (b > v)
        b >>= 2;
    while (b) {
        if (v >= r + b)
            v -= r + b, r = (r >> 1) + b;
        else
            r >>= 1;
        b >>= 2;
    }
    return (int)r;
}

static void draw_env(fb_t fb, const struct view* V) {
    /* attack, hold, decay, release share the width by the square root of their times; the
       sustain gets a fixed stretch */
    const int SUS = 22, top = VC, bot = VB;
    int w[4], sum = 0;
    for (int k = 0; k < 4; ++k)
        sum += w[k] = 1 + isqrt(V->a[k]);
    const int avail = UI_WIDTH - 2 - SUS;
    int x[6];
    x[0] = 0;
    for (int k = 0; k < 4; ++k)
        w[k] = w[k] * avail / sum;
    x[1] = x[0] + w[0], x[2] = x[1] + w[1], x[3] = x[2] + w[2], x[4] = x[3] + SUS, x[5] = x[4] + w[3];
    const int sy = bot - V->b0 * (bot - top) / 127;
    const int y[6] = {bot, top, top, sy, sy, bot};
    for (int k = 0; k < 5; ++k) {
        line(fb, x[k], y[k], x[k + 1], y[k + 1], 0);
        if (k == V->b1) /* the touched segment: shaded under it */
            for (int xx = x[k]; xx <= x[k + 1]; xx += 2) {
                const int yl = x[k + 1] == x[k] ? y[k] : y[k] + (y[k + 1] - y[k]) * (xx - x[k]) / (x[k + 1] - x[k]);
                vline(fb, xx, yl + 2, bot, 2);
            }
    }
}

static void draw_xy(fb_t fb, const struct view* V) {
    const int x0 = 48, x1 = 79, y0 = VT, y1 = VB;
    for (int k = x0; k <= x1; k += 2)
        px(fb, k, y0), px(fb, k, y1);
    for (int k = y0; k <= y1; k += 2)
        px(fb, x0, k), px(fb, x1, k);
    const int cx = x0 + V->a[0] * (x1 - x0) / 16383, cy = y1 - V->a[1] * (y1 - y0) / 16383;
    for (int k = x0 + 1; k < x1; k += 3)
        px(fb, k, cy);
    for (int k = y0 + 1; k < y1; k += 3)
        px(fb, cx, k);
    for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx)
            px(fb, cx + dx, cy + dy);
    /* the corners: bottom left, bottom right, top left, top right; on the two middle rows, clear
       of the tags (the top row's and the foot's) */
    text(fb, 2, x0 - 2 - text_w(V->lab[0], 1), V->lab[0], 1, 0, x0 - 1);
    text(fb, 2, x1 + 3, V->lab[1], 1, x1 + 2, UI_WIDTH);
    text(fb, 1, x0 - 2 - text_w(V->lab[2], 1), V->lab[2], 1, 0, x0 - 1);
    text(fb, 1, x1 + 3, V->lab[3], 1, x1 + 2, UI_WIDTH);
}

static int beat_step(int per_beat, int n, uint32_t ms) {
    uint32_t f = (ms - u.beat_ms) * (uint32_t)per_beat / (u.beat_len ? u.beat_len : 500);
    if (f >= (uint32_t)per_beat)
        f = (uint32_t)per_beat - 1;
    const uint32_t b = u.bar_beat >= 0 ? (uint32_t)u.bar_beat : u.beat_count;
    return (int)((b * (uint32_t)per_beat + f) % (uint32_t)(n ? n : 1));
}

static void draw_steps(fb_t fb, const struct view* V, uint32_t ms) {
    const int n = V->n ? V->n : 1, w = UI_WIDTH / n, cur = beat_step(V->b0, n, ms);
    for (int k = 0; k < n; ++k) {
        const int x = k * w, c = V->d[k];
        const int h = c == 2 ? 16 : c == 1 ? 11 : c == 3 ? 6 : 0;
        for (int xx = x + 1; xx < x + w - 1; ++xx) {
            px(fb, xx, VB - 4);
            if (h)
                vline(fb, xx, VB - 5 - h, VB - 6, 1);
        }
        if (k == cur)
            for (int xx = x; xx < x + w; ++xx)
                px(fb, xx, VB - 2), px(fb, xx, VB - 1), px(fb, xx, VB);
    }
}

/* the bounce (b -1..1) at phase x: bounce k lasts r^k (1 - r) of the cycle and is r^k high,
   r = 0.9 |b|; + the long one first, - the short ones first (the board's bounce_warp). The phase
   within the bounce in *w, its height returned; bounces under 2 pixels: at rest (0). */
static float bounce1(float b, float x, float* w, int* k) {
    *k = 0;
    if (b > -0.01f && b < 0.01f) {
        *w = x;
        return 1.f;
    }
    const float r = 0.9f * (b < 0 ? -b : b), q = b > 0 ? 1.f - x : x;
    float rk = 1.f;
    while (q <= rk * r && *k < 60)
        rk *= r, ++*k;
    if (rk * (1.f - r) * UI_WIDTH < 2.f) {
        *w = 0.f;
        return 0.f;
    }
    *w = (b > 0 ? rk - q : q - rk * r) / (rk * (1.f - r));
    return rk;
}

/* a generator: its last steps as a stepped line, the newest at the right; dotted at the middle
   until steps come */
static void draw_gen(fb_t fb, const struct view* V) {
    const int n = V->n;
    if (!n) {
        for (int x = 0; x < UI_WIDTH; x += 4)
            px(fb, x, VB - 11);
        return;
    }
    const int w = UI_WIDTH / E16_GEN_TRACE, x0 = UI_WIDTH - n * w;
    int py = -1;
    for (int j = 0; j < n; ++j) {
        const int y = VB - (V->d[j] * 22 + 63) / 126, x = x0 + j * w;
        if (py >= 0)
            line(fb, x, py, x, y, 0);
        line(fb, x, y, x + w - 1, y, 0);
        py = y;
    }
}

static void draw_lfo(fb_t fb, const struct view* V, uint32_t ms) {
    /* the shape knob's place, 0..E16_LFO_SHAPES - 1: classic up to 5, then the generators */
    const float at = (float)V->a[0] * (E16_LFO_SHAPES - 1) / 16383.f;
    if (at >= E16_GEN_SHAPE - 0.5f) {
        draw_gen(fb, V);
        return;
    }
    const float sh = at > 5.f ? 5.f : at;
    const int base = (int)sh, nx = base < 5 ? base + 1 : 5;
    const float frac = sh - (float)base;
    const float bounce = ((float)V->a[1] - 8192.f) / 8191.f;
    int py = -1;
    for (int x = 0; x < UI_WIDTH; ++x) {
        float ph;
        int bk;
        const float h = bounce1(bounce, (float)x / UI_WIDTH, &ph, &bk);
        const int on = bounce > 0.01f || bounce < -0.01f;
        const int k = on ? bk : x * 8 / UI_WIDTH; /* S&H: a value a bounce, or eight over the width */
        const float v = h * (shape1(E16_W_SINE + base, ph, k) * (1.f - frac) + shape1(E16_W_SINE + nx, ph, k) * frac);
        const int y = VB - (int)(v * 22.f + 0.5f);
        if (py >= 0)
            line(fb, x - 1, py, x, y, 0);
        py = y;
    }
    if (V->b0 != E16_PU_OFF) {
        const int x = (int)(cycle(V->b0, V->p, ms, 1) * UI_WIDTH);
        for (int y = VC; y <= VB; ++y)
            pxx(fb, x, y);
    }
}

static void draw_decay(fb_t fb, const struct view* V) {
    /* level in dB down the height (0 at the top, -60 at the foot): a T60 is a straight line */
    const int lo = V->a[0], hi = V->a[1], T = (lo > hi ? lo : hi) * 9 / 8 + 1;
    line(fb, 0, VC, lo * (UI_WIDTH - 1) / T, VB, 0);
    line(fb, 0, VC, hi * (UI_WIDTH - 1) / T, VB, 2);
}

static void draw_text_view(fb_t fb, const struct view* V) {
    centred(fb, 1, V->lab[0], 2);
    centred(fb, 3, V->lab[1], 1);
}

/* The harmony as voices: time across (a column a chord, the next one dotted at the right), pitch
   up, 1 pixel a semitone where the range allows; the upper voices above, the bass in its own strip
   at the foot. Each voice holds its note through its chord and a line joins it to its next one:
   a held note stays flat, a step is short, a leap long. */
static void draw_score(fb_t fb, const struct view* V) {
    const int n = V->n, m = V->b0;
    if (!n || !m)
        return;
    const int cw = UI_WIDTH / (n > 1 ? n : 1), hold = cw * 2 / 3;
    const int UT = VC, UB = VB - 9, BT = VB - 6, BB = VB; /* the upper strip, the bass strip */
    int lo[2] = {127, 127}, hi[2] = {0, 0};
    for (int c = 0; c < n; ++c)
        for (int v = 0; v < m; ++v) {
            const int note = V->d[c * m + v], s = v > 0;
            if (!note)
                continue;
            lo[s] = note < lo[s] ? note : lo[s], hi[s] = note > hi[s] ? note : hi[s];
        }
    for (int x = 0; x < UI_WIDTH; x += 3) /* the strips' border */
        px(fb, x, BT - 2);
    for (int v = 0; v < m; ++v) {
        const int s = v > 0, top = s ? UT : BT, bot = s ? UB : BB, room = bot - top;
        if (lo[s] > hi[s])
            continue;
        const int span = hi[s] - lo[s], mid = (lo[s] + hi[s]) / 2;
        int px0 = -1, py0 = -1;
        for (int c = 0; c < n; ++c) {
            const int note = V->d[c * m + v];
            const int dotted = (V->b1 & E16_SC_NEXT) && c == n - 1 ? 2 : 0;
            if (!note) {
                px0 = -1;
                continue;
            }
            /* 1 pixel a semitone, centred; squeezed when the voices span more than the strip */
            const int y = span <= room ? (top + bot) / 2 - (note - mid) : bot - (note - lo[s]) * room / span;
            const int x0 = c * cw + 1, x1 = x0 + hold;
            if (px0 >= 0)
                line(fb, px0, py0, x0, y, dotted);
            line(fb, x0, y, x1, y, dotted);
            if (!dotted && s) /* the upper voices' notes: a head on the line */
                px(fb, x0, y - 1), px(fb, x0 + 1, y - 1);
            px0 = x1, py0 = y;
        }
    }
    const int last = (V->b1 & E16_SC_NEXT) && n > 1 ? n - 2 : n - 1; /* the chord sounding now */
    for (int y = UT; y <= VB; y += 2)
        px(fb, last * cw, y);
}

/* Routes as lanes, one a display row (the row of encoders that sets it): the source a block at
   the left, its live trace flowing out of it to the right (newest at the source; upside down when
   the amount is negative), the amount, the destination in a column at the right. A dotted line
   where the trace rests; only that while the amount is 0, or without a source or a destination.
   The touched lane, while touched: the part touched inverted (the source's block blinks); the
   amount's value shows there, not in a tag (a source or a destination turning shows its list). */
#define RT_X0 23 /* the traces' start */
static int rt_row(int y0, int v) { return y0 + 6 - (v * 6 + 63) / 126; }
static void draw_routes(fb_t fb, const struct view* V, int touched, uint32_t ms) {
    const int n = V->n < E16_ROUTE_LANES ? V->n : E16_ROUTE_LANES;
    int dw = 0;
    for (int k = 0; k < n; ++k) {
        const char* d = (const char*)V->d + k * RL_SIZE + RL_DST;
        const int w = text_w(d[0] ? d : "-", 1);
        dw = w > dw ? w : dw;
    }
    const int dx = UI_WIDTH - 1 - dw; /* the destinations' column (a pixel off the edge) */
    for (int k = 0; k < n; ++k) {
        const uint8_t* L = V->d + k * RL_SIZE;
        const char *src = (const char*)L + RL_SRC, *amt = (const char*)L + RL_AMT, *dst = (const char*)L + RL_DST;
        const int y0 = 8 * k, fl = L[RL_FLAGS], on = (fl & E16_RL_SRC) && (fl & E16_RL_DST);
        const int sel = touched && k == V->b0;
        /* the source's block */
        text(fb, k, 1, src[0] ? src : "-", 1, 0, RT_X0 - 2);
        if (src[0] && !(sel && V->b1 == E16_RP_SRC && (ms / 250) % 2))
            invert_block(fb, 0, RT_X0 - 2, k);
        /* the amount, the destination */
        const int aw = amt[0] ? text_w(amt, 1) : 0, ax = dx - 3 - aw;
        if (aw)
            text(fb, k, ax, amt, 1, 0, UI_WIDTH);
        text(fb, k, dx, dst[0] ? dst : "-", 1, 0, UI_WIDTH);
        if (sel && V->b1 == E16_RP_DST)
            invert_block(fb, dx - 1, UI_WIDTH, k);
        if (sel && V->b1 == E16_RP_AMT && aw)
            invert_block(fb, ax - 1, ax + aw + 1, k);
        /* the trace */
        const int x1 = (aw ? ax : dx) - 3; /* exclusive */
        if (!on) {
            for (int x = RT_X0; x < x1; x += 2)
                px(fb, x, y0 + 3);
            continue;
        }
        const int rest = rt_row(y0, L[RL_REST]);
        for (int x = RT_X0; x < x1; x += 3)
            px(fb, x, rest);
        if (u.tr.id != (int)(V - u.vw) || (fl & E16_RL_OFF))
            continue;
        for (int x = RT_X0; x < x1 && x - RT_X0 < RT_COLS; ++x) {
            const int j = (u.tr.head + x - RT_X0) % RT_COLS, o = (j + 1) % RT_COLS;
            const int lo = u.tr.lo[k][j], hi = u.tr.hi[k][j];
            if (lo == RT_NONE)
                continue;
            int a = lo, b = hi; /* reach the older span next to it: the trace a line */
            if (x + 1 < x1 && u.tr.lo[k][o] != RT_NONE) {
                a = u.tr.hi[k][o] < a ? u.tr.hi[k][o] : a;
                b = u.tr.lo[k][o] > b ? u.tr.lo[k][o] : b;
            }
            for (int y = rt_row(y0, b); y <= rt_row(y0, a); ++y)
                px(fb, x, y);
        }
    }
}

/* The plate (rails: see E16_K_PLATE): junction J = row * 2 + column. Each row's two horizontal
   waveguides and each column's two vertical ones share the view's width / height by their length:
   the inner one between the junctions, the wrap-around out through the edge and back in from
   the other side (dotted). So the junctions sit where the lengths put them, and move as the plate
   breathes. Junction J's own west and north rails are its wrap-arounds in column / row 0. */
#define PL_T VC
#define PL_B VB
static float g_jx[4], g_jy[4];

static float guide_len(const struct view* V, int r) { /* a waveguide: the mean of its two rails */
    return 0.5f * (float)(V->rail[r] + V->rail[r ^ 2]);
}

static void plate_layout(const struct view* V) {
    for (int row = 0; row < 2; ++row) { /* junctions 2 row, 2 row + 1 */
        const float in = guide_len(V, (2 * row + 1) * 4), wrap = guide_len(V, (2 * row) * 4);
        const float d = (float)UI_WIDTH * in / (in + wrap);
        g_jx[2 * row] = 64.f - d / 2.f, g_jx[2 * row + 1] = 64.f + d / 2.f;
    }
    for (int col = 0; col < 2; ++col) { /* junctions col, col + 2 */
        const float in = guide_len(V, (col + 2) * 4 + 1), wrap = guide_len(V, col * 4 + 1);
        const float H = (float)(PL_B - PL_T), d = H * in / (in + wrap), cy = (float)(PL_T + PL_B) / 2.f;
        g_jy[col] = cy - d / 2.f, g_jy[col + 2] = cy + d / 2.f;
    }
}

/* where a pulse f (0..1) along rail r is; its path's length in pixels returned */
static float plate_point(int r, float f, float* x, float* y) {
    const int J = r >> 2, k = r & 3, horiz = !(k & 1);
    const int from = k < 2 ? J ^ (horiz ? 1 : 2) : J, to = rail_to(r);
    const int dir = k < 2 ? 1 : -1; /* arriving: east / south; leaving: west / north */
    const int wrap = horiz ? !(J & 1) : !(J >> 1);
    const float ax = g_jx[from], ay = g_jy[from], bx = g_jx[to], by = g_jy[to];
    if (!wrap) {
        const float dx = bx - ax, dy = by - ay;
        *x = ax + f * dx, *y = ay + f * dy;
        return (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
    }
    if (horiz) { /* out through one edge, in through the other */
        const float W = (float)UI_WIDTH, l1 = dir > 0 ? W - ax : ax, l2 = dir > 0 ? bx : W - bx, L = l1 + l2;
        const float s = f * L;
        float xx = dir > 0 ? ax + s : ax - s;
        xx = xx >= W ? xx - W : xx < 0.f ? xx + W : xx;
        *x = xx, *y = ay + f * (by - ay);
        return L;
    }
    const float T = (float)PL_T, B = (float)PL_B, H = B - T;
    const float l1 = dir > 0 ? B - ay : ay - T, l2 = dir > 0 ? by - T : B - by, L = l1 + l2;
    const float s = f * L;
    float yy = dir > 0 ? ay + s : ay - s;
    yy = yy > B ? yy - H : yy < T ? yy + H : yy;
    *y = yy, *x = ax + f * (bx - ax);
    return L;
}

static void plate_advance(const struct view* V, int id, uint32_t ms) {
    if (g_pl.id != id)
        memset(g_pl.p, 0, sizeof(g_pl.p)), g_pl.id = id, g_pl.ms = ms;
    uint32_t dt = ms - g_pl.ms;
    g_pl.ms = ms;
    if (dt > 100)
        dt = 100;
    if (!dt)
        return;
    const float lo_t = (float)(V->a[0] ? V->a[0] : 1) * 4.f, hi_t = (float)(V->a[1] ? V->a[1] : 1) * 4.f;
    const float klo = exp2_neg(9.9658f * (float)dt / lo_t), khi = exp2_neg(9.9658f * (float)dt / hi_t);
    for (int j = 0; j < PULSES; ++j) {
        struct pulse* q = &g_pl.p[j];
        if (!q->on)
            continue;
        q->lo *= klo, q->hi *= khi;
        if (q->lo < PL_FLOOR && q->hi < PL_FLOOR) {
            q->on = 0;
            continue;
        }
        if (q->on == 2) { /* a climber: up and out */
            q->y -= 0.02f * (float)dt;
            if (q->y < (float)PL_T)
                q->on = 0;
            continue;
        }
        /* 40 ms of rail (1920 samples) take a second; 120 ms at least, to be seen */
        float travel = (float)V->rail[q->rail] * 4.f * 0.52f;
        travel = travel < 120.f ? 120.f : travel;
        q->f += (float)dt / travel;
        if (q->f < 1.f)
            continue;
        const int B = rail_to(q->rail), back = q->rail ^ 2;
        int next[3], nn = 0;
        const int outs[4] = {B * 4 + 2, B * 4 + 3, (B ^ 1) * 4 + 0, (B ^ 2) * 4 + 1};
        for (int k = 0; k < 4; ++k)
            if (outs[k] != back)
                next[nn++] = outs[k];
        if ((B == 1 || B == 3) && V->b0 && (int)(pl_rand() % 254u) < V->b0) {
            float cx, cy; /* the shimmer: a climber from the pickup */
            plate_point(q->rail, 1.f, &cx, &cy);
            for (int k = 0; k < PULSES; ++k)
                if (!g_pl.p[k].on) {
                    struct pulse* c = &g_pl.p[k];
                    c->on = 2, c->x = cx, c->y = cy, c->lo = q->lo, c->hi = 0.f;
                    break;
                }
        }
        const int pick = (int)(pl_rand() % 3u);
        const float lo = q->lo, hi = q->hi, f = q->f - 1.f;
        q->rail = (uint8_t)next[pick], q->f = f < 1.f ? f : 0.f;
        for (int k = 1; k < 3; ++k)
            pl_spawn(next[(pick + k) % 3], lo, hi, 0);
    }
}

static void draw_plate(fb_t fb, const struct view* V, int id, uint32_t ms) {
    plate_layout(V);
    plate_advance(V, id, ms);
    for (int r = 0; r < E16_PLATE_RAILS; ++r) { /* each waveguide once: its arriving rail */
        if ((r & 3) >= 2)
            continue;
        const int J = r >> 2, horiz = !(r & 1), wrap = horiz ? !(J & 1) : !(J >> 1);
        float L = plate_point(r, 0.f, &(float){0}, &(float){0});
        const int n = (int)L + 1;
        for (int k = 0; k <= n; ++k) {
            if (wrap && (k & 1))
                continue;
            float x, y;
            plate_point(r, (float)k / (float)n, &x, &y);
            px(fb, (int)(x + 0.5f), (int)(y + 0.5f));
        }
    }
    for (int J = 0; J < 4; ++J) { /* the junctions; the input's (0) larger */
        const int x = (int)(g_jx[J] + 0.5f), y = (int)(g_jy[J] + 0.5f), e = J == 0 ? 2 : 1;
        for (int dy = -e; dy <= e; ++dy)
            for (int dx = -e; dx <= e; ++dx)
                px(fb, x + dx, y + dy);
    }
    for (int j = 0; j < PULSES; ++j) {
        const struct pulse* q = &g_pl.p[j];
        if (!q->on)
            continue;
        if (q->on == 2) {
            if (q->lo >= PL_FLOOR)
                pxx(fb, (int)q->x, (int)q->y), pxx(fb, (int)q->x, (int)q->y + 2);
            continue;
        }
        float x, y;
        const float L = plate_point(q->rail, q->f, &x, &y);
        if (q->hi >= PL_FLOOR) { /* the highs: a trail behind, as long as they last */
            const int tl = 1 + (int)(q->hi * 8.f);
            for (int k = 1; k <= tl; ++k) {
                const float g = q->f - (float)k / (L > 1.f ? L : 1.f);
                if (g < 0.f)
                    break;
                float tx, ty;
                plate_point(q->rail, g, &tx, &ty);
                px(fb, (int)(tx + 0.5f), (int)(ty + 0.5f));
            }
        }
        if (q->lo >= PL_FLOOR) { /* the lows: the dot, on a cleared ring so it reads over a line */
            const int xi = (int)(x + 0.5f), yi = (int)(y + 0.5f), e = q->lo > 0.35f ? 1 : 0;
            for (int dy = -e - 1; dy <= e + 1; ++dy)
                for (int dx = -e - 1; dx <= e + 1; ++dx) {
                    const int xx = xi + dx, yy = yi + dy;
                    if (xx >= 0 && xx < UI_WIDTH && yy >= PL_T && yy <= PL_B)
                        fb[yy >> 3][xx] &= (uint8_t)~(1u << (yy & 7));
                }
            for (int dy = -e; dy <= e; ++dy)
                for (int dx = -e; dx <= e; ++dx)
                    px(fb, xi + dx, yi + dy);
            if (!e)
                px(fb, xi + 1, yi), px(fb, xi, yi + 1), px(fb, xi + 1, yi + 1);
        }
    }
}

static void draw_view(fb_t fb, const struct view* V, int touched, uint32_t ms) {
    switch (V->kind) {
    case E16_K_WAVE: draw_wave(fb, V, ms); break;
    case E16_K_TABLE: draw_table(fb, V); break;
    case E16_K_ENV: draw_env(fb, V); break;
    case E16_K_XY: draw_xy(fb, V); break;
    case E16_K_STEPS: draw_steps(fb, V, ms); break;
    case E16_K_TEXT: draw_text_view(fb, V); break;
    case E16_K_LFO: draw_lfo(fb, V, ms); break;
    case E16_K_DECAY: draw_decay(fb, V); break;
    case E16_K_SCORE: draw_score(fb, V); break;
    case E16_K_ROUTES: draw_routes(fb, V, touched, ms); break;
    case E16_K_PLATE: draw_plate(fb, V, (int)(V - u.vw), ms); break;
    default: break;
    }
}

/* a list control turning: its choices in the upper half, the selected one inverted */
static void draw_list(fb_t fb) {
    const struct list* L = &u.ls;
    for (int j = 0; j < L->k; ++j) {
        text(fb, j, 2, L->item[j], 1, 0, UI_WIDTH - 4);
        if (L->first + j == L->sel)
            for (int x = 0; x < UI_WIDTH - 3; ++x)
                fb[j][x] ^= 0x7F;
    }
    if (L->count > L->k) { /* where the rows are in the whole list */
        const int H = 32, th = H * L->k / L->count < 3 ? 3 : H * L->k / L->count;
        const int ty = (H - th) * L->sel / (L->count > 1 ? L->count - 1 : 1);
        for (int y = 0; y < H; y += 2)
            px(fb, UI_WIDTH - 1, y);
        for (int y = ty; y < ty + th; ++y)
            px(fb, UI_WIDTH - 1, y), px(fb, UI_WIDTH - 2, y);
    }
}

/* the 16 labels in the lower half, each with its value as a bar on the cell's bottom row */
static void draw_grid(fb_t fb, const struct page* P, int lit) {
    for (int i = 0; i < E16_ENCODERS; ++i) {
        const struct ctl* c = &P->c[i];
        if (!(c->flags & E16_F_ON))
            continue;
        const int pg = 4 + i / 4, x0 = (i % 4) * 32;
        const int w = text_w(c->label, 1);
        text(fb, pg, x0 + (32 - w) / 2, c->label, 1, x0, x0 + 32);
        const int a = (c->v * 30 + 8191) / 16383; /* 0..30 pixels */
        int lo = 0, hi = a;                         /* [lo, hi) lit */
        if (c->flags & E16_F_BIPOLAR) {
            lo = a < 15 ? a : 15, hi = a < 15 ? 15 : a;
            fb[pg][x0 + 1 + 15] |= 0x80; /* the centre */
        }
        for (int x = lo; x < hi; ++x)
            fb[pg][x0 + 1 + x] |= 0x80;
        if (lit && i == u.focus)
            for (int x = x0; x < x0 + 31; ++x)
                fb[pg][x] ^= 0x7F;
    }
}

static void value_text(const struct ctl* c, char* out) {
    if (c->text[0]) {
        strcpy(out, c->text);
        return;
    }
    const int pc = (c->v * 100 + 8191) / 16383; /* the board sent no text: a percentage */
    int k = 0;
    if (pc >= 100)
        out[k++] = '1';
    if (pc >= 10)
        out[k++] = (char)('0' + (pc / 10) % 10);
    out[k++] = (char)('0' + pc % 10);
    out[k++] = '%';
    out[k] = 0;
}

/* the description's ribbon at the view's foot: shown when a control is first touched, scrolled
   through once (a pause at each end); 0 once it is done */
#define TITLE_SHOW 1500
#define RIBBON_HOLD 2500
static int ribbon(fb_t fb, const char* s, uint32_t t) {
    const int w = text_w(s, 1), room = UI_WIDTH - 2;
    int off = 0;
    if (w <= room) {
        if (t >= RIBBON_HOLD)
            return 0;
    } else {
        const uint32_t run = (uint32_t)(w - room) * 1000u / SCROLL_PX_S;
        if (t >= SCROLL_WAIT + run + SCROLL_WAIT)
            return 0;
        off = t < SCROLL_WAIT ? 0 : t < SCROLL_WAIT + run ? (int)((t - SCROLL_WAIT) * SCROLL_PX_S / 1000) : w - room;
    }
    clear_box(fb, 0, UI_WIDTH, 3);
    text(fb, 3, 1 - off, s, 1, 0, UI_WIDTH);
    invert_box(fb, 0, UI_WIDTH, 3);
    return 1;
}

/* the view the upper half shows: the touched control's, else the pinned one, else the page's
   own (on Shift's page: the normal page's) */
static const struct view* upper_view(const struct ctl* fc, int lit) {
    if (!u.views)
        return 0;
    if (lit && fc->view < E16_VIEWS && u.vw[fc->view].kind)
        return &u.vw[fc->view];
    if (u.pinned < E16_VIEWS && u.vw[u.pinned].kind)
        return &u.vw[u.pinned];
    const struct page* P = &u.p[shown()];
    const int own = P->view < E16_VIEWS ? P->view : u.p[0].view;
    return own < E16_VIEWS && u.vw[own].kind ? &u.vw[own] : 0;
}

void ui_screen(uint8_t fb[UI_PAGES][UI_WIDTH], uint32_t ms) {
    memset(fb, 0, UI_PAGES * UI_WIDTH);
    if (!u.usb || !u.hello) {
        centred(fb, 0, "E16 for Clonomachine", 1);
        centred(fb, 3, u.usb ? "waiting for the board" : "plug into the board", 1);
        return;
    }
    const int sp = shown();
    const struct page* P = &u.p[sp];
    const int focused = u.focus >= 0 && u.focus_page == sp && (P->c[u.focus].flags & E16_F_ON);
    const int lit = focused && ms - u.touch_ms < u.focus_tenths * 100u;
    const struct ctl* fc = focused ? &P->c[u.focus] : 0;
    const int note = (int32_t)(u.note_until - ms) > 0;

    const int list = lit && (fc->flags & E16_F_LIST) && u.ls.page == sp && u.ls.i == u.focus;
    const struct view* V = list ? 0 : upper_view(fc, lit);
    const int vlit = lit && V && fc->view < E16_VIEWS && V == &u.vw[fc->view]; /* the view the touched one's */
    if (list)
        draw_list(fb); /* the list instead of the view: the touched label below says whose */
    else if (V)
        draw_view(fb, V, vlit, ms);
    memset(fb[4], 0, 4 * UI_WIDTH); /* the views stay in the upper half */
    draw_grid(fb, P, lit);          /* the lower half: always the labels */
    if (list)
        return;
    if (!V) { /* no view: the title, the description and the value, large */
        if (P->mode[0]) {
            text(fb, 0, 1, P->mode, 1, 0, UI_WIDTH);
            if ((P->tflags & E16_TT_INVERT) && (!(P->tflags & E16_TT_BLINK) || (ms / 400) % 2))
                invert_box(fb, 0, UI_WIDTH, 0);
        } else {
            text(fb, 0, 0, P->title, 1, 0, UI_WIDTH);
            for (int x = 0; x < UI_WIDTH; x += 2) /* a dotted rule under the title */
                fb[0][x] |= 0x80;
        }
        if (note)
            centred(fb, 2, u.note, 1);
        else if (fc) {
            char v[E16_TEXT_MAX + 6];
            value_text(fc, v);
            scroll(fb, 1, fc->desc, ms);
            centred(fb, 2, v, 2);
        }
        return;
    }

    /* the tags. Top right: the value; top left (cut short before the value): a mode, the page's
       title (a page change, Shift held), or the view's caption */
    char v[E16_TEXT_MAX + 6];
    int vx = UI_WIDTH + 1;
    /* a route's amount shows in its lane: no tag over the lanes for it */
    const int vtag = lit && !(vlit && V->kind == E16_K_ROUTES && V->b0 < V->n && V->b1 == E16_RP_AMT);
    if (vtag) {
        value_text(fc, v);
        vx = UI_WIDTH - 1 - text_w(v, 1);
    }
    const int lx1 = vx - 2;
    if (P->mode[0])
        tag(fb, 0, 1, P->mode, (P->tflags & E16_TT_INVERT) && (!(P->tflags & E16_TT_BLINK) || (ms / 400) % 2), 0,
            lx1);
    else if (sp == 1 || ms - u.title_ms < TITLE_SHOW)
        tag(fb, 0, 1, P->title, 1, 0, lx1);
    else if (V->caption[0])
        tag(fb, 0, 1, V->caption, 1, 0, lx1);
    if (vtag) {
        clear_box(fb, vx - 2, vx - 1, 0);
        tag(fb, 0, vx, v, 1, 0, UI_WIDTH);
    }
    /* the foot: a status line, or the description's ribbon */
    if (note) {
        const int w = text_w(u.note, 1);
        tag(fb, 3, w >= UI_WIDTH - 2 ? 1 : (UI_WIDTH - w) / 2, u.note, 1, 0, UI_WIDTH);
    } else if (fc && fc->desc[0] && u.ribbon_on) {
        char line1[E16_NAME_MAX + 3 + E16_DESC_MAX + 1];
        strcpy(line1, fc->name);
        strcat(line1, ": ");
        strcat(line1, fc->desc);
        if (!ribbon(fb, line1, ms - u.ribbon_ms))
            u.ribbon_on = 0;
    }
}

/* ---- the rings ---- */

static int phys(int j) { return (ARC_START + ARC_DIR * j + UI_LEDS) & (UI_LEDS - 1); }

static void put(uint8_t rgb[UI_RINGS][UI_LEDS][3], int ring, int j, int r, int g, int b, int lvl) {
    const uint32_t k = (uint32_t)(lvl < 0 ? 0 : lvl > 256 ? 256 : lvl) * u.bright;
    uint8_t* o = rgb[ring][phys(j)];
    o[0] = (uint8_t)((uint32_t)r * k * UI_LED_MAX / (127u * 256u * 127u));
    o[1] = (uint8_t)((uint32_t)g * k * UI_LED_MAX / (127u * 256u * 127u));
    o[2] = (uint8_t)((uint32_t)b * k * UI_LED_MAX / (127u * 256u * 127u));
}

/* white added over what's there */
static void add_white(uint8_t rgb[UI_RINGS][UI_LEDS][3], int ring, int j, int lvl) {
    const uint32_t k = (uint32_t)(lvl < 0 ? 0 : lvl > 256 ? 256 : lvl) * u.bright;
    const int w = (int)(127u * k * UI_LED_MAX / (127u * 256u * 127u));
    uint8_t* o = rgb[ring][phys(j)];
    for (int c = 0; c < 3; ++c)
        o[c] = (uint8_t)(o[c] + w > UI_LED_MAX ? UI_LED_MAX : o[c] + w);
}

static int style_level(int style, uint32_t ms) {
    const uint32_t ph = (ms - u.beat_ms) % u.beat_len;
    switch (style) {
    case E16_S_DIM: return 128;
    case E16_S_BLINK: return ph < u.beat_len * 2 / 3 ? 256 : 110;
    case E16_S_BREATHE: { /* a triangle over 4 beats, 90..256 */
        const uint32_t len = u.beat_len * 4, t = (ms - u.beat_ms) % len;
        const uint32_t tri = t < len / 2 ? t * 2 * 166 / len : (len - t) * 2 * 166 / len;
        return 90 + (int)tri;
    }
    default: return 256;
    }
}

/* the LED the value ends on (its tip) */
static int tip(const struct ctl* c) {
    if (c->steps >= 2 && c->steps <= UI_LEDS) {
        const int n = c->steps, st = (c->v * (n - 1) + 8191) / 16383;
        const int lit = (c->flags & E16_F_SWITCH) ? st * UI_LEDS : ((st + 1) * 2 * UI_LEDS + n) / (2 * n);
        return lit > 0 ? lit - 1 : 0;
    }
    const int j = c->v * UI_LEDS / 16384;
    return j > UI_LEDS - 1 ? UI_LEDS - 1 : j;
}

void ui_leds(uint8_t rgb[UI_RINGS][UI_LEDS][3], uint32_t ms) {
    memset(rgb, 0, UI_RINGS * UI_LEDS * 3);
    if (!u.usb || !u.hello) { /* waiting: one dim dot going round */
        for (int r = 0; r < UI_RINGS; ++r)
            put(rgb, r, (int)((ms / 90 + (uint32_t)r) % UI_LEDS), 127, 127, 127, 30);
        return;
    }
    const int sp = shown();
    const int lit = u.focus_page == sp && ms - u.touch_ms < u.focus_tenths * 100u;
    for (int r = 0; r < UI_RINGS; ++r) {
        const struct ctl* c = &u.p[sp].c[r];
        if (!(c->flags & E16_F_ON))
            continue;
        int track = lit && r == u.focus ? TRACK_FOCUS : TRACK;
        int top = style_level(c->style, ms);
        if (c->pulse_unit != E16_PU_OFF) { /* the parameter's own rate or period */
            const float w = shape1(c->pulse_shape, cycle(c->pulse_unit, c->pulse_p, ms, 1), (int)(ms / 997));
            top = 70 + (int)(186.f * w);
        }
        const uint32_t fl = ms - c->flash_ms;
        if (c->flash_lvl && fl < 240) /* an event: the whole ring lifts, then settles */
            track += (int)((uint32_t)c->flash_lvl * 2u * (240u - fl) / 240u);
        const int a = (int)((uint32_t)c->v * (UI_LEDS * 256) / 16383u); /* 0..4096, 1/256 LED */
        for (int j = 0; j < UI_LEDS; ++j) {
            int amt; /* of 256: how much of LED j the value covers */
            if (c->steps >= 2 && c->steps <= UI_LEDS) {
                const int n = c->steps, st = (c->v * (n - 1) + 8191) / 16383;
                /* a switch (off / on): off is the track alone */
                amt = j < ((c->flags & E16_F_SWITCH) ? st * UI_LEDS : ((st + 1) * 2 * UI_LEDS + n) / (2 * n)) ? 256 : 0;
            } else if (c->flags & E16_F_BIPOLAR) {
                const int ctr = UI_LEDS / 2 * 256, lo = a < ctr ? a : ctr, hi = a < ctr ? ctr : a;
                const int s = j * 256 > lo ? j * 256 : lo, e = (j + 1) * 256 < hi ? (j + 1) * 256 : hi;
                amt = e > s ? e - s : 0;
                if (hi - lo < 64 && (j == UI_LEDS / 2 - 1 || j == UI_LEDS / 2))
                    amt = 90; /* at the centre: the centre shows */
            } else {
                amt = a - j * 256;
                amt = amt < 0 ? 0 : amt > 256 ? 256 : amt;
            }
            amt = amt * amt / 256; /* the eye */
            put(rgb, r, j, c->r, c->g, c->b, track + (top - track) * amt / 256);
        }
        if (c->band_on) { /* the modulation's reach: pale over the track */
            const int j0 = c->band_lo * UI_LEDS / 16384, j1 = c->band_hi * UI_LEDS / 16384;
            for (int j = j0; j <= j1 && j < UI_LEDS; ++j)
                add_white(rgb, r, j, 22);
        }
        const struct hand* h = &u.h[r];
        const int vernier = sp == 0 && h->down && h->turned && !c->steps;
        if (c->vflags & E16_V_DETENT) /* sitting on a detent: a white tip */
            add_white(rgb, r, tip(c), 70);
        if (c->tick_kind && ms - c->tick_ms < 150) {
            if (c->tick_kind == E16_T_END)
                for (int j = 0; j < UI_LEDS; ++j)
                    add_white(rgb, r, j, 40 * (int)(150 - (ms - c->tick_ms)) / 150);
            else
                add_white(rgb, r, tip(c), 200);
        }
        if (vernier) { /* push + turn: where the value sits inside one plain step */
            const uint32_t f = (uint32_t)c->v * E16_COARSE_STEPS % 16384u;
            for (int j = 0; j < UI_LEDS; ++j)
                put(rgb, r, j, c->r, c->g, c->b, j == (int)(f * UI_LEDS / 16384u) ? 0 : TRACK);
            add_white(rgb, r, (int)(f * UI_LEDS / 16384u), 230);
        } else if (h->down && !h->turned && !h->long_sent && ms - h->down_ms > LONG_SHOW) {
            /* held still: filling towards the long push */
            const int n = (int)((ms - h->down_ms - LONG_SHOW) * UI_LEDS / (LONG_MS - LONG_SHOW));
            for (int j = 0; j < UI_LEDS && j <= n; ++j)
                add_white(rgb, r, j, 60);
        }
        if (c->mark_on)
            add_white(rgb, r, (c->mark * UI_LEDS / 16384) & (UI_LEDS - 1), 200);
    }
}
