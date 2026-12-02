/* The E16's side of the link: see ui.h and e16/proto.h.
 *
 * The screen:
 *   top line      the page's title (or a mode's, inverted: assign ...);
 *   second line   what the touched control does, scrolling; its name first when the labels
 *                 aren't showing;
 *   middle        its value, large; or a status line from the board;
 *   lower half    the 16 labels as the encoders sit, each with its value as a thin bar, the
 *                 touched one inverted. While a control is touched: its list (the choices around
 *                 the selected one) or its view (the sample, the envelope, the filter's XY ...)
 *                 instead. A pinned view (SHOW) stays there when nothing is touched.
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
#define QN 48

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
    uint8_t set, r, g, b, tflags;
    char title[E16_TITLE_MAX + 1], mode[E16_TITLE_MAX + 1];
    struct ctl c[E16_ENCODERS];
};
struct view {
    uint8_t kind, n, b0, b1;                   /* n: columns or cells (WAVE / TABLE: 0 is 128) */
    char caption[E16_CAPTION_MAX + 1];
    uint8_t d[E16_VIEW_COLS];                  /* WAVE peaks, TABLE samples, STEPS cells */
    uint16_t a[5];                             /* ENV times, XY x y, LFO shape, DECAY t60s */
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
    int bar_beat; /* the beat in the bar from BEAT, -1 unknown */
    char note[E16_NOTE_MAX + 1];
    uint8_t bright, accel, focus_tenths;
    uint32_t step_ms[E16_ENCODERS];
    int pend[E16_ENCODERS]; /* steps not sent yet */
    uint8_t q[QN][3];       /* notes and gestures waiting, in order */
    int qh, qn;
} u;

void ui_init(ui_send_fn send) {
    memset(&u, 0, sizeof(u));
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
        break;
    }
    case E16_K_DECAY: {
        const int lo = v14(&p, end), hi = v14(&p, end);
        if (hi < 0)
            return;
        n.a[0] = (uint16_t)lo, n.a[1] = (uint16_t)hi;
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
        memset(P, 0, sizeof(*P));
        P->set = 1, P->r = (uint8_t)r, P->g = (uint8_t)g, P->b = (uint8_t)b;
        memcpy(P->title, title, sizeof(title));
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
    if (enc != u.focus || u.focus_page != shown())
        u.scroll_ms = ms; /* another control: its line starts from the beginning */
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
    /* acceleration: quick steps count more; none while pushed (the fine steps) */
    const uint32_t dt = ms - u.step_ms[enc];
    u.step_ms[enc] = ms;
    static const uint8_t fast[4][3] = {{0, 0, 0}, {0, 0, 20}, {0, 10, 25}, {8, 15, 30}};
    int f = dt < fast[u.accel][0] ? 8 : dt < fast[u.accel][1] ? 4 : dt < fast[u.accel][2] ? 2 : 1;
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
        if (!dotted || !(n++ & 1))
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

/* a caption at the lower half's top left, on a cleared box */
static void caption(fb_t fb, const char* s) {
    if (!s[0])
        return;
    const int w = text_w(s, 1);
    clear_box(fb, 0, w + 2, 4);
    text(fb, 4, 0, s, 1, 0, UI_WIDTH);
}

#define LY 32 /* the lower half's top row */

static void draw_wave(fb_t fb, const struct view* V, uint32_t ms) {
    const int n = V->n ? V->n : E16_VIEW_COLS;
    for (int x = 0; x < UI_WIDTH; ++x) {
        const int pk = V->d[x * n / UI_WIDTH], h = pk * 15 / 63;
        vline(fb, x, 48 - h, 48 + h, 1);
    }
    for (int k = 0; k < V->nmarks; ++k) { /* the transients: dotted lines, inverted so they show
                                                 over a loud loop's filled waveform too; a foot */
        const int x = V->marks[k] * UI_WIDTH / 16384;
        for (int y = LY + 9; y < 62; y += 2)
            pxx(fb, x, y);
        px(fb, x, 62), px(fb, x, 63), px(fb, x + 1, 63);
    }
    if (V->play_p || (V->play_fl & E16_P_NOTE)) { /* the playhead, running from the last note */
        int32_t pos = V->play_pos;
        if (V->play_p) {
            const int32_t d = (int32_t)((uint64_t)(ms - V->play_ms) * 16384u / V->play_p);
            pos += V->play_fl & E16_P_BACK ? -d : d;
        }
        const int x = (int)(((pos % 16384) + 16384) % 16384) * UI_WIDTH / 16384;
        for (int y = LY; y < 64; ++y)
            pxx(fb, x, y);
        if ((V->play_fl & E16_P_NOTE) && ms - V->play_ms < 180) { /* where the note struck */
            const int s = V->play_pos * UI_WIDTH / 16384;
            for (int y = LY + 9; y < 64; ++y)
                pxx(fb, s - 1, y), pxx(fb, s + 1, y);
        }
    }
    caption(fb, V->caption);
}

static void draw_table(fb_t fb, const struct view* V) {
    const int n = V->n ? V->n : E16_VIEW_COLS;
    for (int x = 0; x < UI_WIDTH; x += 2)
        px(fb, x, 48);
    int py = -1;
    for (int x = 0; x < UI_WIDTH; ++x) {
        const int s = V->d[x * n / UI_WIDTH], y = LY + 1 + (126 - s) * 30 / 126;
        if (py >= 0)
            line(fb, x - 1, py, x, y, 0);
        else
            px(fb, x, y);
        py = y;
    }
    caption(fb, V->caption);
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
    const int SUS = 22, top = LY + 9, bot = 63;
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
    caption(fb, V->caption);
}

static void draw_xy(fb_t fb, const struct view* V) {
    const int x0 = 48, x1 = 79, y0 = LY, y1 = 63;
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
    /* the corners: bottom left, bottom right, top left, top right */
    text(fb, 7, x0 - 2 - text_w(V->lab[0], 1), V->lab[0], 1, 0, x0 - 1);
    text(fb, 7, x1 + 3, V->lab[1], 1, x1 + 2, UI_WIDTH);
    text(fb, 4, x0 - 2 - text_w(V->lab[2], 1), V->lab[2], 1, 0, x0 - 1);
    text(fb, 4, x1 + 3, V->lab[3], 1, x1 + 2, UI_WIDTH);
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
        const int h = c == 2 ? 18 : c == 1 ? 12 : c == 3 ? 6 : 0;
        for (int xx = x + 1; xx < x + w - 1; ++xx) {
            px(fb, xx, 59);
            if (h)
                vline(fb, xx, 58 - h, 57, 1);
        }
        if (k == cur)
            for (int xx = x; xx < x + w; ++xx)
                px(fb, xx, 61), px(fb, xx, 62), px(fb, xx, 63);
    }
    caption(fb, V->caption);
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

static void draw_lfo(fb_t fb, const struct view* V, uint32_t ms) {
    const int base = V->a[0] * 5 / 16383, nx = base < 5 ? base + 1 : 5;
    const float frac = (float)V->a[0] * 5.f / 16383.f - (float)base;
    const float bounce = ((float)V->a[1] - 8192.f) / 8191.f;
    int py = -1;
    for (int x = 0; x < UI_WIDTH; ++x) {
        float ph;
        int bk;
        const float h = bounce1(bounce, (float)x / UI_WIDTH, &ph, &bk);
        const int on = bounce > 0.01f || bounce < -0.01f;
        const int k = on ? bk : x * 8 / UI_WIDTH; /* S&H: a value a bounce, or eight over the width */
        const float v = h * (shape1(E16_W_SINE + base, ph, k) * (1.f - frac) + shape1(E16_W_SINE + nx, ph, k) * frac);
        const int y = 63 - (int)(v * 22.f + 0.5f);
        if (py >= 0)
            line(fb, x - 1, py, x, y, 0);
        py = y;
    }
    if (V->b0 != E16_PU_OFF) {
        const int x = (int)(cycle(V->b0, V->p, ms, 1) * UI_WIDTH);
        for (int y = LY + 9; y < 64; ++y)
            pxx(fb, x, y);
    }
    caption(fb, V->caption);
}

static void draw_decay(fb_t fb, const struct view* V) {
    /* level in dB down the height (0 at the top, -60 at the foot): a T60 is a straight line */
    const int lo = V->a[0], hi = V->a[1], T = (lo > hi ? lo : hi) * 9 / 8 + 1;
    const int top = LY + 9, bot = 63;
    line(fb, 0, top, lo * (UI_WIDTH - 1) / T, bot, 0);
    line(fb, 0, top, hi * (UI_WIDTH - 1) / T, bot, 1);
    caption(fb, V->caption);
}

static void draw_text_view(fb_t fb, const struct view* V) {
    caption(fb, V->caption);
    centred(fb, 5, V->lab[0], 2);
    centred(fb, 7, V->lab[1], 1);
}

static void draw_view(fb_t fb, const struct view* V, uint32_t ms) {
    switch (V->kind) {
    case E16_K_WAVE: draw_wave(fb, V, ms); break;
    case E16_K_TABLE: draw_table(fb, V); break;
    case E16_K_ENV: draw_env(fb, V); break;
    case E16_K_XY: draw_xy(fb, V); break;
    case E16_K_STEPS: draw_steps(fb, V, ms); break;
    case E16_K_TEXT: draw_text_view(fb, V); break;
    case E16_K_LFO: draw_lfo(fb, V, ms); break;
    case E16_K_DECAY: draw_decay(fb, V); break;
    default: break;
    }
}

static void draw_list(fb_t fb) {
    const struct list* L = &u.ls;
    for (int j = 0; j < L->k; ++j) {
        const int pg = 4 + j;
        text(fb, pg, 2, L->item[j], 1, 0, UI_WIDTH - 4);
        if (L->first + j == L->sel)
            for (int x = 0; x < UI_WIDTH - 3; ++x)
                fb[pg][x] ^= 0x7F;
    }
    if (L->count > L->k) { /* where the rows are in the whole list */
        const int H = 32, th = H * L->k / L->count < 3 ? 3 : H * L->k / L->count;
        const int ty = LY + (H - th) * L->sel / (L->count > 1 ? L->count - 1 : 1);
        for (int y = LY; y < 64; y += 2)
            px(fb, UI_WIDTH - 1, y);
        for (int y = ty; y < ty + th; ++y)
            px(fb, UI_WIDTH - 1, y), px(fb, UI_WIDTH - 2, y);
    }
}

static void draw_grid(fb_t fb, const struct page* P, int lit) {
    for (int i = 0; i < E16_ENCODERS; ++i) {
        const struct ctl* c = &P->c[i];
        if (!(c->flags & E16_F_ON))
            continue;
        const int pg = 4 + i / 4, x0 = (i % 4) * 32;
        const int w = text_w(c->label, 1);
        text(fb, pg, x0 + (32 - w) / 2, c->label, 1, x0, x0 + 32);
        /* the value as a bar on the cell's bottom row */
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

void ui_screen(uint8_t fb[UI_PAGES][UI_WIDTH], uint32_t ms) {
    memset(fb, 0, UI_PAGES * UI_WIDTH);
    if (!u.usb || !u.hello) {
        centred(fb, 0, "E16 for Clonomachine", 1);
        centred(fb, 3, u.usb ? "waiting for the board" : "plug into the board", 1);
        return;
    }
    const int sp = shown();
    const struct page* P = &u.p[sp];
    if (P->mode[0]) { /* a mode's title: inverted, maybe blinking */
        text(fb, 0, 1, P->mode, 1, 0, UI_WIDTH);
        const int on = !(P->tflags & E16_TT_BLINK) || (ms / 400) % 2;
        if ((P->tflags & E16_TT_INVERT) && on)
            for (int x = 0; x < UI_WIDTH; ++x)
                fb[0][x] ^= 0xFF;
    } else {
        text(fb, 0, 0, P->title, 1, 0, UI_WIDTH);
        for (int x = 0; x < UI_WIDTH; x += 2) /* a dotted rule under the title */
            fb[0][x] |= 0x80;
    }

    const int focused = u.focus >= 0 && u.focus_page == sp && (P->c[u.focus].flags & E16_F_ON);
    const int lit = focused && ms - u.touch_ms < u.focus_tenths * 100u;
    const struct ctl* fc = focused ? &P->c[u.focus] : 0;

    /* the lower half: the touched control's list or view, a pinned view, or the labels */
    const struct view* V = 0;
    int list = 0;
    if (lit && (fc->flags & E16_F_LIST) && u.ls.page == sp && u.ls.i == u.focus)
        list = 1;
    else if (lit && u.views && fc->view < E16_VIEWS && u.vw[fc->view].kind)
        V = &u.vw[fc->view];
    else if (!lit && sp == 0 && u.pinned < E16_VIEWS && u.vw[u.pinned].kind)
        V = &u.vw[u.pinned];
    if (list)
        draw_list(fb);
    else if (V)
        draw_view(fb, V, ms);
    else
        draw_grid(fb, P, lit);

    if ((int32_t)(u.note_until - ms) > 0)
        centred(fb, 2, u.note, 1);
    else if (fc) {
        char v[E16_TEXT_MAX + 6];
        value_text(fc, v);
        if (list || V) { /* no label shows which control this is: its name leads the line */
            char line1[E16_NAME_MAX + 3 + E16_DESC_MAX + 1];
            strcpy(line1, fc->name);
            strcat(line1, ": ");
            strcat(line1, fc->desc);
            scroll(fb, 1, line1, ms);
        } else
            scroll(fb, 1, fc->desc, ms);
        centred(fb, 2, v, 2);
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
