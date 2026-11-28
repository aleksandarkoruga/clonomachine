/* The E16's side of the link: see ui.h and e16/proto.h.
 *
 * The screen: the title on the top line; under it what the control last touched does (scrolling
 * when it's longer than the line) and its value large, or a status line from the board; the lower
 * half is the 16 labels as the encoders sit, 4 by 4, each with its value as a thin bar under it,
 * the touched one inverted (its label is its name: the line under the title doesn't repeat it).
 * Holding Shift shows page 1 (the board fills it: instruments, banks) if the board sent one.
 *
 * The rings: the control's colour, a dim track all around and the value lit over it: from the
 * start of the arc, from its middle for a bipolar control, in sections for one with up to 16
 * steps (state i of n fills (i + 1) / n). The touched ring's track is brighter. */
#include "ui.h"

#include <string.h>

#include "../proto.h"
#include "font.h" /* the SDK's 5x7 font (examples/common), public domain */

/* Where the arc starts on the ring and which way it runs (LED numbers): to check on the unit. */
#define ARC_START 0
#define ARC_DIR 1

#define E16_FW_MAJOR 0 /* this firmware's version, in the HELLO answer */
#define E16_FW_MINOR 1

#define TRACK 14        /* the dim track, of 256 */
#define TRACK_FOCUS 40  /* the touched ring's */
#define QN 32

struct ctl {
    uint8_t flags, steps, style, r, g, b, mark_on;
    uint16_t v, mark;
    char label[E16_LABEL_MAX + 1], name[E16_NAME_MAX + 1], text[E16_TEXT_MAX + 1];
    char desc[E16_DESC_MAX + 1];
};
struct page {
    uint8_t set, r, g, b;
    char title[E16_TITLE_MAX + 1];
    struct ctl c[E16_ENCODERS];
};

static struct {
    ui_send_fn send;
    struct page p[E16_PAGES];
    int usb, hello, shift, focus, focus_page, reply;
    uint32_t touch_ms, note_until, beat_ms, beat_len, scroll_ms;
    char note[E16_NOTE_MAX + 1];
    uint8_t bright, accel, focus_tenths;
    uint32_t step_ms[E16_ENCODERS];
    int pend[E16_ENCODERS]; /* steps not sent yet */
    uint8_t q[QN][3];       /* notes waiting, in order */
    int qh, qn;
} u;

void ui_init(ui_send_fn send) {
    memset(&u, 0, sizeof(u));
    u.send = send;
    u.focus = -1;
    u.bright = 80, u.accel = 2, u.focus_tenths = 15, u.beat_len = 500;
}

static int shown(void) { return u.shift && u.p[1].set; }

/* ---- what the board says ---- */

static int byte(const uint8_t** p, const uint8_t* end) { return *p < end ? *(*p)++ : -1; }

static int v14(const uint8_t** p, const uint8_t* end) {
    const int hi = byte(p, end), lo = byte(p, end);
    return hi < 0 || lo < 0 ? -1 : (hi << 7) | lo;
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
        break;
    }
    case E16_CTRL: {
        const int pg = byte(&p, end), i = byte(&p, end);
        struct ctl* c = ctl_at(pg, i);
        if (!c)
            return;
        struct ctl n = *c;
        const int fl = byte(&p, end), st = byte(&p, end), sy = byte(&p, end);
        const int r = byte(&p, end), g = byte(&p, end), b = byte(&p, end);
        if (b < 0 || str(&p, end, n.label, E16_LABEL_MAX, 0) || str(&p, end, n.name, E16_NAME_MAX, 0))
            return;
        n.flags = (uint8_t)fl, n.steps = (uint8_t)st, n.style = (uint8_t)sy;
        n.r = (uint8_t)r, n.g = (uint8_t)g, n.b = (uint8_t)b;
        *c = n;
        break;
    }
    case E16_VALUE: {
        const int pg = byte(&p, end), i = byte(&p, end);
        struct ctl* c = ctl_at(pg, i);
        const int v = v14(&p, end);
        char text[E16_TEXT_MAX + 1];
        int n = 0;
        if (!c || v < 0 || str(&p, end, text, E16_TEXT_MAX, &n))
            return;
        c->v = (uint16_t)v;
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
        const int br = byte(&p, end), ac = byte(&p, end), fo = byte(&p, end);
        if (fo < 0)
            return;
        u.bright = (uint8_t)br, u.accel = (uint8_t)(ac > 3 ? 3 : ac), u.focus_tenths = (uint8_t)fo;
        break;
    }
    case E16_BEAT: {
        const uint32_t d = ms - u.beat_ms;
        if (d >= 150 && d <= 2000)
            u.beat_len = d;
        u.beat_ms = ms;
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
        u.hello = 0, u.reply = 0, u.focus = -1, u.qn = 0, u.note_until = 0;
        memset(u.p, 0, sizeof(u.p));
        memset(u.pend, 0, sizeof(u.pend));
    }
}

static void touch(int enc, uint32_t ms) {
    if (enc != u.focus || u.focus_page != shown())
        u.scroll_ms = ms; /* another control: its line starts from the beginning */
    u.focus = enc, u.focus_page = shown(), u.touch_ms = ms;
}

static void queue(uint8_t a, uint8_t b, uint8_t c) {
    if (u.qn >= QN)
        return;
    uint8_t* e = u.q[(u.qh + u.qn++) % QN];
    e[0] = a, e[1] = b, e[2] = c;
}

static void turns_to_queue(void) { /* before a press or release: the order stays */
    for (int i = 0; i < E16_ENCODERS; ++i)
        while (u.pend[i] && u.qn < QN) {
            const int d = u.pend[i] > 63 ? 63 : u.pend[i] < -63 ? -63 : u.pend[i];
            queue(0xB0, (uint8_t)i, (uint8_t)(64 + d));
            u.pend[i] -= d;
        }
}

void ui_turn(int enc, int steps, uint32_t ms) {
    if (enc < 0 || enc >= E16_ENCODERS || !steps)
        return;
    /* acceleration: quick steps count more */
    const uint32_t dt = ms - u.step_ms[enc];
    u.step_ms[enc] = ms;
    static const uint8_t fast[4][3] = {{0, 0, 0}, {0, 0, 20}, {0, 10, 25}, {8, 15, 30}};
    const int f = dt < fast[u.accel][0] ? 8 : dt < fast[u.accel][1] ? 4 : dt < fast[u.accel][2] ? 2 : 1;
    int s = u.pend[enc] + steps * f;
    u.pend[enc] = s > 1000 ? 1000 : s < -1000 ? -1000 : s;
    touch(enc, ms);
}

void ui_push(int enc, int down, uint32_t ms) {
    if (enc < 0 || enc >= E16_ENCODERS)
        return;
    turns_to_queue();
    if (down)
        queue(0x90, (uint8_t)enc, 127), touch(enc, ms);
    else
        queue(0x80, (uint8_t)enc, 0);
}

void ui_shift(int down, uint32_t ms) {
    (void)ms;
    turns_to_queue();
    u.shift = down;
    if (down)
        queue(0x90, E16_SHIFT_NOTE, 127);
    else
        queue(0x80, E16_SHIFT_NOTE, 0);
}

void ui_tick(uint32_t ms) {
    (void)ms;
    if (!u.usb) {
        u.qn = 0;
        memset(u.pend, 0, sizeof(u.pend));
        return;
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

/* ---- the screen ---- */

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
static void text(uint8_t fb[UI_PAGES][UI_WIDTH], int pg, int x, const char* s, int scale, int x0, int x1) {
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

static void centred(uint8_t fb[UI_PAGES][UI_WIDTH], int pg, const char* s, int scale) {
    const int w = text_w(s, scale);
    text(fb, pg, w >= UI_WIDTH ? 0 : (UI_WIDTH - w) / 2, s, scale, 0, UI_WIDTH);
}

/* a line on page pg: as it is when it fits, else scrolling round (a pause at the start) */
#define SCROLL_PX_S 40
#define SCROLL_WAIT 900
#define SCROLL_GAP 30
static void scroll(uint8_t fb[UI_PAGES][UI_WIDTH], int pg, const char* s, uint32_t ms) {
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
    text(fb, 0, 0, P->title, 1, 0, UI_WIDTH);
    for (int x = 0; x < UI_WIDTH; x += 2) /* a dotted rule under the title */
        fb[0][x] |= 0x80;

    const int lit = u.focus >= 0 && u.focus_page == sp && ms - u.touch_ms < u.focus_tenths * 100u;
    if ((int32_t)(u.note_until - ms) > 0)
        centred(fb, 2, u.note, 1);
    else if (u.focus >= 0 && u.focus_page == sp && (P->c[u.focus].flags & E16_F_ON)) {
        const struct ctl* c = &P->c[u.focus];
        char v[E16_TEXT_MAX + 6];
        value_text(c, v);
        scroll(fb, 1, c->desc, ms);
        centred(fb, 2, v, 2);
    }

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

/* ---- the rings ---- */

static int phys(int j) { return (ARC_START + ARC_DIR * j + UI_LEDS) & (UI_LEDS - 1); }

static void put(uint8_t rgb[UI_RINGS][UI_LEDS][3], int ring, int j, const struct ctl* c, int lvl) {
    const uint32_t k = (uint32_t)lvl * u.bright;
    uint8_t* o = rgb[ring][phys(j)];
    o[0] = (uint8_t)(c->r * k * UI_LED_MAX / (127u * 256u * 127u));
    o[1] = (uint8_t)(c->g * k * UI_LED_MAX / (127u * 256u * 127u));
    o[2] = (uint8_t)(c->b * k * UI_LED_MAX / (127u * 256u * 127u));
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

void ui_leds(uint8_t rgb[UI_RINGS][UI_LEDS][3], uint32_t ms) {
    memset(rgb, 0, UI_RINGS * UI_LEDS * 3);
    if (!u.usb || !u.hello) { /* waiting: one dim dot going round */
        static const struct ctl white = {.r = 127, .g = 127, .b = 127};
        for (int r = 0; r < UI_RINGS; ++r)
            put(rgb, r, (int)((ms / 90 + (uint32_t)r) % UI_LEDS), &white, 30);
        return;
    }
    const int sp = shown();
    const int lit = u.focus_page == sp && ms - u.touch_ms < u.focus_tenths * 100u;
    for (int r = 0; r < UI_RINGS; ++r) {
        const struct ctl* c = &u.p[sp].c[r];
        if (!(c->flags & E16_F_ON))
            continue;
        const int track = lit && r == u.focus ? TRACK_FOCUS : TRACK;
        const int top = style_level(c->style, ms);
        const int a = (int)((uint32_t)c->v * (UI_LEDS * 256) / 16383u); /* 0..4096, 1/256 LED */
        for (int j = 0; j < UI_LEDS; ++j) {
            int amt; /* of 256: how much of LED j the value covers */
            if (c->steps >= 2 && c->steps <= UI_LEDS) {
                const int n = c->steps, st = (c->v * (n - 1) + 8191) / 16383;
                amt = j < ((st + 1) * 2 * UI_LEDS + n) / (2 * n) ? 256 : 0;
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
            put(rgb, r, j, c, track + (top - track) * amt / 256);
        }
        if (c->mark_on) {
            static const struct ctl white = {.r = 127, .g = 127, .b = 127};
            put(rgb, r, (c->mark * UI_LEDS / 16384) & (UI_LEDS - 1), &white, 200);
        }
    }
}
