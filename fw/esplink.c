/* The on-board ESP32 runs the break cutter (procedural, see the ESP firmware) and talks to the
 * sampler over its UART at 3 Mbaud, both ways in the SLIP + CRC-8 event frames of
 * include/sampler_events.h.
 *
 * ESP -> FPGA: EV_HELLO at least once a second (the link is up while they keep coming) and the
 * cut events (EV_RAW_PARAM / EV_LOAD_BUF ...), handled like the console's. Anything aimed at
 * voice 0 is dropped while MIDI owns it (drum page pitch bend above the centre), and the ESP
 * can't move the transport (BPM / START / STOP / CLOCK from it are ignored).
 *
 * The hello carries a signature (a = 'E', b = 'S', value = protocol version 1), so noise from
 * the ESP's boot can't bring the link up.
 *
 * "esp sim 1": the PC stands in for the ESP on the USB console (host/cutter_live.py): the same
 * frames go both ways there, mixed into the console text (0xC0-delimited).
 *
 * FPGA -> ESP, only while the link is up (before that the ESP may sit in its ROM or a stock
 * MicroPython prompt, which must not get bytes): EV_TICK on every 32nd (from the MIDI clock
 * while it runs, from the engine's beat otherwise), EV_BPM, EV_START / EV_STOP, EV_OWNER and
 * the MIDI messages of the cutter channel (midimap.json "cutterChannel"), EV_LOAD_BUF with the
 * drum page's sample knob (the cutter's base sample); bpm, owner and base sample again once a
 * second so a restarted ESP catches up.
 *
 * After a crash (a panic, a watchdog, a brownout) the ESP restarts and sends its crash record
 * (include/esp_crash.h: why, where, the CPU state, a backtrace, the top of the stack) in
 * EV_ESP_CRASH pieces until it is told the record is on the card: it goes to
 * /logs/esp_crash_NNN.txt (written safely: a temporary file read back, then renamed); "esp crash"
 * shows it, "esp log 0" keeps records off the card.
 */
#include "esplink.h"
#include "synth.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <generated/csr.h>
#include <libbase/uart.h> /* UART_EV_RX, uart_write: the console */

#include "../include/sampler_events.h"
#include "../include/sampler_regs.h"
#include "e16.h"
#include "engine.h"
#include "esplog.h"
#include "fatfs/ff.h"
#include "mapping.h"
#include "samples.h"
#include "slip.h"
#include "slot.h"

/* the cutter channel's CCs as last forwarded (value + 1, 0 none): the cutter keeps them on the
   ESP, which forgets them when it restarts; they go again when the link comes up (fw/state.c
   restores them after a power cycle, fw/twister.c shows them) */
static uint8_t g_cutcc[128];
static uint8_t g_cutch, g_cutcc_seen;
static void cut_note(uint8_t st, uint8_t d1, uint8_t d2) {
    if ((st & 0xF0) == 0xB0) {
        g_cutcc[d1 & 127] = (uint8_t)((d2 & 127) + 1);
        g_cutch = st & 0xF;
        g_cutcc_seen = 1;
    }
}
int esplink_cutter_cc(int cc) { return cc >= 0 && cc < 128 && g_cutcc[cc] ? g_cutcc[cc] - 1 : -1; }
/* the rhythm and time pages at rest (0; the time page's memory and forecast at 64) with their
   switches on (46, 62), page 1 at the centre (esp/cutter/cutter.h CX_DEFAULT); the phrase as the
   ESP starts it (esp/cutter/cutter.c params_default): 4 bars (CC 25), 4 phrases a section (CC 26 64) */
int esplink_cutter_default(int cc) {
    return cc == 25 ? 4 : cc == 46 || cc == 62 ? 127 : cc == 49 || cc == 50 ? 64 : cc >= 31 && cc < 63 ? 0 : 64;
}
int esplink_cutter_cc_def(int cc) {
    const int v = esplink_cutter_cc(cc);
    return v < 0 ? esplink_cutter_default(cc) : v;
}

#ifdef CSR_ESP_UART_BASE

#define LINK_TIMEOUT (2 * 48000)  /* samples without a hello: the link is down */
#define MIDI_CLOCK_GONE (12000)   /* 250 ms without a MIDI-clock 32nd: ticks from the engine */

static struct slip g_rx;
static uint8_t g_ring[1024];      /* bytes received inside SD reads */
static uint32_t g_ring_r, g_ring_w;
enum { ESP, SIM, NPATHS }; /* the ESP's UART, the PC on the console ("esp sim 1") */
static struct {
    int up, playing, stopped, have_step; /* up: either path; stopped: a Stop came, no Start since */
    int sim, path_up[NPATHS];
    int n16[NUM_SLOTS], base_buf[NUM_SLOTS]; /* per voice: its loop's 16ths; its sample knob + 1, 0 unset */
    uint32_t hello_at[NPATHS], refresh_at, midi_at, version;
    uint32_t step, last_x;
    uint32_t tx_frames, tx_drops, dropped, ring_drops, ticks;
    uint32_t ups, downs;  /* the ESP's link came up / went down (a restarted or stuck ESP) */
    int why;              /* its hello's chan: why it last started, where it was stuck */
} g;

/* the ESP's crash records */
static struct {
    union {
        struct esp_crash r;
        uint8_t b[ESP_CRASH_CHUNKS * 4];
    } u;
    uint8_t got[ESP_CRASH_CHUNKS];
    int seq, n;            /* the record being collected (its seq & 255, -1 none), pieces got */
    int ready;             /* a whole one waiting to be written */
    uint32_t written_sum;  /* the last one written (or kept off the card): its resends are only acked */
    uint32_t fail_at;      /* a failed write: not again for a minute */
    uint32_t records, bad; /* records received, broken ones */
    int log_on;            /* "esp log 0": not to the card */
    char file[40];         /* the last log written */
} g_cr = {.seq = -1, .log_on = 1};
static char g_crash_text[ESPLOG_MAX];

static uint32_t now(void) { return eng_status(SMP_SG_SAMPLES); }

/* ---- transmit ---------------------------------------------------------------------------- */
static int put(int path, uint8_t c) {
    if (path == SIM) {
        uart_write((char)c); /* raw: no newline translation */
        return 1;
    }
    if (esp_uart_txfull_read())
        return 0;
    esp_uart_rxtx_write(c);
    return 1;
}

static void send_on(int path, const uint8_t* raw, int len) {
    int ok = put(path, SLIP_END);
    for (int i = 0; i < len && ok; ++i) {
        const uint8_t c = raw[i];
        if (c == SLIP_END)
            ok = put(path, SLIP_ESC) && put(path, SLIP_ESC_END);
        else if (c == SLIP_ESC)
            ok = put(path, SLIP_ESC) && put(path, SLIP_ESC_ESC);
        else
            ok = put(path, c);
    }
    ok = ok && put(path, SLIP_END);
    if (ok)
        ++g.tx_frames;
    else
        ++g.tx_drops; /* TX FIFO full: the frame is cut short, the ESP's CRC drops it */
}

static void send(const struct smp_event* ev, int n) {
    uint8_t raw[8 * 4 + 1];
    memcpy(raw, ev, (size_t)(8 * n));
    raw[8 * n] = smp_crc8(raw, (unsigned)(8 * n));
    for (int p = 0; p < NPATHS; ++p)
        if (g.path_up[p])
            send_on(p, raw, 8 * n + 1);
}

static void send1(uint8_t type, uint8_t chan, uint8_t a, uint8_t b, int32_t value) {
    const struct smp_event e = {type, chan, a, b, value};
    send(&e, 1);
}

/* per voice (its cutter's): EV_OWNER, its value the sixteenths of the sample the voice plays (the
   cutter's grid for pos), and its sample knob */
static void send_state(void) {
    send1(EV_BPM, 0, 0, 0, (int32_t)g_bpm_milli);
    for (int s = 0; s < NUM_SLOTS; ++s) {
        g.n16[s] = (int)slot_sixteenths(s);
        send1(EV_OWNER, 0, (uint8_t)s, (uint8_t)g_cutter_on[s], g.n16[s]);
        if (g.base_buf[s] > 0)
            send1(EV_LOAD_BUF, 0, (uint8_t)s, (uint8_t)(g.base_buf[s] - 1), 0);
    }
    synth_esp_state(); /* the harmony generator's parameters */
}
static int n16_changed(void) {
    for (int s = 0; s < NUM_SLOTS; ++s)
        if ((int)slot_sixteenths(s) != g.n16[s])
            return 1;
    return 0;
}

static void tick(uint32_t step, int source) {
    g.step = step;
    g.have_step = 1;
    ++g.ticks;
    if (g.playing)
        synth_harm_tick(step); /* a harmony offset due on this 32nd: before the notes of the step */
    synth_gen_tick(step);      /* the synced generator LFOs step on it (stopped too: they run, as LFOs do) */
    send1(EV_TICK, (uint8_t)source, (uint8_t)g.playing, 0, (int32_t)step);
    e16_tick32(step, g.playing); /* its beat, bar and cutter views */
}

/* ---- receive ----------------------------------------------------------------------------- */
/* the hello's chan (include/sampler_events.h): ESP-IDF's reset reasons, the link task's W_* */
static const char* reset_name(int r) {
    static const char* const n[] = {"unknown", "power on", "reset pin", "restart", "a crash (panic)",
                                    "interrupt watchdog", "task watchdog (stuck)", "watchdog", "deep sleep",
                                    "brownout (low supply)", "SDIO"};
    return r >= 0 && r < (int)(sizeof(n) / sizeof(n[0])) ? n[r] : "other";
}
static const char* where_name(int w) {
    static const char* const n[] = {"", "waiting", "mutex", "uart read", "cut_rx", "harm_rx",
                                    "harmony out", "cut due", "uart write", "hello", "gen_rx",
                                    "generators out"};
    return w >= 0 && w < (int)(sizeof(n) / sizeof(n[0])) ? n[w] : "?";
}

/* ---- the ESP's crash records ------------------------------------------------------------------ */
static void crash_ack(void) { send1(EV_ESP_CRASH, (uint8_t)(g_cr.u.r.seq & 255), 255, 0, 0); }

static void crash_piece(const struct smp_event* e) {
    if (g_cr.ready || e->a >= ESP_CRASH_CHUNKS || e->b != ESP_CRASH_CHUNKS)
        return; /* one waiting to be written: its resends wait too */
    if (e->chan != g_cr.seq) {
        g_cr.seq = e->chan;
        g_cr.n = 0;
        memset(g_cr.got, 0, sizeof(g_cr.got));
    }
    for (int k = 0; k < 4; ++k)
        g_cr.u.b[4 * e->a + k] = (uint8_t)((uint32_t)e->value >> (8 * k));
    if (!g_cr.got[e->a]) {
        g_cr.got[e->a] = 1;
        ++g_cr.n;
    }
    if (g_cr.n < (int)ESP_CRASH_CHUNKS)
        return;
    g_cr.n = 0;
    memset(g_cr.got, 0, sizeof(g_cr.got));
    if (!esplog_valid(&g_cr.u.r)) {
        ++g_cr.bad;
        return;
    }
    if (g_cr.written_sum && g_cr.u.r.sum == g_cr.written_sum)
        crash_ack(); /* written already: our ack was lost */
    else
        g_cr.ready = 1;
}

/* a new log file, safely: a temporary one read back, then renamed to the first free number */
#define LOG_DIR "/logs"
#define LOG_TMP LOG_DIR "/_writing.tmp"
static void card_break(void) { /* MIDI, OSC and the synth go on between the steps */
    if (samples_idle_hook)
        samples_idle_hook();
}
static int log_write(const char* text, int len) {
    static char chk[256];
    char path[40];
    FILINFO fi;
    f_mkdir(LOG_DIR); /* fails harmlessly when it exists */
    int k = 1;
    for (; k < 1000; ++k) {
        snprintf(path, sizeof(path), LOG_DIR "/esp_crash_%03d.txt", k);
        if (f_stat(path, &fi) != FR_OK)
            break;
    }
    if (k >= 1000)
        return 0;
    card_break();
    f_unlink(LOG_TMP);
    FIL f;
    UINT w = 0;
    FRESULT r = f_open(&f, LOG_TMP, FA_CREATE_ALWAYS | FA_WRITE);
    if (r == FR_OK) {
        r = f_write(&f, text, (UINT)len, &w);
        const FRESULT rc = f_close(&f);
        if (r == FR_OK)
            r = rc;
    }
    if (r != FR_OK || w != (UINT)len) {
        printf("esp: crash log not written (%d)\n", (int)r);
        samples_sd_recover();
        f_unlink(LOG_TMP);
        return 0;
    }
    card_break();
    int same = f_open(&f, LOG_TMP, FA_READ) == FR_OK;
    if (same) {
        for (int off = 0; same && off < len;) {
            const int n = len - off > (int)sizeof(chk) ? (int)sizeof(chk) : len - off;
            UINT got = 0;
            same = f_read(&f, chk, (UINT)n, &got) == FR_OK && got == (UINT)n && !memcmp(chk, text + off, (size_t)n);
            off += n;
        }
        f_close(&f);
    }
    if (!same) {
        printf("esp: crash log read back different: not kept\n");
        f_unlink(LOG_TMP);
        return 0;
    }
    card_break();
    r = f_rename(LOG_TMP, path);
    if (r != FR_OK) {
        printf("esp: crash log not renamed (%d): it stays in " LOG_TMP "\n", (int)r);
        return 0;
    }
    strcpy(g_cr.file, path);
    return 1;
}

static void crash_write(void) {
    const int len = esplog_format(&g_cr.u.r, now() / 48, g_crash_text, sizeof(g_crash_text));
    if (!g_cr.fail_at)
        printf("esp: the ESP restarted after %s (its crash %lu): crash record received\n",
               reset_name((int)g_cr.u.r.reason), (unsigned long)g_cr.u.r.seq);
    if (!g_cr.log_on)
        printf("esp: not written (esp log 0); esp crash shows it\n");
    else if (!samples_card_ok() || !log_write(g_crash_text, len)) {
        if (!samples_card_ok())
            printf("esp: no card: the crash log waits (esp crash shows it)\n");
        g_cr.fail_at = now() | 1; /* again in a minute; the ESP keeps sending it */
        return;
    } else
        printf("esp: crash log %s\n", g_cr.file);
    ++g_cr.records;
    g_cr.fail_at = 0;
    g_cr.written_sum = g_cr.u.r.sum;
    g_cr.ready = 0;
    crash_ack();
}

static int allowed(const struct smp_event* e, int path) {
    switch (e->type) {
    case EV_HELLO:
        if (e->a != 'E' || e->b != 'S' || e->value != 1)
            return 0;
        g.hello_at[path] = now();
        if (!g.path_up[path]) {
            g.path_up[path] = 1;
            g.up = 1;
            g.version = (uint32_t)e->value;
            if (path == ESP) {
                ++g.ups;
                g.why = e->chan;
                if (g.ups > 1) /* not the first: it restarted (or came back) */
                    printf("esp: link up again (%lu), the ESP started after: %s%s%s\n", (unsigned long)g.ups,
                           reset_name(e->chan & 15), (e->chan >> 4) ? ", stuck in " : "", where_name(e->chan >> 4));
            }
            send_state();
            for (int cc = 0; cc < 128; ++cc) /* the cutter's knobs as they were */
                if (g_cutcc[cc])
                    send1(EV_CC, g_cutch, (uint8_t)cc, (uint8_t)(g_cutcc[cc] - 1), 0);
        }
        return 0;
    case EV_ESP_CRASH:
        crash_piece(e);
        return 0;
    case EV_BPM: case EV_START: case EV_STOP: case EV_CLOCK: case EV_TICK: case EV_OWNER:
        return 0; /* the transport is the FPGA's */
    case EV_RAW_PARAM: case EV_LOAD_BUF: /* a cutter's, for a voice it doesn't play (any more) */
        return !(e->a < NUM_SLOTS && !g_cutter_on[e->a]);
    case EV_GEN: /* the synth's generator LFOs (its chan is the LFO and epoch, no MIDI channel) */
        return 1;
    default: /* channel events: Monomachine table, channel 10 (9 here) is voice 0 */
        return !(e->chan == 9 && !g_cutter_on[0]);
    }
}

static void event_in(const struct smp_event* e, int path) {
    if (allowed(e, path))
        mapping_cutter_event(e);
    else if (e->type != EV_HELLO && e->type != EV_ESP_CRASH)
        ++g.dropped;
}

static void byte_in(uint8_t c) {
    if (!slip_feed(&g_rx, c))
        return;
    for (unsigned i = 0; i + 8 < g_rx.len; i += 8) {
        struct smp_event e;
        memcpy(&e, g_rx.buf + i, 8);
        event_in(&e, ESP);
    }
}

int esplink_sim(void) { return g.sim; }
int esplink_link_up(void) { return g.path_up[ESP]; }
void esplink_sim_event(const struct smp_event* e) { event_in(e, SIM); }
void esplink_set_sim(int on) {
    g.sim = on;
    if (!on)
        g.path_up[SIM] = 0;
}

void esplink_drain(void) {
    while (!esp_uart_rxempty_read()) {
        const uint8_t c = (uint8_t)esp_uart_rxtx_read();
        esp_uart_ev_pending_write(UART_EV_RX);
        if (g_ring_w - g_ring_r < sizeof(g_ring))
            g_ring[g_ring_w++ & (sizeof(g_ring) - 1)] = c;
        else
            ++g.ring_drops;
    }
}

void esplink_poll(void) {
    esplink_drain();
    while (g_ring_r != g_ring_w)
        byte_in(g_ring[g_ring_r++ & (sizeof(g_ring) - 1)]);
    const uint32_t t = now();
    for (int p = 0; p < NPATHS; ++p)
        if (g.path_up[p] && t - g.hello_at[p] > LINK_TIMEOUT) {
            g.path_up[p] = 0;
            if (p == ESP) {
                ++g.downs;
                printf("esp: link down (no hello for 2 s)\n");
            }
        }
    g.up = g.path_up[ESP] || g.path_up[SIM];
    if (g_cr.ready && (!g_cr.fail_at || t - g_cr.fail_at > 60u * 48000u))
        crash_write();
    if (!g.up)
        return;
    if (t - g.refresh_at > 48000 || n16_changed()) {
        g.refresh_at = t;
        send_state();
    }
    /* no MIDI clock: a 32nd = an eighth of the engine's beat */
    if (t - g.midi_at > MIDI_CLOCK_GONE) {
        const uint32_t step = (eng_status(SMP_SG_BEAT_HI) << 3) | (eng_status(SMP_SG_BEAT_LO) >> 29);
        if (!g.have_step || step != g.step) {
            g.playing = !g.stopped;
            tick(step, 0);
        }
    }
}

/* ---- from the rest of the firmware ------------------------------------------------------- */
/* every 3rd clock is a 32nd; when lost clocks jump over one, the next clock still sends
   the step it belongs to */
void esplink_midi_tick(uint32_t x) {
    const uint32_t t = now();
    const int fresh = t - g.midi_at > MIDI_CLOCK_GONE;
    g.midi_at = t;
    g.playing = !g.stopped; /* clock without a Start (it was running before we booted): playing */
    if (fresh || x == 0 || x / 3 != g.last_x / 3)
        tick(x / 3, 1);
    g.last_x = x;
}

void esplink_transport(int start) {
    g.stopped = !start;
    g.playing = start;
    synth_harm_transport();
    send1(start ? EV_START : EV_STOP, 0, 0, 0, 0);
}

void esplink_base_buf(int slot, int buf) {
    if (slot < 0 || slot >= NUM_SLOTS)
        return;
    g.base_buf[slot] = buf + 1;
    send1(EV_LOAD_BUF, 0, (uint8_t)slot, (uint8_t)buf, 0);
}

void esplink_owner(int slot, int cutter) {
    send1(EV_OWNER, 0, (uint8_t)slot, (uint8_t)cutter, slot >= 0 && slot < NUM_SLOTS ? (int32_t)slot_sixteenths(slot) : 0);
}

void esplink_syn_param(int p, int32_t v) { send1(EV_SYN_PARAM, 0, (uint8_t)p, 0, v); }
void esplink_syn_trig(void) { send1(EV_SYN_TRIG, 0, 0, 0, 0); }
void esplink_event(const struct smp_event* e) { send(e, 1); }
void esplink_cutter_mod(int cc, int v) {
    const int ch = g_cutcc_seen ? g_cutch : mapping_cutter_channel();
    if (ch >= 0 && ch < 16)
        send1(EV_CC, (uint8_t)ch, (uint8_t)(cc & 127), (uint8_t)(v < 0 ? 0 : v > 127 ? 127 : v), 0);
}

void esplink_forward_midi(uint8_t st, uint8_t d1, uint8_t d2) {
    const uint8_t chan = st & 0xF;
    cut_note(st, d1, d2);
    switch (st & 0xF0) {
    case 0x90: send1(d2 ? EV_NOTE_ON : EV_NOTE_OFF, chan, d1, d2, 0); break;
    case 0x80: send1(EV_NOTE_OFF, chan, d1, d2, 0); break;
    case 0xB0: send1(EV_CC, chan, d1, d2, 0); break;
    case 0xC0: send1(EV_PC, chan, d1, 0, 0); break;
    case 0xE0: send1(EV_BEND, chan, 0, 0, d1 | (d2 << 7)); break;
    default: break;
    }
}

void esplink_console(int argc, char** argv) {
    const char* c = argc > 1 ? argv[1] : "";
    if (!strcmp(c, "sim") && argc > 2)
        esplink_set_sim(atoi(argv[2]));
    else if (!strcmp(c, "crash"))
        printf("%s", g_crash_text[0] ? g_crash_text : "esp: no crash record since the board started\n");
    else if (!strcmp(c, "log") && argc > 2) {
        g_cr.log_on = atoi(argv[2]) != 0;
        printf("esp: crash records %s\n", g_cr.log_on ? "go to the card (/logs)" : "stay off the card");
    } else if (*c)
        printf("esp | sim <0|1> | crash (the last crash record) | log <0|1> (crash records to the card)\n");
    else
        esplink_status();
}

void esplink_status(void) {
    printf("esp: link %s", g.path_up[ESP] ? "up" : "down (no hello from the ESP)");
    if (g.sim)
        printf(", PC stand-in on the console %s", g.path_up[SIM] ? "up" : "waiting for its hello");
    if (g.up)
        printf(" (protocol %lu)", (unsigned long)g.version);
    if (g.ups)
        printf(", up %lu times, down %lu; the ESP started after: %s%s%s", (unsigned long)g.ups, (unsigned long)g.downs,
               reset_name(g.why & 15), (g.why >> 4) ? ", stuck in " : "", where_name(g.why >> 4));
    if (g_cr.records || g_cr.bad || g_cr.ready)
        printf("\n     crash records: %lu (%lu broken)%s%s%s", (unsigned long)g_cr.records, (unsigned long)g_cr.bad,
               g_cr.file[0] ? ", last log " : "", g_cr.file, g_cr.ready ? ", one waiting to be written" : "");
    printf("\n     rx %lu frames / %lu bad, %lu events dropped (for a voice MIDI plays, or transport)\n",
           (unsigned long)g_rx.frames, (unsigned long)g_rx.crc_errors, (unsigned long)g.dropped);
    printf("     tx %lu frames / %lu cut short, ticks %lu (step %lu, %s, %s)  ring drops %lu  voices 0 1 2: %s %s %s\n",
           (unsigned long)g.tx_frames, (unsigned long)g.tx_drops, (unsigned long)g.ticks, (unsigned long)g.step,
           now() - g.midi_at > MIDI_CLOCK_GONE ? "engine beat" : "MIDI clock", g.playing ? "playing" : "stopped",
           (unsigned long)g.ring_drops, g_cutter_on[0] ? "cutter" : "MIDI", g_cutter_on[1] ? "cutter" : "MIDI",
           g_cutter_on[2] ? "cutter" : "MIDI");
}

#else
void esplink_poll(void) {}
void esplink_drain(void) {}
void esplink_midi_tick(uint32_t x) { (void)x; }
void esplink_transport(int start) { (void)start; }
void esplink_owner(int slot, int cutter) { (void)slot; (void)cutter; }
void esplink_base_buf(int slot, int buf) { (void)slot, (void)buf; }
void esplink_forward_midi(uint8_t st, uint8_t d1, uint8_t d2) { cut_note(st, d1, d2); }
void esplink_syn_param(int p, int32_t v) { (void)p; (void)v; }
void esplink_syn_trig(void) {}
void esplink_cutter_mod(int cc, int v) { (void)cc, (void)v; }
void esplink_status(void) { printf("esp: no ESP UART in this gateware\n"); }
void esplink_console(int argc, char** argv) { (void)argc, (void)argv, esplink_status(); }
int esplink_sim(void) { return 0; }
void esplink_sim_event(const struct smp_event* e) { mapping_cutter_event(e); }
void esplink_set_sim(int on) { (void)on; }
#endif
