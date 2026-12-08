/* MicroPython module "cutter": the break cutters (esp/cutter/cutter.c), the harmony generator
 * (esp/harmony/harmony.c) and the synth LFOs' generators (esp/gen/genlink.c) on the ULX3S's
 * on-board ESP32, talking to the FPGA (fw/esplink.c) at
 * 3 Mbaud in the SLIP + CRC-8 event frames of include/sampler_events.h.
 *
 * The ESP's UART0 pins (GPIO1 TX -> FPGA K4, GPIO3 RX <- FPGA K3) are the FPGA link. MicroPython's
 * REPL starts on them (115200, reachable through host/esp32/passthru.v); cutter.start() moves the
 * pins to UART1 at 3 Mbaud for the link and cuts UART0's RX off (constant high), so frames never
 * reach the REPL. cutter.stop() gives the pins back to UART0.
 *
 * Three cutters, one per sampler voice (0 the drums, 1 and 2 the melodies), each with its own dice
 * (seed), its own sample, loop length and heard history; the cutter channel's CCs, notes and bend
 * set all three alike (shared settings). Each plays its voice only while the FPGA hands it over
 * (EV_OWNER for that voice).
 *
 * A task on core 1 (above MicroPython's) does all the cutting: it wakes on received bytes, on a
 * one-shot esp_timer when a delayed frame (ratchet, tape stop) is due, and twice a second to send
 * the hello. The Python calls take the same mutex.
 *
 * The task is on the task watchdog: stuck for 3 s, the ESP restarts (the panic handler's reboot),
 * MicroPython starts the cutter again and the FPGA sends it everything when the link comes back.
 * Where it was (W_*) is kept in RTC memory over that restart, and the hellos tell the FPGA why
 * the ESP last started and where it was stuck (EV_HELLO's chan, include/sampler_events.h).
 * Any crash (a panic, a watchdog, a brownout) leaves a crash record (crash.c: the CPU state, a
 * backtrace, the top of the stack) that goes to the FPGA in EV_ESP_CRASH pieces every 3 s until
 * the FPGA says it has written it to the card.
 */
#include <string.h>

#include "py/runtime.h"

#include "driver/uart.h"
#include "esp_app_desc.h"
#include "esp_attr.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_task.h"
#include "esp_task_wdt.h"
#include "esp_rom_gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h" /* xTaskCreatePinnedToCore */
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "soc/gpio_sig_map.h"

#include "crash.h"
#include "cutter.h"
#include "genlink.h"
#include "harmony.h"

#define LINK_UART UART_NUM_1
#define LINK_BAUD 3000000
#define PIN_TX 1           /* ESP U0TXD pin -> FPGA K4 */
#define PIN_RX 3           /* ESP U0RXD pin <- FPGA K3 */
#define CONST_HIGH_IN 0x38 /* GPIO matrix: constant 1 as an input */
#define MARK_TIMER 1       /* our events in the UART event queue (type UART_EVENT_MAX) */
#define MARK_HELLO 2
#define WDT_MS 3000        /* the link task stuck this long: the ESP restarts */

/* where the link task is, for the hello after a watchdog restart */
enum { W_NONE, W_WAIT, W_MUTEX, W_READ, W_CUT_RX, W_HARM_RX, W_HARM_OUT, W_DUE, W_SEND, W_HELLO, W_GEN_RX,
       W_GEN_OUT, W_NUM };
static const char* const k_where[W_NUM] = {"", "waiting", "mutex", "uart read", "cut_rx", "harm_rx",
                                           "harmony out", "cut due", "uart write", "hello", "gen_rx",
                                           "generators out"};
RTC_NOINIT_ATTR static uint32_t g_where;
#define AT(w) (g_where = crash_where = (w))
static int g_boot_reason = -1, g_boot_where; /* esp_reset_reason() at the first start, W_* */

#define NCUT 3 /* the sampler voices */
static struct cutter g_cuts[NCUT];
#define g_c g_cuts[0] /* the drums' (status, the Python calls read it) */
static struct harmony g_h;
static struct genlink g_gl;
static int g_inited, g_running;
static SemaphoreHandle_t g_mutex;
static QueueHandle_t g_q;
static esp_timer_handle_t g_due, g_hello;
static TaskHandle_t g_task;
static struct {
    uint8_t buf[8 * 16 + 1];
    unsigned len;
    int esc, in_frame;
} g_rx;
static struct {
    uint32_t rx_frames, rx_bad, tx_frames, ticks;
    int64_t last_rx_us;
} g_st;

static double now_s(void) { return (double)esp_timer_get_time() / 1e6; }

/* ---- link ---------------------------------------------------------------------------------- */
static void send(const struct smp_event* ev, int n) {
    const uint32_t was = g_where;
    AT(W_SEND);
    uint8_t raw[8 * CUT_MAX_EV + 1], out[2 * sizeof(raw) + 2];
    memcpy(raw, ev, (size_t)n * 8);
    raw[8 * n] = smp_crc8(raw, (unsigned)(8 * n));
    unsigned k = 0;
    out[k++] = 0xC0;
    for (int i = 0; i <= 8 * n; ++i) {
        const uint8_t c = raw[i];
        if (c == 0xC0) {
            out[k++] = 0xDB;
            out[k++] = 0xDC;
        } else if (c == 0xDB) {
            out[k++] = 0xDB;
            out[k++] = 0xDD;
        } else
            out[k++] = c;
    }
    out[k++] = 0xC0;
    uart_write_bytes(LINK_UART, out, k);
    ++g_st.tx_frames;
    AT(was);
}

/* chan: why the ESP last started (esp_reset_reason, 4 bits) and, after a watchdog, where the
   task was stuck (W_*, 4 bits) */
static void hello(void) {
    const uint8_t why = (uint8_t)((g_boot_reason & 15) | (g_boot_where & 15) << 4);
    const struct smp_event e = {EV_HELLO, why, 'E', 'S', 1};
    send(&e, 1);
}

/* the crash record to the FPGA, in pieces, while it is listening (every 3 s until it's written) */
static int64_t g_crash_sent_us;
static void crash_send(void) {
    const struct esp_crash* r = crash_pending();
    const int64_t t = esp_timer_get_time();
    if (!r || !g_st.last_rx_us || t - g_st.last_rx_us > 1000000 || (g_crash_sent_us && t - g_crash_sent_us < 3000000))
        return;
    g_crash_sent_us = t;
    const uint8_t* b = (const uint8_t*)r;
    struct smp_event ev[CUT_MAX_EV];
    int n = 0;
    for (unsigned i = 0; i < ESP_CRASH_CHUNKS; ++i) {
        uint8_t q[4] = {0};
        for (unsigned k = 0; k < 4 && 4 * i + k < sizeof(*r); ++k)
            q[k] = b[4 * i + k];
        ev[n].type = EV_ESP_CRASH, ev[n].chan = (uint8_t)r->seq, ev[n].a = (uint8_t)i, ev[n].b = (uint8_t)ESP_CRASH_CHUNKS;
        ev[n].value = (int32_t)((uint32_t)q[0] | (uint32_t)q[1] << 8 | (uint32_t)q[2] << 16 | (uint32_t)q[3] << 24);
        if (++n == CUT_MAX_EV || i + 1 == ESP_CRASH_CHUNKS) {
            send(ev, n);
            n = 0;
        }
    }
}

static void frame_in(void) {
    const unsigned n = g_rx.len;
    if (n < 9 || (n - 1) % 8 || smp_crc8(g_rx.buf, n - 1) != g_rx.buf[n - 1]) {
        ++g_st.rx_bad;
        return;
    }
    ++g_st.rx_frames;
    g_st.last_rx_us = esp_timer_get_time();
    const double t = now_s();
    for (int k = 0; k < NCUT; ++k)
        cut_clock(&g_cuts[k], t);
    for (unsigned i = 0; i + 8 < n; i += 8) {
        struct smp_event e;
        memcpy(&e, g_rx.buf + i, 8);
        if (e.type == EV_TICK)
            ++g_st.ticks;
        else if (e.type == EV_ESP_CRASH && e.a == 255) /* written to the card */
            crash_done(e.chan);
        AT(W_CUT_RX);
        for (int k = 0; k < NCUT; ++k)
            cut_rx(&g_cuts[k], &e);
        AT(W_HARM_RX);
        harm_rx(&g_h, &e);
        AT(W_GEN_RX);
        genlink_rx(&g_gl, &e);
    }
    AT(W_HARM_OUT);
    struct harm_frame hf; /* the harmony generator answers on the tick itself */
    while (harm_pop(&g_h, &hf))
        if (hf.n)
            send(hf.ev, hf.n);
    AT(W_GEN_OUT);
    struct smp_event gv[CUT_MAX_EV]; /* the LFOs' generators: the values the FPGA needs */
    for (int n; (n = genlink_pop(&g_gl, gv, CUT_MAX_EV)) > 0;)
        send(gv, n);
}

static void byte_in(uint8_t c) {
    if (c == 0xC0) {
        if (g_rx.in_frame && g_rx.len)
            frame_in();
        g_rx.in_frame = 1; /* an END opens the next frame too */
        g_rx.len = 0;
        g_rx.esc = 0;
        return;
    }
    if (!g_rx.in_frame)
        return;
    if (g_rx.esc) {
        g_rx.esc = 0;
        c = c == 0xDC ? 0xC0 : c == 0xDD ? 0xDB : c;
    } else if (c == 0xDB) {
        g_rx.esc = 1;
        return;
    }
    if (g_rx.len < sizeof(g_rx.buf))
        g_rx.buf[g_rx.len++] = c;
    else
        g_rx.in_frame = 0; /* too long: drop it */
}

/* send what is due, arm the timer for the next one */
static void flush_due(void) {
    AT(W_DUE);
    struct cut_frame f;
    const double t = now_s();
    double next = -1;
    for (int k = 0; k < NCUT; ++k) {
        while (cut_pop(&g_cuts[k], t, &f))
            send(f.ev, f.n);
        const double d = cut_next_due(&g_cuts[k]);
        if (d >= 0 && (next < 0 || d < next))
            next = d;
    }
    esp_timer_stop(g_due);
    if (next >= 0) {
        const double us = (next - t) * 1e6;
        esp_timer_start_once(g_due, us < 50 ? 50 : (uint64_t)us);
    }
}

static void mark(void* arg) {
    uart_event_t e = {.type = UART_EVENT_MAX, .size = (size_t)(uintptr_t)arg};
    xQueueSend(g_q, &e, 0);
}

static void link_task(void* arg) {
    (void)arg;
    uint8_t buf[256];
    uart_event_t ev;
    esp_task_wdt_add(NULL);
    while (g_running) {
        esp_task_wdt_reset(); /* at least every 100 ms */
        crash_alive();
        AT(W_WAIT);
        if (!xQueueReceive(g_q, &ev, pdMS_TO_TICKS(100)))
            continue;
        AT(W_MUTEX);
        xSemaphoreTake(g_mutex, portMAX_DELAY);
        switch (ev.type) {
        case UART_DATA:
            for (;;) {
                AT(W_READ);
                const int n = uart_read_bytes(LINK_UART, buf, sizeof(buf), 0);
                if (n <= 0)
                    break;
                for (int i = 0; i < n; ++i)
                    byte_in(buf[i]);
            }
            break;
        case UART_FIFO_OVF:
        case UART_BUFFER_FULL:
            uart_flush_input(LINK_UART);
            g_rx.in_frame = 0;
            break;
        case UART_EVENT_MAX:
            if (ev.size == MARK_HELLO) {
                AT(W_HELLO);
                hello();
                crash_send();
            }
            break;
        default:
            break;
        }
        flush_due();
        xSemaphoreGive(g_mutex);
    }
    esp_task_wdt_delete(NULL);
    AT(W_NONE);
    g_task = NULL;
    vTaskDelete(NULL);
}

static void ensure_init(void) {
    if (g_inited)
        return;
    for (int k = 0; k < NCUT; ++k) {
        cut_init(&g_cuts[k], esp_random());
        cut_set_slot(&g_cuts[k], k);
    }
    harm_init(&g_h, esp_random());
    genlink_init(&g_gl);
    g_mutex = xSemaphoreCreateMutex();
    const esp_timer_create_args_t due = {.callback = mark, .arg = (void*)MARK_TIMER, .name = "cut_due"};
    const esp_timer_create_args_t hel = {.callback = mark, .arg = (void*)MARK_HELLO, .name = "cut_hello"};
    esp_timer_create(&due, &g_due);
    esp_timer_create(&hel, &g_hello);
    g_inited = 1;
}

/* ---- Python ---------------------------------------------------------------------------------- */
static mp_obj_t cutter_start(void) {
    ensure_init();
    if (g_running)
        return mp_const_none;
    if (g_boot_reason < 0) { /* the first start since the ESP started: why it did, where it hung */
        g_boot_reason = (int)esp_reset_reason();
        const int crash = g_boot_reason == ESP_RST_PANIC || g_boot_reason == ESP_RST_INT_WDT ||
                          g_boot_reason == ESP_RST_TASK_WDT || g_boot_reason == ESP_RST_WDT;
        g_boot_where = crash && g_where < W_NUM ? (int)g_where : 0;
        char hex[17] = {0};
        uint8_t sha[8] = {0};
        esp_app_get_elf_sha256(hex, sizeof(hex));
        for (int i = 0; i < 8 && hex[2 * i] && hex[2 * i + 1]; ++i) { /* ESP-IDF keeps 8 digits (4 bytes) */
            unsigned v = 0;
            for (int k = 0; k < 2; ++k) {
                const char c = hex[2 * i + k];
                v = v * 16 + (unsigned)(c >= 'a' ? c - 'a' + 10 : c >= 'A' ? c - 'A' + 10 : c - '0');
            }
            sha[i] = (uint8_t)v;
        }
        crash_boot(sha);
    }
    AT(W_NONE);
    const esp_task_wdt_config_t wdt = {.timeout_ms = WDT_MS, .idle_core_mask = 0, .trigger_panic = true};
    esp_task_wdt_reconfigure(&wdt);
    const uart_config_t cfg = {
        .baud_rate = LINK_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(LINK_UART, 4096, 4096, 32, &g_q, 0) != ESP_OK)
        mp_raise_msg(&mp_type_OSError, MP_ERROR_TEXT("UART1 driver"));
    uart_param_config(LINK_UART, &cfg);
    uart_set_pin(LINK_UART, PIN_TX, PIN_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    esp_rom_gpio_connect_in_signal(CONST_HIGH_IN, U0RXD_IN_IDX, false); /* the REPL hears nothing */
    memset(&g_rx, 0, sizeof(g_rx));
    g_running = 1;
    xTaskCreatePinnedToCore(link_task, "cutter", 8192, NULL, ESP_TASK_PRIO_MIN + 5, &g_task, 1); /* 4 KB was
        tight enough to suspect after a corrupted UART lock; the crash record says how much it uses */
    crash_set_task(g_task);
    esp_timer_start_periodic(g_hello, 500000);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(cutter_start_obj, cutter_start);

static mp_obj_t cutter_stop(void) {
    if (!g_running)
        return mp_const_none;
    esp_timer_stop(g_hello);
    esp_timer_stop(g_due);
    g_running = 0;
    while (g_task)
        vTaskDelay(pdMS_TO_TICKS(10));
    uart_driver_delete(LINK_UART);
    /* the pins back to UART0: the REPL again */
    esp_rom_gpio_connect_out_signal(PIN_TX, U0TXD_OUT_IDX, false, false);
    esp_rom_gpio_connect_in_signal(PIN_RX, U0RXD_IN_IDX, false);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(cutter_stop_obj, cutter_stop);

static void lock(void) {
    ensure_init();
    xSemaphoreTake(g_mutex, portMAX_DELAY);
}
static void unlock(void) { xSemaphoreGive(g_mutex); }

static const char* const k_knob[CK_NUM] = {"energy", "density", "syncopation", "anchor",  "build",
                                            "character", "release", "memory", "surprise"};

static int knob_index(mp_obj_t k) {
    if (mp_obj_is_int(k))
        return mp_obj_get_int(k);
    const char* s = mp_obj_str_get_str(k);
    for (int i = 0; i < CK_NUM; ++i)
        if (!strcmp(s, k_knob[i]))
            return i;
    mp_raise_ValueError(MP_ERROR_TEXT("knob"));
}

/* knob(name) -> value, knob(name, value) sets it */
static mp_obj_t cutter_knob(size_t n, const mp_obj_t* args) {
    const int k = knob_index(args[0]);
    if (k < 0 || k >= CK_NUM)
        mp_raise_ValueError(MP_ERROR_TEXT("knob"));
    lock();
    if (n > 1)
        for (int c = 0; c < NCUT; ++c)
            cut_set_knob(&g_cuts[c], k, mp_obj_get_float(args[1]));
    const float v = g_c.p.knob[k];
    unlock();
    return mp_obj_new_float(v);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(cutter_knob_obj, 1, 2, cutter_knob);

static mp_obj_t cutter_preset(size_t n, const mp_obj_t* args) {
    lock();
    if (n > 0)
        for (int k = 0; k < NCUT; ++k)
            cut_preset(&g_cuts[k], mp_obj_get_int(args[0]));
    const int p = g_c.preset;
    unlock();
    return mp_obj_new_str(cut_preset_name(p), strlen(cut_preset_name(p)));
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(cutter_preset_obj, 0, 1, cutter_preset);

static mp_obj_t cutter_conductor(size_t n, const mp_obj_t* args) {
    lock();
    if (n > 0)
        for (int k = 0; k < NCUT; ++k)
            cut_set_conductor(&g_cuts[k], mp_obj_is_true(args[0]));
    const int on = g_c.conductor;
    unlock();
    return mp_obj_new_bool(on);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(cutter_conductor_obj, 0, 1, cutter_conductor);

static mp_obj_t cutter_phrase(mp_obj_t bars, mp_obj_t sections) {
    lock();
    for (int k = 0; k < NCUT; ++k)
        cut_set_phrase(&g_cuts[k], mp_obj_get_int(bars), mp_obj_get_int(sections));
    unlock();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(cutter_phrase_obj, cutter_phrase);

/* status() -> dict */
static mp_obj_t cutter_status(void) {
    lock();
    mp_obj_t d = mp_obj_new_dict(0);
#define PUT(k, v) mp_obj_dict_store(d, mp_obj_new_str(k, strlen(k)), v)
    PUT("running", mp_obj_new_bool(g_running));
    PUT("link", mp_obj_new_bool(g_st.last_rx_us && esp_timer_get_time() - g_st.last_rx_us < 2000000));
    PUT("rx", mp_obj_new_int(g_st.rx_frames));
    PUT("rx_bad", mp_obj_new_int(g_st.rx_bad));
    PUT("tx", mp_obj_new_int(g_st.tx_frames));
    PUT("ticks", mp_obj_new_int(g_st.ticks));
    PUT("step", mp_obj_new_int(g_c.step));
    PUT("bpm", mp_obj_new_float(g_c.bpm));
    PUT("owner", mp_obj_new_bool(g_c.owner));
    PUT("playing", mp_obj_new_bool(g_c.playing));
    PUT("n16", mp_obj_new_int(g_c.n16));
    PUT("preset", mp_obj_new_str(cut_preset_name(g_c.preset), strlen(cut_preset_name(g_c.preset))));
    PUT("conductor", mp_obj_new_bool(g_c.conductor));
    PUT("bars", mp_obj_new_int(g_c.e.phrase_bars));
    mp_obj_t moves = mp_obj_new_dict(0);
    for (int m = 0; m < CUT_NMOVES; ++m)
        if (g_c.stats_hits[m])
            mp_obj_dict_store(moves, mp_obj_new_str(cut_move_name(m), strlen(cut_move_name(m))),
                              mp_obj_new_int(g_c.stats_hits[m]));
    PUT("moves", moves);
    mp_obj_t tm = mp_obj_new_dict(0); /* the time page: its events, the takes heard, the agent */
    for (int k = 0; k < CT_NUM; ++k)
        if (g_c.stats_time[k])
            mp_obj_dict_store(tm, mp_obj_new_str(cut_time_stat_name(k), strlen(cut_time_stat_name(k))),
                              mp_obj_new_int(g_c.stats_time[k]));
    PUT("time", tm);
    PUT("takes", mp_obj_new_int(g_c.takes));
    PUT("agent", g_c.agent.on ? mp_obj_new_str(cut_move_name(g_c.agent.move), strlen(cut_move_name(g_c.agent.move)))
                              : mp_const_none);
    mp_obj_t voices = mp_obj_new_list(0, NULL); /* the three cutters: each one's voice, its own state */
    for (int k = 0; k < NCUT; ++k) {
        const struct cutter* c = &g_cuts[k];
        mp_obj_t v = mp_obj_new_dict(0);
        mp_obj_dict_store(v, mp_obj_new_str("owner", 5), mp_obj_new_bool(c->owner));
        mp_obj_dict_store(v, mp_obj_new_str("n16", 3), mp_obj_new_int(c->n16));
        mp_obj_dict_store(v, mp_obj_new_str("buf", 3), mp_obj_new_int(c->p.base_buf));
        mp_obj_dict_store(v, mp_obj_new_str("takes", 5), mp_obj_new_int(c->takes));
        int hits = 0;
        for (int m = 0; m < CUT_NMOVES; ++m)
            hits += c->stats_hits[m];
        mp_obj_dict_store(v, mp_obj_new_str("hits", 4), mp_obj_new_int(hits));
        mp_obj_list_append(voices, v);
    }
    PUT("voices", voices);
    PUT("harmony", mp_obj_new_int(g_h.mode));
    PUT("harm_trig", mp_obj_new_int(g_h.trig));
    PUT("harm_offset", mp_obj_new_int(g_h.mode == 2 ? harm_offset(&g_h) : 0));
    PUT("chords", mp_obj_new_int(g_h.chords));
    PUT("cadences", mp_obj_new_int(g_h.cadences));
    PUT("reset_reason", mp_obj_new_int(g_boot_reason));
    PUT("stuck_in", mp_obj_new_str(k_where[g_boot_where], strlen(k_where[g_boot_where])));
    PUT("crash_pending", crash_pending() ? mp_obj_new_int(crash_pending()->seq) : mp_const_none);
#undef PUT
    unlock();
    return d;
}
static MP_DEFINE_CONST_FUN_OBJ_0(cutter_status_obj, cutter_status);

/* stall(ms): holds the link task's mutex that long, a test of the watchdog (over 3 s: the ESP
   restarts, its hellos then say task watchdog, stuck in mutex; host/esp32/wdt_test.py) */
static mp_obj_t cutter_stall(mp_obj_t ms) {
    lock();
    vTaskDelay(pdMS_TO_TICKS(mp_obj_get_int(ms)));
    unlock();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(cutter_stall_obj, cutter_stall);

static mp_obj_t cutter_knobs(void) {
    mp_obj_t l = mp_obj_new_list(0, NULL);
    for (int i = 0; i < CK_NUM; ++i)
        mp_obj_list_append(l, mp_obj_new_str(k_knob[i], strlen(k_knob[i])));
    return l;
}
static MP_DEFINE_CONST_FUN_OBJ_0(cutter_knobs_obj, cutter_knobs);

static const mp_rom_map_elem_t cutter_globals[] = {
    {MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_cutter)},
    {MP_ROM_QSTR(MP_QSTR_start), MP_ROM_PTR(&cutter_start_obj)},
    {MP_ROM_QSTR(MP_QSTR_stop), MP_ROM_PTR(&cutter_stop_obj)},
    {MP_ROM_QSTR(MP_QSTR_knob), MP_ROM_PTR(&cutter_knob_obj)},
    {MP_ROM_QSTR(MP_QSTR_knobs), MP_ROM_PTR(&cutter_knobs_obj)},
    {MP_ROM_QSTR(MP_QSTR_preset), MP_ROM_PTR(&cutter_preset_obj)},
    {MP_ROM_QSTR(MP_QSTR_conductor), MP_ROM_PTR(&cutter_conductor_obj)},
    {MP_ROM_QSTR(MP_QSTR_phrase), MP_ROM_PTR(&cutter_phrase_obj)},
    {MP_ROM_QSTR(MP_QSTR_status), MP_ROM_PTR(&cutter_status_obj)},
    {MP_ROM_QSTR(MP_QSTR_stall), MP_ROM_PTR(&cutter_stall_obj)},
};
static MP_DEFINE_CONST_DICT(cutter_globals_dict, cutter_globals);

const mp_obj_module_t cutter_module = {
    .base = {&mp_type_module},
    .globals = (mp_obj_dict_t*)&cutter_globals_dict,
};
MP_REGISTER_MODULE(MP_QSTR_cutter, cutter_module);
