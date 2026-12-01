/* The ESP's crash record (include/esp_crash.h) as the text of its log file on the card: what
 * happened in words, the CPU state, the backtrace, and the whole record in hex for
 * host/esp32/crash_decode.py (function names and lines from the firmware's ELF). No card code
 * here: fw/esplink.c writes it; host/test_esplog.c runs this on the PC. */
#include "esplog.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static const char* reason_text(uint32_t r) {
    switch (r) {
    case 4: return "a crash (panic: an exception, an abort)";
    case 5: return "the interrupt watchdog (interrupts off too long)";
    case 6: return "the task watchdog (the link task stuck for 3 s)";
    case 7: return "another watchdog";
    case 9: return "a brownout (the supply dipped)";
    default: return "reset reason ?";
    }
}
static const char* where_text(uint32_t w) {
    static const char* const n[] = {"-", "waiting for work", "taking the mutex", "reading the UART",
                                    "the cutter (cut_rx)", "the harmony generator (harm_rx)",
                                    "sending harmony frames", "the cutter's due frames (cut_pop)",
                                    "writing the UART", "sending a hello"};
    return w < sizeof(n) / sizeof(n[0]) ? n[w] : "?";
}
static const char* exception_text(uint32_t e) {
    static const char* const n[] = {"debug", "interrupt watchdog", "task watchdog", "abort (the task watchdog aborts too)",
                                    "fault"};
    return e < sizeof(n) / sizeof(n[0]) ? n[e] : "?";
}
/* Xtensa EXCCAUSE */
static const char* cause_text(uint32_t c) {
    switch (c) {
    case 0: return "IllegalInstruction";
    case 1: return "Syscall";
    case 2: return "InstructionFetchError";
    case 3: return "LoadStoreError";
    case 4: return "Level1Interrupt (the frame of an interrupt: watchdogs come this way)";
    case 5: return "Alloca";
    case 6: return "IntegerDivideByZero";
    case 8: return "Privileged";
    case 9: return "LoadStoreAlignment";
    case 12: return "InstrPIFDataError";
    case 13: return "LoadStorePIFDataError";
    case 14: return "InstrPIFAddrError";
    case 15: return "LoadStorePIFAddrError";
    case 20: return "InstrFetchProhibited";
    case 28: return "LoadProhibited";
    case 29: return "StoreProhibited";
    default: return c >= 32 && c <= 39 ? "Coprocessor disabled" : "?";
    }
}

struct out {
    char* p;
    int n, max;
};
static void put(struct out* o, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
static void put(struct out* o, const char* fmt, ...) {
    if (o->n >= o->max - 1)
        return;
    va_list ap;
    va_start(ap, fmt);
    const int k = vsnprintf(o->p + o->n, (size_t)(o->max - o->n), fmt, ap);
    va_end(ap);
    if (k > 0)
        o->n = o->n + k < o->max - 1 ? o->n + k : o->max - 1;
}
static void hms(struct out* o, uint32_t ms) {
    const uint32_t s = ms / 1000;
    put(o, "%luh %02lum %02lu.%03lus", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60), (unsigned long)(s % 60),
        (unsigned long)(ms % 1000));
}

int esplog_valid(const struct esp_crash* r) {
    return r->magic == ESP_CRASH_MAGIC && r->size == sizeof(*r) && r->nbt <= ESP_CRASH_BT && r->task_nbt <= ESP_CRASH_TBT &&
           r->nstack <= ESP_CRASH_STACK &&
           r->sum == esp_crash_sum(r, (unsigned)((const uint8_t*)&r->sum - (const uint8_t*)r));
}

int esplog_format(const struct esp_crash* r, uint32_t board_ms, char* buf, int max) {
    struct out o = {buf, 0, max};
    buf[0] = 0;
    put(&o, "ESP crash (its crash %lu since its power-on), the board up ", (unsigned long)r->seq);
    hms(&o, board_ms);
    put(&o, "\nwhy:        %s\n", reason_text(r->reason));
    put(&o, "link task:  in %s\n", where_text(r->where));
    if (!r->captured) {
        put(&o, "no CPU state: the panic handler didn't run (a brownout resets without it)\n");
    } else {
        put(&o, "when:       the ESP up ");
        hms(&o, r->alive_ms);
        put(&o, " (the link task's last time round its loop)\n");
        put(&o, "panic:      core %lu, %s\n", (unsigned long)r->core, exception_text(r->exception));
        put(&o, "exception:  cause %lu %s, vaddr 0x%08lx\n", (unsigned long)r->exccause, cause_text(r->exccause),
            (unsigned long)r->excvaddr);
        put(&o, "pc 0x%08lx  ps 0x%08lx  sar 0x%08lx\n", (unsigned long)r->pc, (unsigned long)r->ps, (unsigned long)r->sar);
        for (int i = 0; i < 16; ++i)
            put(&o, "%sa%-2d 0x%08lx%s", i % 4 ? "  " : "", i, (unsigned long)r->a[i], i % 4 == 3 ? "\n" : "");
        put(&o, "Backtrace:");
        for (uint32_t i = 0; i < r->nbt; ++i)
            put(&o, " 0x%08lx:0x%08lx", (unsigned long)r->bt_pc[i], (unsigned long)r->bt_sp[i]);
        put(&o, "%s\n", r->bt_corrupt ? " |<-CORRUPTED" : "");
        put(&o, "link task:  %s; its backtrace:", r->task_kind == 1 ? "blocked (waiting)" : r->task_kind == 2 ? "interrupted (running)" : "not seen");
        for (uint32_t i = 0; i < r->task_nbt && i < ESP_CRASH_TBT; ++i)
            put(&o, " 0x%08lx:0x%08lx", (unsigned long)r->task_pc[i], (unsigned long)r->task_sp[i]);
        put(&o, "\nstack:      %lu bytes from 0x%08lx, the link task's (in raw); %lu of its bytes never used\n",
            (unsigned long)r->nstack, (unsigned long)r->stack_sp, (unsigned long)r->stack_free);
        put(&o, "link UART:  TX FIFO %lu of 128 bytes, TX-empty interrupt %s (raw %lu, threshold %lu); "
                "int raw 0x%08lx ena 0x%08lx st 0x%08lx conf0 0x%08lx conf1 0x%08lx\n",
            (unsigned long)(r->uart1[0] >> 16 & 0xFF), (r->uart1[2] & 2) ? "on" : "off", (unsigned long)(r->uart1[1] >> 1 & 1),
            (unsigned long)(r->uart1[5] >> 8 & 0x7F), (unsigned long)r->uart1[1], (unsigned long)r->uart1[2],
            (unsigned long)r->uart1[3], (unsigned long)r->uart1[4], (unsigned long)r->uart1[5]);
    }
    put(&o, "firmware:   ELF sha256 ");
    for (int i = 0; i < 4; ++i) /* the 4 bytes ESP-IDF keeps */
        put(&o, "%02x", r->elf_sha[i]);
    put(&o, "\ndecode:     host/esp32/crash_decode.py <this file> (names and lines from that build's ELF)\nraw:        ");
    const uint8_t* b = (const uint8_t*)r;
    for (unsigned i = 0; i < sizeof(*r); ++i)
        put(&o, "%02x", b[i]);
    put(&o, "\n");
    return o.n;
}
