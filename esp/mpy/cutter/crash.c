/* The ESP's crash record (include/esp_crash.h): esp_panic_handler is wrapped (the link option in
 * esp/mpy/micropython.cmake), so every panic, the interrupt watchdog and the task watchdog (which
 * aborts on the stuck task's own core, with its frame) first leave the CPU state, a backtrace and
 * the top of the crashed task's stack in RTC memory, which keeps them over the restart. Then
 * ESP-IDF's own handler prints (to nobody: the UART pins belong to the link) and restarts.
 *
 * Runs inside the panic: IRAM code, RTC / DRAM data only, nothing from flash (a crash may come
 * from the flash cache itself). */
#include "crash.h"

#include <string.h>

#include "esp_attr.h"
#include "esp_cpu_utils.h"
#include "esp_debug_helpers.h"
#include "esp_memory_utils.h"
#include "esp_private/panic_internal.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "soc/soc.h"
#include "soc/uart_reg.h"
#include "xtensa_context.h"

RTC_NOINIT_ATTR static struct esp_crash g_rec;
RTC_NOINIT_ATTR static uint32_t g_count_magic, g_count; /* crashes since the ESP's power-on */
#define COUNT_MAGIC 0x434e5443u
static volatile uint32_t g_alive_ms; /* set by the link task each time round (crash_alive) */
volatile uint32_t crash_where;      /* the link task's place (modcutter.c W_*) */
static int g_pending;

void crash_alive(void) { g_alive_ms = (uint32_t)(esp_timer_get_time() / 1000); }

extern void __real_esp_panic_handler(panic_info_t* info);

static DRAM_ATTR int s_in; /* a fault inside this: straight on to ESP-IDF's handler */

void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t* info) {
    /* the first panic of this run (captured 1: already filled since the start; 2: sealed at the
       start, from a crash before, maybe not sent yet: the new one replaces it) */
    if (!s_in && !(g_rec.magic == ESP_CRASH_MAGIC && g_rec.captured == 1)) {
        s_in = 1;
        struct esp_crash* r = &g_rec;
        const XtExcFrame* f = (const XtExcFrame*)info->frame;
        r->magic = 0; /* incomplete until the end */
        r->size = sizeof(*r);
        r->core = (uint32_t)info->core;
        r->exception = (uint32_t)info->exception;
        r->alive_ms = g_alive_ms;
        r->nbt = r->bt_corrupt = r->nstack = r->stack_sp = 0;
        if (f) {
            r->pc = f->pc, r->ps = f->ps, r->sar = f->sar, r->exccause = f->exccause, r->excvaddr = f->excvaddr;
            const long* a = &f->a0;
            for (int i = 0; i < 16; ++i)
                r->a[i] = (uint32_t)a[i];
            esp_backtrace_frame_t fr = {.pc = f->pc, .sp = f->a1, .next_pc = f->a0, .exc_frame = f};
            r->bt_pc[0] = esp_cpu_process_stack_pc(fr.pc), r->bt_sp[0] = fr.sp, r->nbt = 1;
            int ok = esp_stack_ptr_is_sane(fr.sp);
            while (ok && fr.next_pc && r->nbt < ESP_CRASH_BT) {
                ok = esp_backtrace_get_next_frame(&fr);
                r->bt_pc[r->nbt] = esp_cpu_process_stack_pc(fr.pc), r->bt_sp[r->nbt] = fr.sp, ++r->nbt;
            }
            r->bt_corrupt = !ok;
            const uint32_t sp = (uint32_t)f->a1;
            if (esp_stack_ptr_is_sane(sp) && esp_ptr_byte_accessible((void*)(sp + ESP_CRASH_STACK - 1))) {
                memcpy(r->stack, (const void*)sp, ESP_CRASH_STACK);
                r->stack_sp = sp, r->nstack = ESP_CRASH_STACK;
            }
        }
        static const uint32_t uregs[6] = {UART_STATUS_REG(1), UART_INT_RAW_REG(1), UART_INT_ENA_REG(1),
                                          UART_INT_ST_REG(1), UART_CONF0_REG(1), UART_CONF1_REG(1)};
        for (int i = 0; i < 6; ++i) /* the link's UART: a TX stuck full, or an interrupt never served */
            r->uart1[i] = REG_READ(uregs[i]);
        r->where = crash_where;
        r->captured = 1;
        r->magic = ESP_CRASH_MAGIC;
    }
    __real_esp_panic_handler(info);
}

int crash_boot(const uint8_t* elf_sha8) {
    const esp_reset_reason_t why = esp_reset_reason();
    if (why == ESP_RST_POWERON || g_count_magic != COUNT_MAGIC)
        g_count_magic = COUNT_MAGIC, g_count = 0;
    const int crash = why == ESP_RST_PANIC || why == ESP_RST_INT_WDT || why == ESP_RST_TASK_WDT ||
                      why == ESP_RST_WDT || why == ESP_RST_BROWNOUT;
    if (!crash) {
        g_rec.magic = 0;
        return g_pending = 0;
    }
    if (g_rec.magic != ESP_CRASH_MAGIC || !g_rec.captured) { /* no panic handler ran (a brownout) */
        memset(&g_rec, 0, sizeof(g_rec));
        g_rec.magic = ESP_CRASH_MAGIC;
        g_rec.size = sizeof(g_rec);
    }
    g_rec.reason = (uint32_t)why;
    g_rec.seq = ++g_count;
    memcpy(g_rec.elf_sha, elf_sha8, sizeof(g_rec.elf_sha));
    g_rec.captured = g_rec.captured ? 2 : 0; /* 2: captured and sealed (a later panic fills it anew) */
    g_rec.sum = esp_crash_sum(&g_rec, (unsigned)((const uint8_t*)&g_rec.sum - (const uint8_t*)&g_rec));
    return g_pending = 1;
}

const struct esp_crash* crash_pending(void) { return g_pending ? &g_rec : 0; }

void crash_done(uint32_t seq8) {
    if (g_pending && (g_rec.seq & 255) == seq8) {
        g_pending = 0;
        g_rec.magic = 0;
    }
}
