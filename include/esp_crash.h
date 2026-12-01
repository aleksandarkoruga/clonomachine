/* The on-board ESP32's crash record: what its panic handler saw when it crashed or its task
 * watchdog fired (esp/mpy/cutter/crash.c), kept in RTC memory over the restart that follows
 * (the ESP's own flash doesn't take writes at the 1.8 V its strapping pin gives it with an SD card
 * in), then sent to the FPGA over the link in EV_ESP_CRASH events until the FPGA has written it
 * to the card (fw/esplink.c: /logs/esp_crash_NNN.txt) and acknowledged it.
 *
 * Little-endian, packed, the same on the ESP (Xtensa), the FPGA's CPU (RISC-V) and the PC
 * (host/esp32/crash_decode.py reads the raw hex in the log with this layout). */
#ifndef ESP_CRASH_H
#define ESP_CRASH_H

#include <stdint.h>

#define ESP_CRASH_MAGIC 0x31524345u /* "ECR1" */
#define ESP_CRASH_BT 24             /* backtrace entries */
#define ESP_CRASH_STACK 448         /* bytes of the link task's stack, from its saved context up */
#define ESP_CRASH_TBT 16            /* the link task's own backtrace */

struct __attribute__((packed)) esp_crash {
    uint32_t magic;     /* ESP_CRASH_MAGIC */
    uint32_t size;      /* sizeof(struct esp_crash) */
    uint32_t seq;       /* the ESP's crashes since its power-on, from 1 */
    uint32_t reason;    /* esp_reset_reason() after it: 4 panic, 5 interrupt watchdog, 6 task watchdog,
                           7 other watchdog, 9 brownout */
    uint32_t where;     /* the link task's place then (modcutter.c W_*) */
    uint32_t captured;  /* 1: the panic handler filled in what follows (not after a brownout) */
    uint32_t core;      /* the core the panic handler ran for (the stuck task's, for the task
                           watchdog: it aborts on the stuck task's core) */
    uint32_t exception; /* ESP-IDF's panic_exception_t: 0 debug, 1 interrupt watchdog, 2 task
                           watchdog, 3 abort, 4 a fault (exccause says which) */
    uint32_t pc, ps, sar, exccause, excvaddr;
    uint32_t a[16];     /* a0 return address, a1 stack pointer, ... */
    uint32_t alive_ms;  /* the ESP's uptime when the link task last went round its loop */
    uint32_t nbt;       /* backtrace entries */
    uint32_t bt_pc[ESP_CRASH_BT], bt_sp[ESP_CRASH_BT];
    uint32_t bt_corrupt; /* the walk stopped on a frame that made no sense */
    uint32_t uart1[6];  /* the link's UART then: status (TX FIFO count in bits 16-23), int raw,
                           int enabled, int status, conf0, conf1 (TX empty threshold bits 8-14) */
    /* the link task's own context, saved when it last stopped running (blocked: where it waits;
       interrupted: where it was), whatever ran on the panicking core (a blocked task isn't) */
    uint32_t task_kind; /* 0 none, 1 blocked (a solicited frame), 2 interrupted (an exception frame) */
    uint32_t task_nbt;
    uint32_t task_pc[ESP_CRASH_TBT], task_sp[ESP_CRASH_TBT];
    uint32_t stack_free; /* the link task's stack never used (bytes, checked each second; 0 unknown) */
    uint32_t stack_sp;  /* the address stack[0] came from (the link task's saved context) */
    uint32_t nstack;    /* bytes in stack[] */
    uint8_t stack[ESP_CRASH_STACK];
    uint8_t elf_sha[8]; /* the firmware's ELF SHA-256: which build crashed (its first 4 bytes, all
                           ESP-IDF keeps at run time; the rest 0) */
    uint32_t sum;       /* esp_crash_sum() of everything before it */
};

/* FNV-1a over n bytes */
static inline uint32_t esp_crash_sum(const void* p, unsigned n) {
    const uint8_t* b = (const uint8_t*)p;
    uint32_t h = 2166136261u;
    while (n--)
        h = (h ^ *b++) * 16777619u;
    return h;
}

#define ESP_CRASH_CHUNKS ((sizeof(struct esp_crash) + 3) / 4) /* EV_ESP_CRASH events, 4 bytes each */
_Static_assert(ESP_CRASH_CHUNKS < 255, "a chunk index fits a byte, 255 is the acknowledgement");

#endif
