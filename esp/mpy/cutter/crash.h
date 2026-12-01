/* The ESP's crash record (include/esp_crash.h, esp/mpy/cutter/crash.c). */
#ifndef CRASH_H
#define CRASH_H

#include <stdint.h>

#include "../../../include/esp_crash.h"

extern volatile uint32_t crash_where;               /* the link task's place (modcutter.c W_*) */
void crash_alive(void);                             /* the link task, each time round */
void crash_set_task(void* tcb);                     /* the link task, for its own backtrace */
int crash_boot(const uint8_t* elf_sha8);            /* at the first start: 1 a crash record to send */
const struct esp_crash* crash_pending(void);        /* the record to send, 0 none */
void crash_done(uint32_t seq8);                     /* the FPGA has written it (its seq & 255) */

#endif
