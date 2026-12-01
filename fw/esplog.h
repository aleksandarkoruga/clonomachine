/* The ESP's crash record as the text of its log file (fw/esplog.c). */
#ifndef ESPLOG_H
#define ESPLOG_H

#include <stdint.h>

#include "../include/esp_crash.h"

int esplog_valid(const struct esp_crash* r);    /* magic, size, counts and the sum hold */
/* the text; board_ms: the board's uptime; returns its length */
int esplog_format(const struct esp_crash* r, uint32_t board_ms, char* buf, int max);
#define ESPLOG_MAX 4096 /* the text's size at most (the raw hex is 1.7 KB) */

#endif
