/* The board's crash log text (fw/esplog.c) from a made-up ESP crash record: valid / broken
 * records told apart, the text has the parts host/esp32/crash_decode.py reads, and the raw hex
 * gives the record back byte for byte. Writes the text to the file given (for the decoder).
 *
 *   gcc -O2 -Wall -Iinclude host/test_esplog.c fw/esplog.c -o build/test_esplog && \
 *       build/test_esplog build/test_esplog.txt [pc ...] && host/esp32/crash_decode.py build/test_esplog.txt
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../fw/esplog.h"

static int fails;
static void check(int ok, const char* what) {
    printf("  %-60s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok)
        ++fails;
}
static void seal(struct esp_crash* r) {
    r->sum = esp_crash_sum(r, (unsigned)((const uint8_t*)&r->sum - (const uint8_t*)r));
}

int main(int argc, char** argv) {
    static struct esp_crash r;
    static char text[ESPLOG_MAX];
    memset(&r, 0, sizeof(r));
    r.magic = ESP_CRASH_MAGIC, r.size = sizeof(r), r.seq = 1, r.reason = 6, r.where = 2, r.captured = 2;
    r.core = 1, r.exception = 3, r.exccause = 4, r.pc = 0x400d1234, r.alive_ms = 16384123;
    r.a[1] = 0x3ffb1230;
    r.nbt = argc > 2 ? (uint32_t)(argc - 2) : 3;
    for (uint32_t i = 0; i < r.nbt && i < ESP_CRASH_BT; ++i) {
        r.bt_pc[i] = argc > 2 ? (uint32_t)strtoul(argv[2 + i], 0, 16) : 0x400d1000 + 0x10 * i;
        r.bt_sp[i] = 0x3ffb1230 + 0x20 * i;
    }
    r.stack_sp = 0x3ffb1230, r.nstack = ESP_CRASH_STACK;
    for (int i = 0; i < ESP_CRASH_STACK; ++i)
        r.stack[i] = (uint8_t)(i * 7);
    for (int i = 0; i < 8; ++i)
        r.elf_sha[i] = (uint8_t)(0x10 + i);
    seal(&r);
    check(esplog_valid(&r), "a sealed record is valid");
    struct esp_crash b = r;
    b.stack[100] ^= 1;
    check(!esplog_valid(&b), "one byte changed: broken");
    b = r, b.nbt = 99, seal(&b);
    check(!esplog_valid(&b), "too many backtrace entries: broken");
    const int n = esplog_format(&r, 3723000, text, sizeof(text));
    check(n > 0 && n < (int)sizeof(text) - 1, "the text fits");
    check(strstr(text, "task watchdog") && strstr(text, "taking the mutex"), "why and where in words");
    check(strstr(text, "the board up 1h 02m 03.000s") != 0, "the board's uptime");
    check(strstr(text, "Backtrace: 0x") != 0, "a backtrace line as ESP-IDF prints it");
    const char* raw = strstr(text, "raw:");
    int same = raw != 0;
    if (raw) {
        raw += 4;
        while (*raw == ' ')
            ++raw;
        const uint8_t* p = (const uint8_t*)&r;
        for (unsigned i = 0; same && i < sizeof(r); ++i) {
            unsigned v = 0;
            same = sscanf(raw + 2 * i, "%2x", &v) == 1 && v == p[i];
        }
    }
    check(same, "the raw hex is the record byte for byte");
    struct esp_crash z;
    memset(&z, 0, sizeof(z));
    z.magic = ESP_CRASH_MAGIC, z.size = sizeof(z), z.seq = 2, z.reason = 9;
    seal(&z);
    esplog_format(&z, 0, text + n + 1, (int)sizeof(text) - n - 1);
    check(strstr(text + n + 1, "brownout") && strstr(text + n + 1, "no CPU state"), "a brownout: the reason, no CPU state");
    if (argc > 1) {
        FILE* f = fopen(argv[1], "w");
        if (f) {
            fwrite(text, 1, (size_t)n, f);
            fclose(f);
        }
    }
    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails != 0;
}
