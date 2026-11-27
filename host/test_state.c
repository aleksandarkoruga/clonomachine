/* The state records (fw/state_rec.c) on a flash simulated in RAM: round trip, the newest valid
 * record wins, a write cut short (any byte count, header last as fw/state.c writes it) or a
 * corrupt record falls back to the one before, the ring wraps, a defaults record.
 *
 *   gcc -O2 -Wall -Wextra host/test_state.c fw/state_rec.c -o build/test_state && ./build/test_state
 */
#include <stdio.h>
#include <string.h>

#include "../fw/state_rec.h"

#define NS 8
static uint8_t g_flash[NS * ST_SECTOR];
static int fails;

static void check(int ok, const char* what) {
    printf("  %-66s %s\n", what, ok ? "ok" : "FAIL");
    fails += !ok;
}
static int rd(uint32_t off, uint8_t* buf, int len) {
    if (off + (uint32_t)len > sizeof(g_flash))
        return -1;
    memcpy(buf, g_flash + off, (size_t)len);
    return 0;
}
static void erase(int s) { memset(g_flash + s * ST_SECTOR, 0xFF, ST_SECTOR); }
/* as fw/state.c: erase, the pages after the first, then the first (the header) last; cut after
   `upto` programmed bytes (-1 all) */
static void write_rec(int s, const uint8_t* rec, int len, int upto) {
    erase(s);
    int done = 0;
    for (int pass = 0; pass < 2; ++pass)
        for (int p = 0; p * 256 < len; ++p) {
            if ((pass == 0) == (p == 0))
                continue;
            for (int i = p * 256; i < len && i < (p + 1) * 256; ++i) {
                if (upto >= 0 && done >= upto)
                    return;
                g_flash[s * ST_SECTOR + i] &= rec[i]; /* NOR: bits only go 1 -> 0 */
                ++done;
            }
        }
}

static int make(uint8_t* buf, uint32_t seq, int n, uint16_t flags) {
    static struct st_item it[ST_MAX_ITEMS];
    for (int i = 0; i < n; ++i)
        it[i] = (struct st_item){(uint8_t)(1 + i % 6), (uint8_t)(i % 3), st_fnv("p") + (uint32_t)i, (int32_t)(seq * 1000 + (uint32_t)i)};
    return st_encode(buf, seq, flags, it, n);
}

int main(void) {
    static uint8_t rec[ST_SECTOR], buf[ST_SECTOR];
    uint32_t seq;
    memset(g_flash, 0xFF, sizeof(g_flash));
    check(st_scan(NS, rd, buf, &seq) < 0, "an erased area has no record");

    /* round trip */
    const int len = make(rec, 7, 300, 0);
    write_rec(3, rec, len, -1);
    int s = st_scan(NS, rd, buf, &seq);
    struct st_item a;
    int ok = s == 3 && seq == 7 && st_check(buf, 0, 0) == 300;
    for (int i = 0; ok && i < 300; ++i) {
        st_item_at(buf, i, &a);
        ok = a.kind == 1 + i % 6 && a.sub == i % 3 && a.key == st_fnv("p") + (uint32_t)i && a.val == (int32_t)(7000 + i);
    }
    check(ok, "300 items written and read back as they were");
    check(make(rec, 1, ST_MAX_ITEMS, 0) <= ST_SECTOR, "the most items fit one sector");

    /* the newest wins; a torn newest falls back */
    for (int k = 0; k < 4; ++k) {
        const int l = make(rec, 10 + (uint32_t)k, 250, 0);
        write_rec(k, rec, l, -1);
    }
    s = st_scan(NS, rd, buf, &seq);
    check(s == 3 && seq == 13, "the newest of four records wins");
    const int l14 = make(rec, 14, 250, 0);
    int torn_ok = 1;
    for (int cut = 0; cut < l14; cut += 37) { /* the power goes at any byte of the write */
        write_rec(4, rec, l14, cut);
        s = st_scan(NS, rd, buf, &seq);
        torn_ok &= s == 3 && seq == 13;
    }
    write_rec(4, rec, l14, -1);
    s = st_scan(NS, rd, buf, &seq);
    check(torn_ok, "a write cut short at any byte: the one before stands");
    check(s == 4 && seq == 14, "the finished write is the newest");
    g_flash[4 * ST_SECTOR + 100] ^= 0x10; /* a flipped bit in the newest */
    s = st_scan(NS, rd, buf, &seq);
    check(s == 3 && seq == 13, "a corrupt newest record: the one before");
    g_flash[4 * ST_SECTOR + 100] ^= 0x10;

    /* the ring wraps: 20 writes over 8 sectors */
    memset(g_flash, 0xFF, sizeof(g_flash));
    for (uint32_t q = 1; q <= 20; ++q) {
        const int l = make(rec, q, 120, 0);
        write_rec((int)((q - 1) % NS), rec, l, -1);
    }
    s = st_scan(NS, rd, buf, &seq);
    check(s == (int)((20 - 1) % NS) && seq == 20, "the ring wraps; the newest is found after it");

    /* a reset to defaults */
    const int ld = make(rec, 21, 0, ST_F_DEFAULTS);
    write_rec(4, rec, ld, -1);
    uint16_t flags = 0;
    s = st_scan(NS, rd, buf, &seq);
    check(s == 4 && st_check(buf, 0, &flags) == 0 && (flags & ST_F_DEFAULTS), "a defaults record, empty, is the newest");

    printf("fnv('cutoff') %08x, crc32('123456789') %08x (cbf43926)\n", st_fnv("cutoff"), st_crc32((const uint8_t*)"123456789", 9));
    check(st_crc32((const uint8_t*)"123456789", 9) == 0xCBF43926u, "CRC-32 is the standard one");
    printf(fails ? "%d FAILED\n" : "ALL PASS\n", fails);
    return fails != 0;
}
