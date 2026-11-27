/* The state records, see state_rec.h. */
#include "state_rec.h"

#include <string.h>

uint32_t st_crc32(const uint8_t* p, int n) {
    uint32_t c = 0xFFFFFFFFu;
    for (int i = 0; i < n; ++i) {
        c ^= p[i];
        for (int k = 0; k < 8; ++k)
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
    }
    return ~c;
}

uint32_t st_fnv(const char* s) {
    uint32_t h = 2166136261u;
    for (; *s; ++s)
        h = (h ^ (uint8_t)*s) * 16777619u;
    return h;
}

static void put32(uint8_t* p, uint32_t v) { p[0] = (uint8_t)v, p[1] = (uint8_t)(v >> 8), p[2] = (uint8_t)(v >> 16), p[3] = (uint8_t)(v >> 24); }
static uint32_t get32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

int st_encode(uint8_t* buf, uint32_t seq, uint16_t flags, const struct st_item* it, int n) {
    if (n > ST_MAX_ITEMS)
        n = ST_MAX_ITEMS;
    uint8_t* q = buf + ST_HDR;
    for (int i = 0; i < n; ++i, q += ST_ITEM) {
        q[0] = it[i].kind, q[1] = it[i].sub;
        put32(q + 2, it[i].key);
        put32(q + 6, (uint32_t)it[i].val);
    }
    const int len = n * ST_ITEM;
    put32(buf, ST_MAGIC);
    put32(buf + 4, seq);
    buf[8] = (uint8_t)len, buf[9] = (uint8_t)(len >> 8);
    buf[10] = (uint8_t)flags, buf[11] = (uint8_t)(flags >> 8);
    put32(buf + 12, st_crc32(buf + ST_HDR, len));
    return ST_HDR + len;
}

int st_check(const uint8_t* rec, uint32_t* seq, uint16_t* flags) {
    if (get32(rec) != ST_MAGIC)
        return -1;
    const int len = rec[8] | (rec[9] << 8);
    if (len > ST_SECTOR - ST_HDR || len % ST_ITEM)
        return -1;
    if (st_crc32(rec + ST_HDR, len) != get32(rec + 12))
        return -1;
    if (seq)
        *seq = get32(rec + 4);
    if (flags)
        *flags = (uint16_t)(rec[10] | (rec[11] << 8));
    return len / ST_ITEM;
}

void st_item_at(const uint8_t* rec, int i, struct st_item* out) {
    const uint8_t* q = rec + ST_HDR + i * ST_ITEM;
    out->kind = q[0], out->sub = q[1];
    out->key = get32(q + 2);
    out->val = (int32_t)get32(q + 6);
}

int st_scan(int nslots, int (*rd)(uint32_t off, uint8_t* buf, int len), uint8_t* buf, uint32_t* seq) {
    /* the headers first; then the CRCs, newest first, until one holds */
    uint32_t tried_below = 0xFFFFFFFFu;
    for (;;) {
        int best = -1;
        uint32_t bs = 0;
        for (int s = 0; s < nslots; ++s) {
            uint8_t h[ST_HDR];
            if (rd((uint32_t)s * ST_SECTOR, h, ST_HDR) || get32(h) != ST_MAGIC)
                continue;
            const uint32_t q = get32(h + 4);
            if (q < tried_below && (best < 0 || q > bs))
                best = s, bs = q;
        }
        if (best < 0)
            return -1;
        if (!rd((uint32_t)best * ST_SECTOR, buf, ST_SECTOR) && st_check(buf, 0, 0) >= 0) {
            if (seq)
                *seq = bs;
            return best;
        }
        tried_below = bs; /* torn or corrupt: the one before */
    }
}
