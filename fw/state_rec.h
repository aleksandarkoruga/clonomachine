/* The playing state as records in a ring of flash sectors (fw/state.c writes them): portable,
 * tested on the PC (host/test_state.c).
 *
 * A record fills the start of one 4 KB sector: a 16-byte header (magic, sequence number,
 * payload length, flags, CRC-32 of the payload) and items of 10 bytes (kind, sub, key, value).
 * Keys are FNV-1a hashes of the parameters' names, so a firmware that adds, removes or reorders
 * parameters still restores the ones it knows. The newest record whose header and CRC check out
 * wins; a write cut short by the power fails its CRC and the one before stands.
 */
#ifndef STATE_REC_H
#define STATE_REC_H

#include <stdint.h>

#define ST_SECTOR 4096
#define ST_HDR 16
#define ST_ITEM 10
#define ST_MAX_ITEMS ((ST_SECTOR - ST_HDR) / ST_ITEM)
#define ST_MAGIC 0x31545353u  /* "SST1" */
#define ST_F_DEFAULTS 1       /* a reset to defaults: no items, boot as if nothing was saved */

/* ST_K_REVERB: a reverb knob in 128 steps (records before 2026-11-29, still read);
   ST_K_REVERB16: in 16 bits (0..65536) */
enum { ST_K_SYNTH = 1, ST_K_VOICE, ST_K_REVERB, ST_K_CUTTER, ST_K_TWISTER, ST_K_MISC, ST_K_REVERB16 };

struct st_item {
    uint8_t kind, sub; /* sub: the voice for ST_K_VOICE */
    uint32_t key;      /* FNV-1a of the name (ST_K_CUTTER: the CC number) */
    int32_t val;
};

uint32_t st_crc32(const uint8_t* p, int n);
uint32_t st_fnv(const char* s);
/* a record into buf (ST_SECTOR bytes): its length */
int st_encode(uint8_t* buf, uint32_t seq, uint16_t flags, const struct st_item* it, int n);
/* a record's header and CRC: the number of items, -1 not a valid record */
int st_check(const uint8_t* rec, uint32_t* seq, uint16_t* flags);
void st_item_at(const uint8_t* rec, int i, struct st_item* out);
/* the newest valid record among nslots sectors read through rd (offset in the area, buffer,
   length; 0 ok): its slot, -1 none. buf: ST_SECTOR bytes, left holding that record. */
int st_scan(int nslots, int (*rd)(uint32_t off, uint8_t* buf, int len), uint8_t* buf, uint32_t* seq);

#endif
