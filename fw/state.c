/* The playing state kept through power cycles (the board has no shutdown: it gets unplugged).
 *
 * What: every synth knob (presets A / B and the morph too, so the tweaks never kept come back),
 * each sampler voice's controls (bank and sample included), the reverb's knobs, the cutter
 * channel's CCs (fw/esplink.c sends them to the ESP when the link comes up), the Twister's
 * instrument and bank, MIDI clock follow. A Machinedrum kit load sends its own values over them,
 * as before.
 *
 * Where: a ring of 4 KB sectors in the board's 16 MB SPI flash at 13 MB (above the bitstream and
 * the firmware, below the top 2 MB that this unit's status register protects; the code writes
 * nowhere else), one record per sector (fw/state_rec.c: items
 * keyed by name hashes, sequence number, CRC). At boot the newest valid record is restored; a
 * write cut short by the power fails its CRC and the one before stands.
 *
 * When: the state is gathered every 250 ms; once it has changed and then stayed for 5 s (or
 * after 30 s of continuous change) it goes to the next sector. The erase (~50-300 ms) and the 256-
 * byte pages are issued and their busy bit polled from the main loop, the header page last, then
 * the whole record read back. 256 sectors: decades of constant knob turning before the flash wears.
 *
 * Defaults: hold UP while plugging in (until the firmware runs, ~8 s) and the saved state is ignored; hold
 * UP for 2 s while it runs and it writes an empty "defaults" record and reboots. Console "state".
 */
#include "state.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <generated/csr.h>
#include <system.h>

#include "../include/sampler_regs.h"
#include "../include/synth_params.h"
#include "engine.h"
#include "esplink.h"
#include "mapping.h"
#include "midimap.h"
#include "reverb.h"
#include "slot.h"
#include "state_rec.h"
#include "synth.h"
#include "synth_ctl.h"
#include "twister.h"

#define ST_BASE 0xD00000u  /* 13..14 MB: below the top 2 MB the flash's protection bits cover here */
#define ST_SLOTS 256
#define QUIET (5 * 48000)  /* samples unchanged before a save */
#define LONGEST (30 * 48000)
#define GATHER (12000)     /* every 250 ms */
#define BTN_UP (1u << 2)   /* buttons_in: PWRn, F2, UP, DOWN, LEFT, RIGHT */

static inline uint32_t now(void) { return eng_status(SMP_SG_SAMPLES); }

#if defined(CSR_SPIFLASH_MASTER_CS_ADDR)
/* ---- the flash, through LiteSPI's master port (bit-wide, 25 MHz) ------------------------------ */
static int in_area(uint32_t a, uint32_t n) { return a >= ST_BASE && n <= ST_SLOTS * ST_SECTOR && a - ST_BASE <= ST_SLOTS * ST_SECTOR - n; }

static void sf_begin(void) {
    while ((spiflash_master_status_read() >> CSR_SPIFLASH_MASTER_STATUS_RX_READY_OFFSET) & 1)
        spiflash_master_rxtx_read();
    spiflash_master_phyconfig_write((8u << CSR_SPIFLASH_MASTER_PHYCONFIG_LEN_OFFSET) |
                                    (1u << CSR_SPIFLASH_MASTER_PHYCONFIG_WIDTH_OFFSET) |
                                    (1u << CSR_SPIFLASH_MASTER_PHYCONFIG_MASK_OFFSET));
    spiflash_master_cs_write(1);
}
static void sf_end(void) { spiflash_master_cs_write(0); }
static uint8_t sf_x(uint8_t b) {
    while (!((spiflash_master_status_read() >> CSR_SPIFLASH_MASTER_STATUS_TX_READY_OFFSET) & 1))
        ;
    spiflash_master_rxtx_write(b);
    while (!((spiflash_master_status_read() >> CSR_SPIFLASH_MASTER_STATUS_RX_READY_OFFSET) & 1))
        ;
    return (uint8_t)spiflash_master_rxtx_read();
}
static void sf_addr(uint8_t op, uint32_t a) {
    sf_x(op), sf_x((uint8_t)(a >> 16)), sf_x((uint8_t)(a >> 8)), sf_x((uint8_t)a);
}
static uint8_t sf_status(void) { /* as LiteX: the last of three reads is the stable one */
    sf_begin();
    sf_x(0x05);
    sf_x(0);
    sf_x(0);
    const uint8_t s = sf_x(0);
    sf_end();
    return s;
}
static void sf_wren(void) {
    sf_begin();
    sf_x(0x06);
    sf_end();
}
static int fl_read(uint32_t off, uint8_t* buf, int len) {
    if (!in_area(ST_BASE + off, (uint32_t)len))
        return -1;
    sf_begin();
    sf_addr(0x03, ST_BASE + off);
    for (int i = 0; i < len; ++i)
        buf[i] = sf_x(0);
    sf_end();
    return 0;
}
static int fl_erase(uint32_t a) { /* starts it; busy until sf_status() & 1 clears */
    if (!in_area(a, ST_SECTOR) || (a & (ST_SECTOR - 1)))
        return -1;
    sf_wren();
    sf_begin();
    sf_addr(0x20, a);
    sf_end();
    return 0;
}
static int fl_page(uint32_t a, const uint8_t* d, int n) { /* within one 256-byte page */
    if (!in_area(a, (uint32_t)n) || n <= 0 || n > 256 || ((a & 255) + (uint32_t)n) > 256)
        return -1;
    sf_wren();
    sf_begin();
    sf_addr(0x02, a);
    for (int i = 0; i < n; ++i)
        sf_x(d[i]);
    sf_end();
    return 0;
}
/* the status register's block protection (top-down, IS25LP128: BP n = the top 64 KB << (n - 1),
   8 and up treated as all): 1 when it reaches the area */
static int area_protected(uint8_t sr) {
    const int bp = (sr >> 2) & 15;
    if (!bp)
        return 0;
    if (bp >= 8)
        return 1;
    const uint32_t start = 0x1000000u - (0x10000u << (bp - 1));
    return ST_BASE + ST_SLOTS * ST_SECTOR > start;
}
static int fl_wait(uint32_t max_ms) { /* blocking (boot, defaults) */
    const uint32_t t0 = now();
    while (sf_status() & 1)
        if (now() - t0 > max_ms * 48)
            return -1;
    return 0;
}
#define HAVE_FLASH 1
#else
static int fl_read(uint32_t off, uint8_t* buf, int len) { (void)off, (void)buf, (void)len; return -1; }
#define HAVE_FLASH 0
#endif

/* ---- the state: gather and restore -------------------------------------------------------------- */
static struct st_item g_it[ST_MAX_ITEMS];
static uint32_t g_syn_hash[SP_NUM], g_mt_hash[MT_NUM], g_rk_hash[RK_NUM];
static uint32_t K_INST, K_BANK, K_CLOCK;

/* Ranges that grew: a knob position means another choice (or value) in the longer range, so
   records keep these under a new key ("slot1#4": four models since the low-pass gate; the LFOs'
   shapes to 11 and modes to 15 since the generators; the system routes' destinations to 73 since
   the cutter's time page) and an older record's, under the plain name, are read in their old range
   (all from 0). A range that grows again: a new key, the previous one as the old (one step back). */
static const struct { int p, old_hi; const char* key; } g_grown[] = {
    {SP_SLOT1, 2, "slot1#4"}, {SP_SLOT2, 2, "slot2#4"}, {SP_SLOT3, 2, "slot3#4"}, {SP_SLOT4, 2, "slot4#4"},
    {SP_LFO1SHAPE, 5, "lfo1Shape#12"}, {SP_LFO2SHAPE, 5, "lfo2Shape#12"}, {SP_LFO3SHAPE, 5, "lfo3Shape#12"},
    {SP_LFO4SHAPE, 5, "lfo4Shape#12"}, {SP_LFO1MODE, 2, "lfo1Mode#16"}, {SP_LFO2MODE, 2, "lfo2Mode#16"},
    {SP_LFO3MODE, 2, "lfo3Mode#16"}, {SP_LFO4MODE, 2, "lfo4Mode#16"},
    {SP_SR1DST, 65, "sr1Dst#74"}, {SP_SR2DST, 65, "sr2Dst#74"}, {SP_SR3DST, 65, "sr3Dst#74"},
    {SP_SR4DST, 65, "sr4Dst#74"}};
#define N_GROWN ((int)(sizeof(g_grown) / sizeof(g_grown[0])))
static uint32_t g_grown_old[N_GROWN];

static void hashes(void) {
    for (int p = 0; p < SP_NUM; ++p)
        g_syn_hash[p] = st_fnv(sy_param_name(p));
    for (int i = 0; i < N_GROWN; ++i) {
        g_grown_old[i] = g_syn_hash[g_grown[i].p];
        g_syn_hash[g_grown[i].p] = st_fnv(g_grown[i].key);
    }
    for (int t = 0; t < MT_NUM; ++t)
        g_mt_hash[t] = st_fnv(mm_target_names[t]);
    for (int k = 0; k < RK_NUM; ++k)
        g_rk_hash[k] = st_fnv(rk_names[k]);
    K_INST = st_fnv("twisterInstrument"), K_BANK = st_fnv("twisterBank"), K_CLOCK = st_fnv("clockFollow");
}

static int gather(struct st_item* it) {
    int n = 0;
#define ADD(k, s, key, v) do { if (n < ST_MAX_ITEMS) it[n++] = (struct st_item){(k), (uint8_t)(s), (key), (int32_t)(v)}; } while (0)
    if (synth_present())
        for (int p = 0; p < SP_NUM; ++p)
            ADD(ST_K_SYNTH, 0, g_syn_hash[p], synth_knob_get(p));
    for (int s = 0; s < NUM_SLOTS; ++s) /* each voice's cutter switch too (an older record has only voice 0's) */
        for (int t = 1; t < MT_NUM; ++t)
            ADD(ST_K_VOICE, s, g_mt_hash[t], mapping_slot_get(s, t));
    for (int k = 1; k < RK_NUM; ++k)
        ADD(ST_K_REVERB16, 0, g_rk_hash[k], reverb_knob_q16_value(k));
    for (int cc = 0; cc < 128; ++cc)
        if (esplink_cutter_cc(cc) >= 0)
            ADD(ST_K_CUTTER, 0, (uint32_t)cc, esplink_cutter_cc(cc));
    int inst, bank;
    twister_state(&inst, &bank);
    ADD(ST_K_TWISTER, 0, K_INST, inst);
    ADD(ST_K_TWISTER, 0, K_BANK, bank);
    ADD(ST_K_MISC, 0, K_CLOCK, g_clock_follow);
#undef ADD
    return n;
}

static void restore(const uint8_t* rec, int n) {
    static int sp[SP_NUM];
    static int32_t sk[SP_NUM];
    int ns = 0, inst = -1, bank = 0;
    static int32_t voice[NUM_SLOTS][MT_NUM];
    static uint8_t have[NUM_SLOTS][MT_NUM];
    memset(have, 0, sizeof(have));
    const int cch = mapping_cutter_channel();
    for (int i = 0; i < n; ++i) {
        struct st_item it;
        st_item_at(rec, i, &it);
        switch (it.kind) {
        case ST_K_SYNTH:
            for (int p = 0; p < SP_NUM; ++p)
                if (g_syn_hash[p] == it.key && ns < SP_NUM) {
                    sp[ns] = p, sk[ns++] = it.val;
                    break;
                }
            for (int g = 0; g < N_GROWN; ++g)
                if (g_grown_old[g] == it.key && ns < SP_NUM) { /* an older record: its value in the old range */
                    const int c = (int)(((int64_t)it.val * g_grown[g].old_hi + 32768) >> 16);
                    sp[ns] = g_grown[g].p;
                    sk[ns++] = sy_knob_of(g_grown[g].p, sy_param_is_int(g_grown[g].p) ? c : (double)it.val * g_grown[g].old_hi / 65536.0);
                    break;
                }
            break;
        case ST_K_VOICE:
            if (it.sub < NUM_SLOTS)
                for (int t = 1; t < MT_NUM; ++t)
                    if (g_mt_hash[t] == it.key) {
                        voice[it.sub][t] = it.val, have[it.sub][t] = 1;
                        break;
                    }
            break;
        case ST_K_REVERB: /* an older record: 128 steps */
        case ST_K_REVERB16:
            for (int k = 1; k < RK_NUM; ++k)
                if (g_rk_hash[k] == it.key) {
                    if (it.kind == ST_K_REVERB16)
                        reverb_knob_q16(k, it.val);
                    else
                        reverb_knob(k, (int)it.val);
                    break;
                }
            break;
        case ST_K_CUTTER: /* kept, and on to the ESP now or when its link comes up */
            if (cch && it.key < 128)
                esplink_forward_midi((uint8_t)(0xB0 | (cch - 1)), (uint8_t)it.key, (uint8_t)(it.val & 127));
            break;
        case ST_K_TWISTER:
            if (it.key == K_INST)
                inst = (int)it.val;
            else if (it.key == K_BANK)
                bank = (int)it.val;
            break;
        case ST_K_MISC:
            if (it.key == K_CLOCK)
                g_clock_follow = it.val != 0;
            break;
        default: break;
        }
    }
    synth_state_restore(ns, sp, sk);
    /* the voices: bank, then the sample, then the rest; the cutter switch last (it takes over
       some of the voice's controls) */
    static const int first[] = {MT_BANK, MT_BUFNUM};
    for (int s = 0; s < NUM_SLOTS; ++s) {
        for (int f = 0; f < 2; ++f)
            if (have[s][first[f]])
                mapping_slot_set(s, first[f], voice[s][first[f]]);
        for (int t = 1; t < MT_NUM; ++t)
            if (have[s][t] && t != MT_BANK && t != MT_BUFNUM && t != MT_CUTTER)
                mapping_slot_set(s, t, voice[s][t]);
        if (have[s][MT_CUTTER])
            mapping_slot_set(s, MT_CUTTER, voice[s][MT_CUTTER]);
    }
    if (inst >= 0)
        twister_state_set(inst, bank);
}

/* ---- autosave ----------------------------------------------------------------------------------- */
static uint8_t g_rec[ST_SECTOR];   /* the record being written */
static uint8_t g_chk[ST_SECTOR];   /* reads */
static struct {
    int ok, on, newest, next, len, phase, page, npages, bad, writes, verify_fail, fail_row, protect;
    uint32_t seq, saved_crc, seen_crc, changed_at, dirty_at, gather_at, saved_at, btn_at, poll_at, failed_at;
    int dirty, btn, up_boot;
} g = {.on = 1, .newest = -1};
enum { W_IDLE, W_ERASE, W_PROG, W_VERIFY };

static uint32_t snapshot_crc(int* n) {
    *n = gather(g_it);
    st_encode(g_chk, 0, 0, g_it, *n);
    return st_crc32(g_chk + ST_HDR, *n * ST_ITEM);
}

#if HAVE_FLASH
static void start_write(uint16_t flags) {
    int n = 0;
    if (!(flags & ST_F_DEFAULTS))
        n = gather(g_it);
    memset(g_rec, 0xFF, sizeof(g_rec));
    g.len = st_encode(g_rec, g.seq + 1, flags, g_it, n);
    g.npages = (g.len + 255) / 256;
    if (fl_erase(ST_BASE + (uint32_t)g.next * ST_SECTOR) == 0)
        g.phase = W_ERASE;
}

/* one step of a write in progress; 1 when it has finished (well or not) */
static int write_step(void) {
    if (sf_status() & 1)
        return 0; /* erase or page still busy */
    const uint32_t base = ST_BASE + (uint32_t)g.next * ST_SECTOR;
    switch (g.phase) {
    case W_ERASE:
        g.phase = W_PROG;
        g.page = 0;
        /* fall through */
    case W_PROG: { /* pages 1, 2, ... then 0, the header's, last */
        const int pg = g.page < g.npages - 1 ? g.page + 1 : 0;
        const int off = pg * 256, n = g.len - off < 256 ? g.len - off : 256;
        fl_page(base + (uint32_t)off, g_rec + off, n);
        if (++g.page >= g.npages)
            g.phase = W_VERIFY;
        return 0;
    }
    case W_VERIFY: {
        fl_read((uint32_t)g.next * ST_SECTOR, g_chk, g.len);
        const int same = !memcmp(g_chk, g_rec, (size_t)g.len);
        g.phase = W_IDLE;
        if (same) {
            g.newest = g.next;
            ++g.seq;
            g.saved_crc = st_crc32(g_rec + ST_HDR, g.len - ST_HDR);
            g.saved_at = now();
            ++g.writes;
            g.fail_row = 0;
        } else {
            /* not again right away (30 s), and not forever: a failing chip isn't erased in a loop */
            ++g.verify_fail, ++g.bad;
            g.failed_at = now();
            if (++g.fail_row >= 8 && g.on) {
                g.on = 0;
                printf("state: 8 saves in a row failed the read-back: autosave off until the next boot\n");
            }
        }
        g.next = (g.next + 1) % ST_SLOTS;
        return 1;
    }
    default: g.phase = W_IDLE; return 1;
    }
}

static int write_now(uint16_t flags) { /* blocking: defaults, console */
    if (g.phase != W_IDLE)
        while (!write_step())
            if (fl_wait(1000))
                return -1;
    start_write(flags);
    if (g.phase == W_IDLE)
        return -1;
    const int before = g.writes;
    for (int k = 0; k < 64 && g.phase != W_IDLE; ++k) {
        if (fl_wait(1000))
            return -1;
        write_step();
    }
    return g.writes > before ? 0 : -1;
}
#endif

static int btn_up(void) {
#ifdef CSR_BUTTONS_BASE
    return (buttons_in_read() & BTN_UP) != 0;
#else
    return 0;
#endif
}

/* UP is looked at from the firmware's first moment: the card and presets take seconds before state_boot */
void state_early(void) {
    if (btn_up())
        g.up_boot = 1;
}

void state_boot(void) {
    state_early();
    hashes();
#if HAVE_FLASH
    const uint8_t sr = sf_status();
    g.protect = area_protected(sr);
    uint32_t seq = 0;
    const int s = st_scan(ST_SLOTS, fl_read, g_rec, &seq);
    g.ok = 1;
    if (s >= 0) {
        g.newest = s, g.seq = seq, g.next = (s + 1) % ST_SLOTS;
        uint16_t flags = 0;
        const int n = st_check(g_rec, 0, &flags);
        if (g.up_boot) { /* the reset sticks: a defaults record */
            printf("state: UP held: the defaults (record %lu not restored)\n", (unsigned long)seq);
            if (!g.protect)
                write_now(ST_F_DEFAULTS);
        }
        else if (flags & ST_F_DEFAULTS)
            printf("state: record %lu is a reset to defaults\n", (unsigned long)seq);
        else {
            restore(g_rec, n);
            printf("state: restored record %lu (%d values, sector %d)\n", (unsigned long)seq, n, s);
        }
    } else
        printf("state: nothing saved yet\n");
    if (g.protect)
        printf("state: the flash's protection (status %02x) covers the area: no saving; console \"state unprotect\"\n", sr);
#else
    printf("state: no SPI flash master in this gateware: not kept\n");
#endif
    int n;
    g.seen_crc = snapshot_crc(&n);
    g.saved_crc = g.newest >= 0 ? g.seen_crc : 0; /* what was restored counts as saved */
    g.gather_at = now();
}

/* 1: a change waiting for its quiet 5 s; 2: changing all along (an LFO on a CC), saved every 30 s */
static int g_cont;
int state_unsaved(void) { return g.dirty ? 1 + g_cont : 0; }

void state_poll(void) {
#if HAVE_FLASH
    const uint32_t t = now();
    /* UP held 2 s: a defaults record, then a reboot */
    if (btn_up()) {
        if (!g.btn)
            g.btn = 1, g.btn_at = t;
        else if (t - g.btn_at > 2 * 48000 && g.ok && !g.protect) {
            printf("state: UP held: back to the defaults, rebooting\n");
            write_now(ST_F_DEFAULTS);
            busy_wait(50);
            ctrl_reset_write(1);
        }
    } else
        g.btn = 0;
    if (!g.ok || g.protect)
        return;
    if (g.phase != W_IDLE) {
        if (t - g.poll_at >= 48) { /* its busy bit at most once a millisecond */
            g.poll_at = t;
            write_step();
        }
        return;
    }
    if (t - g.gather_at < GATHER)
        return;
    g.gather_at = t;
    int n;
    const uint32_t c = snapshot_crc(&n);
    if (c != g.seen_crc) {
        g.seen_crc = c;
        g.changed_at = t;
        if (!g.dirty)
            g.dirty_at = t;
    }
    g.dirty = c != g.saved_crc;
    if (g.on && g.dirty && (t - g.changed_at >= QUIET || t - g.dirty_at >= LONGEST) &&
        (!g.fail_row || t - g.failed_at >= LONGEST)) {
        g_cont = t - g.changed_at < QUIET;
        start_write(0);
    }
#endif
}

void state_console(int argc, char** argv) {
    const char* c = argc > 1 ? argv[1] : "";
#if HAVE_FLASH
    if (!strcmp(c, "save")) {
        printf(write_now(0) ? "state: save FAILED\n" : "state: saved record %lu\n", (unsigned long)g.seq);
        return;
    }
    if (!strcmp(c, "defaults")) { /* the next boot starts from the defaults */
        printf(write_now(ST_F_DEFAULTS) ? "state: FAILED\n" : "state: defaults record %lu: reboot for them\n", (unsigned long)g.seq);
        return;
    }
    if (!strcmp(c, "unprotect")) {
        const uint8_t sr = sf_status();
        sf_wren();
        sf_begin();
        sf_x(0x01);
        sf_x((uint8_t)(sr & ~0x3C));
        sf_end();
        fl_wait(100);
        g.protect = area_protected(sf_status());
        printf("state: flash status %02x -> %02x\n", sr, sf_status());
        return;
    }
    if (!strcmp(c, "erase")) { /* every sector of the area: nothing saved */
        for (int s = 0; s < ST_SLOTS; ++s)
            if (fl_erase(ST_BASE + (uint32_t)s * ST_SECTOR) || fl_wait(500)) {
                printf("state: erase failed at sector %d\n", s);
                return;
            }
        g.newest = -1, g.next = 0, g.saved_crc = 0;
        printf("state: area erased\n");
        return;
    }
#endif
    if (!strcmp(c, "on") || !strcmp(c, "off")) {
        g.on = !strcmp(c, "on"), g.fail_row = 0;
    } else if (!strcmp(c, "dump") && g.newest >= 0) {
        if (fl_read((uint32_t)g.newest * ST_SECTOR, g_chk, ST_SECTOR) == 0) {
            const int n = st_check(g_chk, 0, 0);
            int per[8] = {0};
            for (int i = 0; i < n; ++i) {
                struct st_item it;
                st_item_at(g_chk, i, &it);
                ++per[it.kind & 7];
            }
            printf("state: record %lu: %d items (synth %d, voices %d, reverb %d, cutter %d, twister %d, misc %d)\n",
                   (unsigned long)g.seq, n, per[ST_K_SYNTH], per[ST_K_VOICE], per[ST_K_REVERB] + per[ST_K_REVERB16],
                   per[ST_K_CUTTER],
                   per[ST_K_TWISTER], per[ST_K_MISC]);
        }
        return;
    } else if (*c) {
        puts("state [save | defaults | on | off | dump | erase | unprotect]");
        return;
    }
    const uint32_t t = now();
    printf("state: %s, autosave %s; flash 0x%06lx, %d sectors, newest %d (record %lu), next %d\n",
           g.ok ? (g.protect ? "flash write-protected" : "kept in flash") : "not kept", g.on ? "on" : "off",
           (unsigned long)ST_BASE, ST_SLOTS, g.newest, (unsigned long)g.seq, g.next);
    printf("       %s; %d writes this boot, %d failed the read-back; last save %lu s ago; UP %s\n",
           g.dirty ? "changed, waiting to save" : "saved", g.writes, g.verify_fail,
           g.saved_at ? (unsigned long)((t - g.saved_at) / 48000) : 0ul, btn_up() ? "held" : "up");
#ifdef CSR_BUTTONS_BASE
    printf("       buttons %02lx (PWRn F2 UP DOWN LEFT RIGHT)\n", (unsigned long)buttons_in_read());
#endif
}
