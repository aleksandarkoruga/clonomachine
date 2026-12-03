/* The SD card: native 4-bit mode on LiteX's litesdcard core.
 *
 * Derived from LiteX's liblitesdcard/sdcard.c (BSD-2-Clause; Copyright 2017-2020 Florent
 * Kermarrec, 2019-2020 Gabriel L. Somlo, 2019 Kees Jongenburger, 2018 bunnie, 2020 Antmicro),
 * cut to what the firmware uses and made to survive the faults the core hides (found 2026-12-02,
 * after a preset save left a rename half done):
 *
 *  - litesdcard drops a command response with a bad CRC without saying so (cmd_event's CRC bit
 *    is tied to 0) and skips the data phase. On a write the card took the command and waits for
 *    the block (state rcv); the DMA has already pushed the block into the 512-byte FIFO in front
 *    of the core (nothing ever empties it), and the library reported success. The next command
 *    is illegal in rcv, and the next write that gets through sends the stale block first, to its
 *    own sector. Here every write is one block (CMD24), a data phase that ran is told from one
 *    that didn't (a real one keeps the core busy >= 45 us; then CMD13: back in tran), and a
 *    dropped one is finished with CMD12 and the same CMD24 without re-arming the DMA: the block
 *    waiting in the FIFO goes where it belongs and the FIFO is empty again.
 *  - every wait is bounded (the library looped forever on the core's done bits). A core that
 *    never finishes (its write path waits for the card's CRC token and busy without a timeout)
 *    is reported and the card is left alone (SDC_DEAD) until a reboot.
 *  - data commands are sent once (the library re-sent them up to 16 times: after a lost response
 *    the card is already in its data state, where the repeat is illegal); a failed transfer is
 *    retried after the card's state is checked (CMD12, or a full re-init).
 *  - a read whose data phase didn't finish may leave bytes in the read DMA's FIFO, which would
 *    shift every later read: after one, the MBR is read again and compared with its copy.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include <generated/csr.h>
#include <generated/soc.h>
#include <system.h>

#include "sdc.h"

#ifdef CSR_SDCARD_BASE

#define CLK_INIT 400000
#define CLK_RUN 25000000 /* sys / 2 = 22.5 MHz, high-speed mode */

enum { R_NONE = 0, R_SHORT = 1, R_LONG = 2, R_BUSY = 3, R_CRC = 4 }; /* the core's cmd_command */
enum { X_NONE = 0, X_READ = 1, X_WRITE = 2 };
enum { ST_TRAN = 4, ST_DATA = 5, ST_RCV = 6, ST_PRG = 7 }; /* CURRENT_STATE in the card status */

/* polls of >= 10 us: 100000 of them >= 1 s (the core's own command and read timeouts are 1 s) */
#define POLL_US 10
#define POLLS_S 100000u

static unsigned g_rca, g_ccs = 1, g_cmd23, g_dead, g_up;
static uint8_t g_switch[64] __attribute__((aligned(4)));
static uint32_t g_scr[2] __attribute__((aligned(4)));
static uint8_t g_mbr[512] __attribute__((aligned(4))), g_chk[512] __attribute__((aligned(4)));
static int g_mbr_have;

static struct {
    uint32_t reads, rblocks, writes, wblocks, rerr, werr, recovered, failed, dropped, reinits;
} g_n;
#define LOG_N 16
static struct {
    uint32_t seq, block;
    uint16_t count;
    char op;
    uint8_t err, state, attempt;
} g_log[LOG_N];
static unsigned g_log_n;
static uint32_t g_seq;

const char* sdc_err_name(int e) {
    static const char* const n[] = {"ok",     "cmd timeout",  "cmd error", "data crc", "data error", "data timeout",
                                    "no data phase", "card state", "stuck", "dead", "no card"};
    return e >= 0 && e < (int)(sizeof(n) / sizeof(n[0])) ? n[e] : "?";
}

static void log_err(char op, uint32_t block, uint32_t count, int err, int state, int attempt) {
    const unsigned i = g_log_n++ % LOG_N;
    g_log[i].seq = g_seq, g_log[i].block = block, g_log[i].count = (uint16_t)count, g_log[i].op = op;
    g_log[i].err = (uint8_t)err, g_log[i].state = (uint8_t)state, g_log[i].attempt = (uint8_t)attempt;
}

static int dead(const char* why) {
    if (!g_dead)
        printf("SD: %s: the card is left alone until the board restarts\n", why);
    g_dead = 1;
    return SDC_DEAD;
}

/* ---- commands ---------------------------------------------------------------------------- */

static int wait_cmd(void) {
    for (uint32_t i = 0; i < POLLS_S * 3 / 2; ++i) {
        const uint32_t ev = sdcard_core_cmd_event_read();
        busy_wait_us(POLL_US);
        if (ev & 1)
            return ev & 4 ? SDC_CMD_TIMEOUT : ev & 2 ? SDC_CMD_ERROR : SDC_OK;
    }
    return SDC_STUCK;
}

/* the data phase: *polls = how long it ran (0: it had ended before the first look, i.e. the
   core skipped it) */
static int wait_data(uint32_t limit, uint32_t* polls) {
    for (uint32_t i = 0; i < limit; ++i) {
        const uint32_t ev = sdcard_core_data_event_read();
        if (ev & 1) {
            if (polls)
                *polls = i;
            return ev & 4 ? SDC_DATA_TIMEOUT : ev & 8 ? SDC_DATA_CRC : ev & 2 ? SDC_DATA_ERROR : SDC_OK;
        }
        busy_wait_us(POLL_US);
    }
    return SDC_STUCK;
}

static int command(uint32_t arg, unsigned cmd, unsigned flags) {
    if (g_dead)
        return SDC_DEAD;
    /* the core takes a command only when idle (its data-done bit set); a card's busy may run */
    if (!(sdcard_core_data_event_read() & 1) && wait_data(POLLS_S * 5, 0) == SDC_STUCK)
        return dead("the SD controller never finished a transfer");
    sdcard_core_cmd_argument_write(arg);
    sdcard_core_cmd_command_write((cmd << 8) | flags);
    sdcard_core_cmd_send_write(1);
    const int st = wait_cmd();
    return st == SDC_STUCK ? dead("the SD controller never answered") : st;
}

static uint32_t response(void) {
    uint32_t r[4];
    csr_rd_buf_uint32(CSR_SDCARD_CORE_CMD_RESPONSE_ADDR, r, 4);
    return r[0];
}

static uint32_t addr(uint32_t block) { return g_ccs ? block : block * 512; }

/* CMD13: the card's state, -1 no answer. A response with a bad CRC still lands (the core keeps
   it), so an unusual state is asked for again. */
static int card_state(void) {
    int s = -1;
    for (int i = 0; i < 2; ++i) {
        if (command(g_rca << 16, 13, R_SHORT | R_CRC) != SDC_OK)
            continue;
        const int t = (int)((response() >> 9) & 0xF);
        if (t == ST_TRAN || t == ST_PRG || t == s)
            return t;
        s = t;
    }
    return s;
}

/* back to tran: rcv / data get CMD12, prg is waited for (bounded); the state reached */
static int settle(void) {
    int s = card_state();
    if (s == ST_RCV || s == ST_DATA) {
        (void)command(0, 12, R_BUSY | R_CRC);
        s = card_state();
    }
    for (int i = 0; i < 1000 && s == ST_PRG; ++i) {
        busy_wait_us(1000);
        s = card_state();
    }
    return s;
}

/* ---- init (LiteX's sequence, bounded) ------------------------------------------------------ */

void sdc_set_clk(unsigned long hz) {
    uint32_t div = hz ? (uint32_t)((CONFIG_CLOCK_FREQUENCY + hz - 1) / hz) : 256;
    sdcard_phy_clocker_divider_write(div < 2 ? 2 : div > 256 ? 256 : div);
}

/* a small read into buf through the DMA (CMD6's status, ACMD51's SCR): 1 ok */
static int small_read(void* buf, uint32_t len, uint32_t arg, unsigned cmd) {
    sdcard_block2mem_dma_enable_write(0);
    sdcard_block2mem_dma_base_write((uint64_t)(uintptr_t)buf);
    sdcard_block2mem_dma_length_write(len);
    sdcard_block2mem_dma_enable_write(1);
    sdcard_core_block_length_write(len);
    sdcard_core_block_count_write(1);
    int ok = command(arg, cmd, (X_READ << 5) | R_SHORT | R_CRC) == SDC_OK && wait_data(POLLS_S * 2, 0) == SDC_OK;
    uint32_t i = 0;
    while (ok && !(sdcard_block2mem_dma_done_read() & 1) && i++ < 100000)
        busy_wait_us(1);
    ok = ok && (sdcard_block2mem_dma_done_read() & 1);
    sdcard_block2mem_dma_enable_write(0);
    flush_cpu_dcache(); /* the L2 is shared by the DMA and the CPU */
    return ok;
}

static int read_once(uint32_t block, uint32_t count, void* buf, int* partial);

/* tries: CMD8 attempts (each up to the core's 1 s timeout without a card) */
static int init_card(int tries) {
    g_up = 0;
    sdcard_phy_settings_write(0); /* 1-bit */
    sdc_set_clk(CLK_INIT);
    int t;
    for (t = 0; t < tries; ++t) {
        busy_wait(1);
        sdcard_phy_init_initialize_write(1); /* 80 clocks */
        busy_wait(1);
        (void)command(0, 0, R_NONE); /* CMD0: idle */
        busy_wait(1);
        if (command(0x1aa, 8, R_SHORT | R_CRC) == SDC_OK) /* CMD8: 2.7-3.6 V, check pattern */
            break;
        if (g_dead)
            return 0;
    }
    if (t == tries)
        return 0;
    sdc_set_clk(CLK_RUN);
    busy_wait(1);
    uint32_t ocr = 0;
    for (t = 0; t < 1000; ++t) {
        (void)command(0, 55, R_SHORT | R_CRC);
        if (command(0x10ff8000 | 0x60000000, 41, R_SHORT) == SDC_OK && ((ocr = response()) & 0x80000000))
            break; /* ACMD41 (no CRC on R3): busy bit set = ready */
        if (g_dead)
            return 0;
        busy_wait(1);
    }
    if (t == 1000)
        return 0;
    g_ccs = (ocr >> 30) & 1; /* block addressing */
    if (command(0, 2, R_LONG | R_CRC) != SDC_OK || command(0, 3, R_SHORT | R_CRC) != SDC_OK)
        return 0;
    g_rca = (response() >> 16) & 0xffff;
    if (command(g_rca << 16, 10, R_LONG | R_CRC) != SDC_OK || command(g_rca << 16, 9, R_LONG | R_CRC) != SDC_OK ||
        command(g_rca << 16, 7, R_BUSY | R_CRC) != SDC_OK)
        return 0;
    /* CMD6: high speed (SDR25), and check the card took it */
    memset(g_switch, 0, sizeof(g_switch));
    if (!small_read(g_switch, 64, (1u << 31) | (0xffffff & ~0xfu) | 1, 6) || (g_switch[16] & 0xf) != 1)
        return 0;
    /* ACMD51: the SCR (4-bit bus, CMD23) */
    if (command(g_rca << 16, 55, R_SHORT | R_CRC) != SDC_OK || !small_read(g_scr, 8, 0, 51))
        return 0;
    const uint32_t scr0 = ((g_scr[0] >> 24) & 0xff) | ((g_scr[0] >> 8) & 0xff00) | ((g_scr[0] & 0xff00) << 8) |
                          ((g_scr[0] & 0xff) << 24);
    g_cmd23 = (scr0 >> 1) & 1;
    if ((scr0 >> 18) & 1) { /* ACMD6: 4-bit bus */
        if (command(g_rca << 16, 55, R_SHORT | R_CRC) != SDC_OK || command(2, 6, R_SHORT | R_CRC) != SDC_OK)
            return 0;
        sdcard_phy_settings_write(1);
    }
    if (command(512, 16, R_SHORT | R_CRC) != SDC_OK) /* CMD16: 512-byte blocks */
        return 0;
    g_up = 1;
    if (!g_mbr_have) { /* the reference for the read DMA's alignment */
        int partial;
        g_mbr_have = read_once(0, 1, g_mbr, &partial) == SDC_OK;
    }
    return 1;
}

int sdc_init(void) { return !g_dead && init_card(1000); } /* as LiteX's: waits for a card */

static int reinit(void) {
    ++g_n.reinits;
    return init_card(20);
}

/* ---- reads ------------------------------------------------------------------------------- */

static int read_once(uint32_t block, uint32_t count, void* buf, int* partial) {
    *partial = 0;
    sdcard_block2mem_dma_enable_write(0);
    sdcard_block2mem_dma_base_write((uint64_t)(uintptr_t)buf);
    sdcard_block2mem_dma_length_write(512 * count);
    sdcard_block2mem_dma_enable_write(1);
    sdcard_core_block_length_write(512);
    sdcard_core_block_count_write(count);
    int st = SDC_OK;
    uint32_t polls = 1;
    if (count > 1 && g_cmd23)
        st = command(count, 23, R_SHORT | R_CRC);
    if (st == SDC_OK)
        st = command(addr(block), count > 1 ? 18 : 17, (X_READ << 5) | R_SHORT | R_CRC);
    if (st == SDC_OK) /* the PHY times out each block after 1 s */
        st = wait_data(POLLS_S * (count + 1), &polls);
    if (st == SDC_STUCK)
        st = dead("the SD controller never finished a read");
    if (count > 1 && !g_cmd23 && st != SDC_STUCK && st != SDC_DEAD) {
        const int s2 = command(0, 12, R_BUSY | R_CRC);
        if (st == SDC_OK)
            st = s2;
    }
    if (st == SDC_OK && polls == 0)
        st = SDC_DMA; /* the core dropped the response and skipped the data phase */
    /* the DMA, whatever happened: data with a bad CRC still arrives whole */
    const uint32_t lim = st == SDC_OK ? 1000000u : 20000u;
    uint32_t i = 0;
    while (!(sdcard_block2mem_dma_done_read() & 1) && i++ < lim)
        busy_wait_us(1);
    const int done = sdcard_block2mem_dma_done_read() & 1;
    sdcard_block2mem_dma_enable_write(0);
    if (!done) {
        *partial = 1; /* bytes may wait in the DMA's FIFO */
        if (st == SDC_OK)
            st = SDC_DMA;
    }
    flush_cpu_dcache(); /* the L2 is shared by the DMA and the CPU */
    return st;
}

/* the read DMA delivers whole blocks from where it should: the MBR as at the init. 1 yes,
   0 no (a definite mismatch), -1 couldn't tell (the read failed) */
static int aligned(void) {
    if (!g_mbr_have)
        return 1;
    int partial;
    if (read_once(0, 1, g_chk, &partial) != SDC_OK)
        return -1;
    return !memcmp(g_chk, g_mbr, 512);
}

int sdc_read(uint32_t block, uint32_t count, void* buf) {
    ++g_seq, ++g_n.reads, g_n.rblocks += count;
    if (g_dead)
        return SDC_DEAD;
    if (!g_up && !reinit())
        return SDC_NOINIT;
    int st = SDC_OK;
    for (int attempt = 0; attempt < 4; ++attempt) {
        int partial;
        st = read_once(block, count, buf, &partial);
        if (st == SDC_OK) {
            if (attempt)
                ++g_n.recovered;
            return SDC_OK;
        }
        if (st == SDC_DEAD)
            break;
        ++g_n.rerr;
        if (st == SDC_DMA)
            ++g_n.dropped;
        const int s = settle();
        log_err('R', block, count, st, s < 0 ? 15 : s, attempt);
        if (s != ST_TRAN && !reinit()) {
            st = g_dead ? SDC_DEAD : SDC_NOINIT;
            break;
        }
        if (partial && aligned() == 0) {
            st = dead("the SD read DMA lost its alignment");
            break;
        }
    }
    ++g_n.failed;
    return st;
}

/* ---- writes ------------------------------------------------------------------------------ */

/* the block into the write DMA's FIFO: done once the FIFO (512 bytes + the DMA's own) holds it */
static int dma_out(const void* buf) {
    sdcard_mem2block_dma_enable_write(0);
    sdcard_mem2block_dma_base_write((uint64_t)(uintptr_t)buf);
    sdcard_mem2block_dma_length_write(512);
    sdcard_mem2block_dma_enable_write(1);
    for (uint32_t i = 0; i < 100000; ++i) {
        if (sdcard_mem2block_dma_done_read() & 1)
            return 1;
        busy_wait_us(1);
    }
    return 0;
}

/* one block; queued: the block already waits in the FIFO (its data phase didn't run) */
static int write_block(uint32_t block, const void* buf, int queued) {
    int st = SDC_OK;
    for (int attempt = 0; attempt < 4; ++attempt) {
        if (g_dead)
            return SDC_DEAD;
        if (queued || attempt) { /* after a fault: the card back in tran first */
            const int s = settle();
            if (s != ST_TRAN && !reinit())
                return g_dead ? SDC_DEAD : SDC_NOINIT;
        }
        if (!queued && !dma_out(buf))
            return dead("the SD write DMA never filled");
        uint32_t polls = 0;
        st = command(addr(block), 24, (X_WRITE << 5) | R_SHORT | R_CRC);
        if (st == SDC_OK)
            st = wait_data(POLLS_S * 5, &polls); /* the block, the card's token and its busy */
        if (st == SDC_DEAD)
            return st;
        if (st == SDC_STUCK)
            return dead("the SD controller never finished a write");
        /* a data phase that ran: the card's token came (good or bad), or the core was busy for
           it; one that didn't (a timeout, or a response the core dropped): the block is still
           in the FIFO */
        const int ran = st == SDC_DATA_CRC || st == SDC_DATA_ERROR || (st == SDC_OK && polls > 0);
        const int s = card_state();
        if (st == SDC_OK && ran && (s == ST_TRAN || s == ST_PRG)) {
            if (s == ST_PRG)
                (void)settle();
            if (attempt || queued)
                ++g_n.recovered;
            return SDC_OK;
        }
        if (st == SDC_OK)
            st = ran ? SDC_STATE : SDC_DMA;
        if (!ran)
            ++g_n.dropped;
        ++g_n.werr;
        log_err('W', block, 1, st, s < 0 ? 15 : s, attempt);
        queued = !ran;
    }
    return st;
}

int sdc_write(uint32_t block, uint32_t count, const void* buf) {
    ++g_seq, ++g_n.writes, g_n.wblocks += count;
    if (g_dead)
        return SDC_DEAD;
    if (!g_up && !reinit())
        return SDC_NOINIT;
    const uint8_t* p = (const uint8_t*)buf;
    for (uint32_t i = 0; i < count; ++i, p += 512) {
        const int st = write_block(block + i, p, 0);
        if (st != SDC_OK) {
            ++g_n.failed;
            return st;
        }
    }
    return SDC_OK;
}

int sdc_dead(void) { return g_dead; }
uint32_t sdc_faults(void) { return g_n.rerr + g_n.werr; }

/* ---- the console ------------------------------------------------------------------------- */

void sdc_report(void) {
    printf("SD: %s, %s addressing, CMD23 %s, rca %04x\n", g_dead ? "LEFT ALONE (restart the board)" : g_up ? "up" : "not up",
           g_ccs ? "block" : "byte", g_cmd23 ? "yes" : "no", g_rca);
    printf("  reads %lu (%lu blocks), writes %lu (%lu blocks)\n", (unsigned long)g_n.reads, (unsigned long)g_n.rblocks,
           (unsigned long)g_n.writes, (unsigned long)g_n.wblocks);
    printf("  faults: reads %lu, writes %lu (dropped data phases %lu); recovered %lu, failed %lu, re-inits %lu\n",
           (unsigned long)g_n.rerr, (unsigned long)g_n.werr, (unsigned long)g_n.dropped, (unsigned long)g_n.recovered,
           (unsigned long)g_n.failed, (unsigned long)g_n.reinits);
    if (!g_dead && g_up) {
        const int s = card_state();
        uint32_t r[4];
        csr_rd_buf_uint32(CSR_SDCARD_CORE_CMD_RESPONSE_ADDR, r, 4);
        printf("  card state %d (4 = tran); CMD13 response words %08lx %08lx %08lx %08lx\n", s, (unsigned long)r[0],
               (unsigned long)r[1], (unsigned long)r[2], (unsigned long)r[3]);
    }
    const unsigned n = g_log_n < LOG_N ? g_log_n : LOG_N;
    if (n)
        printf("  the last %u faults (oldest first; op #, op, block x count, error, card state after, attempt):\n", n);
    for (unsigned k = 0; k < n; ++k) {
        const unsigned i = (g_log_n - n + k) % LOG_N;
        printf("    #%lu %c %lu x %u: %s, state %u, attempt %u\n", (unsigned long)g_log[i].seq, g_log[i].op,
               (unsigned long)g_log[i].block, g_log[i].count, sdc_err_name(g_log[i].err), g_log[i].state,
               g_log[i].attempt);
    }
}

/* The fault a dropped write response leaves, made on purpose: block a written normally and read
   back; block b put into the DMA's FIFO and CMD24 sent without a data phase (the card goes to
   rcv, the core reports nothing), then the recovery; then a normal write of a again (the FIFO
   must be empty: the pipeline still aligned). */
int sdc_selftest(uint32_t block, void* a, void* b, void* chk) {
    int partial;
    if (g_dead || !g_up)
        return -1;
    if (sdc_write(block, 1, a) != SDC_OK || sdc_read(block, 1, chk) != SDC_OK || memcmp(chk, a, 512)) {
        puts("sdtest: the plain write / read-back failed");
        return 1;
    }
    if (!dma_out(b))
        return 2;
    sdcard_core_block_length_write(512);
    sdcard_core_block_count_write(1);
    const int st = command(addr(block), 24, (X_NONE << 5) | R_SHORT | R_CRC);
    const int s = card_state();
    printf("sdtest: CMD24 without its data phase: %s, card state %d (6 = rcv)\n", sdc_err_name(st), s);
    const uint32_t dropped = g_n.dropped, recovered = g_n.recovered;
    const int w = write_block(block, b, 1);
    const int r = read_once(block, 1, chk, &partial);
    const int ok_b = w == SDC_OK && r == SDC_OK && !memcmp(chk, b, 512);
    printf("sdtest: recovery %s (recovered +%lu), block reads back as the queued one: %s\n", sdc_err_name(w),
           (unsigned long)(g_n.recovered - recovered), ok_b ? "yes" : "NO");
    (void)dropped;
    const int w2 = sdc_write(block, 1, a);
    const int r2 = read_once(block, 1, chk, &partial);
    const int ok_a = w2 == SDC_OK && r2 == SDC_OK && !memcmp(chk, a, 512);
    printf("sdtest: a normal write after it reads back right (the FIFO was empty): %s\n", ok_a ? "yes" : "NO");
    return ok_b && ok_a ? 0 : 3;
}

#else /* no SD card in the gateware */
int sdc_init(void) { return 0; }
int sdc_read(uint32_t b, uint32_t c, void* p) { (void)b, (void)c, (void)p; return SDC_NOINIT; }
int sdc_write(uint32_t b, uint32_t c, const void* p) { (void)b, (void)c, (void)p; return SDC_NOINIT; }
void sdc_set_clk(unsigned long hz) { (void)hz; }
int sdc_dead(void) { return 0; }
uint32_t sdc_faults(void) { return 0; }
void sdc_report(void) {}
int sdc_selftest(uint32_t b, void* x, void* y, void* z) { (void)b, (void)x, (void)y, (void)z; return -1; }
const char* sdc_err_name(int e) { (void)e; return "?"; }
#endif
