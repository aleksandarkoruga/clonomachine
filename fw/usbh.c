/* Minimal OHCI host for USB-MIDI devices, on the port directly or behind hubs, see usbh.h.
 *
 * The controller (SpinalHDL UsbOhci via LiteX usb_ohci, registers at USB_OHCI_CTRL_BASE)
 * walks endpoint / transfer descriptors in main RAM by DMA. The DMA goes through the same
 * L2 cache as the CPU and the CPU data cache is write-through, so the only care needed is
 * to invalidate the data cache before reading what the controller wrote.
 *
 * Root port: attach -> 100 ms debounce -> port reset -> enumeration at address 1. A MIDI
 * device (the MIDIStreaming interface's bulk IN endpoint) runs right away. A hub (class 9) gets
 * its ports powered and its status-change endpoint polled by the controller (the periodic list,
 * every frame); a port that changed is read with GET_STATUS, a device that arrives there gets the
 * same 100 ms debounce, the hub's port reset and an address of its own, then runs like one on
 * the root port, or, a hub again (7-port hubs are two 4-port hubs in one box), gets its ports
 * powered in turn. Every MIDI device has NBTD IN transfers always queued, so the controller goes
 * on reading while the CPU is busy elsewhere (cheap interfaces like the CH345 hold one event and
 * drop the next one if nobody reads in time: half the clock ticks at 173 bpm with one transfer
 * queued). usbh_service() retires finished transfers into one event ring with their arrival
 * time and requeues them; it only copies, so it also runs inside SD reads. usbh_poll() hands
 * the events, all devices merged, to mapping_midi_at(); a Midi Fighter Twister is a port of its
 * own instead (fw/twister.c: its channels 1..8 would collide with the MIDI pages), with MIDI out
 * to it (its colours and rings): a bulk OUT endpoint after the IN ones, NOTD transfers of up to
 * 16 packets, fed from a packet queue. The OXI E16 running our firmware (fw/e16.c, e16/) is another
 * port of its own, with a MIDI out of its own the same way (SysEx both ways: its pages and views).
 */
#include "usbh.h"

#include <stdio.h>
#include <string.h>

#include <generated/csr.h>
#include <generated/mem.h>
#include <system.h>

#include "../include/sampler_regs.h"
#include "engine.h"
#include "e16.h"
#include "mapping.h"
#include "twister.h"

int g_midi_monitor;

#ifdef USB_OHCI_CTRL_BASE

#define R(o) (*(volatile uint32_t*)(USB_OHCI_CTRL_BASE + (o)))
enum {
    HC_REVISION = 0x00, HC_CONTROL = 0x04, HC_CMDSTATUS = 0x08, HC_INTSTATUS = 0x0C, HC_INTDISABLE = 0x14,
    HC_HCCA = 0x18, HC_CTRL_HEAD = 0x20, HC_CTRL_CUR = 0x24, HC_BULK_HEAD = 0x28, HC_BULK_CUR = 0x2C,
    HC_FMINTERVAL = 0x34, HC_FMNUMBER = 0x3C, HC_PERIODICSTART = 0x40, HC_LSTHRESHOLD = 0x44,
    HC_RHDESCA = 0x48, HC_RHSTATUS = 0x50, HC_RHPORT1 = 0x54,
};
/* HcControl */
#define CTL_CBSR_4  3u
#define CTL_PLE     (1u << 2)
#define CTL_CLE     (1u << 4)
#define CTL_BLE     (1u << 5)
#define CTL_OPER    (2u << 6)
/* HcCommandStatus */
#define CMD_HCR     (1u << 0)
#define CMD_CLF     (1u << 1)
#define CMD_BLF     (1u << 2)
/* HcRhPortStatus */
#define PS_CCS      (1u << 0)
#define PS_PES      (1u << 1)
#define PS_PRS      (1u << 4)
#define PS_PPS      (1u << 8)
#define PS_LSDA     (1u << 9)
#define PS_CSC      (1u << 16)
#define PS_PESC     (1u << 17)
#define PS_PRSC     (1u << 20)
/* descriptors */
#define ED_SKIP     (1u << 14)
#define ED_LOWSPEED (1u << 13)
#define TD_ROUND    (1u << 18)
#define TD_SETUP    (0u << 19)
#define TD_OUT      (1u << 19)
#define TD_IN       (2u << 19)
#define TD_NOINT    (7u << 21)
#define TD_DATA0    (2u << 24)
#define TD_DATA1    (3u << 24)
#define TD_CC_NA    (15u << 28)
#define TD_CC(c)    ((c) >> 28)
/* hub class: port features, status bits */
#define HUB_PORT_RESET   4
#define HUB_PORT_POWER   8
#define HUB_C_CONNECTION 16 /* C_ENABLE 17, C_SUSPEND 18, C_OVER_CURRENT 19, C_RESET 20 */
#define HP_CONNECTION    (1u << 0)
#define HP_ENABLE        (1u << 1)
#define HP_RESETTING     (1u << 4)
#define HP_LOW_SPEED     (1u << 9)

struct ed { volatile uint32_t ctrl, tailp, headp, next; };
struct td { volatile uint32_t ctrl, cbp, next, be; };

#define NDEV  10 /* devices (MIDI devices and hubs), address = slot + 1; slot 0 the one on the root port */
#define NHUB  3
#define NPORT 7  /* ports per hub (its status-change bitmap's first byte) */
#define NBTD  8
#define NOTD  4   /* MIDI out transfers queued per port with MIDI out */
#define NOQ   1024 /* MIDI out packets waiting per port (the E16's page: ~1.5 KB of SysEx, 3 bytes a packet) */
#define NOUT  2   /* ports with MIDI out: the Twister, the E16 */
enum { OUT_TWISTER, OUT_E16 };
#define TWISTER_VID 0x2580
#define TWISTER_PID 0x0007
#define E16_VID 0x28E9    /* OXI E16 (our firmware keeps OXI's USB ID) */
#define E16_PID 0x1112
#define E16_SXMAX 256     /* a SysEx from the E16, reassembled */

static uint8_t g_hcca[256] __attribute__((aligned(256)));
static struct ed g_ed_ctrl __attribute__((aligned(16)));
static struct ed g_ed_bulk[NDEV] __attribute__((aligned(16)));    /* bulk IN endpoints, one per slot, linked */
static struct ed g_ed_int[NHUB] __attribute__((aligned(16)));     /* hubs' status-change endpoints, linked   */
static struct td g_td[4] __attribute__((aligned(16)));            /* control: setup, data, status, dummy     */
static struct td g_btd[NDEV][NBTD + 1] __attribute__((aligned(16))); /* bulk IN rings: NBTD queued + dummy */
static struct td g_itd[NHUB][2] __attribute__((aligned(16)));     /* status change: one queued + dummy       */
static uint8_t g_setup[8] __attribute__((aligned(4)));
static uint8_t g_cbuf[512] __attribute__((aligned(4)));           /* control data (config descriptor)        */
static uint8_t g_bbuf[NDEV][NBTD + 1][64] __attribute__((aligned(4))); /* bulk IN buffers, one per TD      */
static uint8_t g_ibuf[NHUB][8] __attribute__((aligned(4)));       /* hubs' port bitmaps                       */
static struct ed g_ed_out[NOUT] __attribute__((aligned(16)));     /* MIDI out (Twister, E16), after the IN EDs */
static struct td g_otd[NOUT][NOTD + 1] __attribute__((aligned(16))); /* MIDI out rings: NOTD + dummy          */
static uint8_t g_obuf[NOUT][NOTD + 1][64] __attribute__((aligned(4)));
static uint8_t g_oq[NOUT][NOQ][4];                                /* packets waiting for a transfer          */
static uint32_t g_oq_r[NOUT], g_oq_w[NOUT];
static struct {
    int dev;                              /* the slot with this MIDI out, -1 none          */
    int head, tail;                       /* oldest queued TD, the dummy                   */
    uint16_t mps;
    uint32_t packets, errors, drops;
} g_out[NOUT] = {{-1, 0, 0, 64, 0, 0, 0}, {-1, 0, 0, 64, 0, 0, 0}};
static struct {                           /* the E16's SysEx coming in                      */
    uint8_t b[E16_SXMAX];
    int n, bad;
    uint32_t whole, lost;
} g_e16rx;
static struct { uint32_t t; uint8_t b[4]; uint8_t dev; } g_ev[256]; /* events in arrival order            */
static uint32_t g_ev_r, g_ev_w;

/* the root port */
enum { ST_OFF, ST_IDLE, ST_DEBOUNCE, ST_RESET, ST_RUN, ST_FAIL };
static const char* const g_st_name[] = {"no controller", "waiting for a device", "debounce", "port reset",
                                        "running", "enumeration failed"};
static struct {
    int state, lowspeed;
    uint32_t t0;                          /* state entry time, samples                     */
    uint32_t attaches, bounces, ev_drops, errors;
    int resets;                           /* controller port resets in the last port reset */
    const char* step;                     /* enumeration step (for the failure message)   */
} g_u;

/* a device: a MIDI device (on: its bulk IN endpoint is in the list) or a hub (hub >= 0) */
static struct dev {
    int used, on, hub;                    /* hub: its index in g_hub, else -1               */
    int twister;                          /* a Midi Fighter Twister: its own port           */
    int e16;                              /* an OXI E16 (our firmware): its own port        */
    int parent, port;                     /* the hub it is on (-1: the root port), its port  */
    int lowspeed, bhead, btail;           /* bulk ring: oldest queued TD, the dummy at the tail */
    uint8_t addr, in_ep, out_ep, iface, cfg, cls, devcls;
    uint8_t running;                      /* running status (the CH345 leaves it out)         */
    uint16_t vid, pid, mps0, in_mps, cfg_len;
    char product[40];
    uint32_t msgs, packets, errors, ring_max;
    uint32_t cc_count[16];                /* bulk-IN errors per OHCI condition code */
} g_dev[NDEV];

/* a hub */
enum { HP_EMPTY, HP_DEBOUNCE, HP_RESET, HP_RUN, HP_FAIL };
static const char* const g_hp_name[] = {"empty", "debounce", "port reset", "running", "failed"};
static struct hub {
    int used, dev, nports, ports_all;     /* its device slot; ports used (<= NPORT), its own count */
    uint16_t imps;
    uint32_t reads, int_errors;
    struct { int st, dev; uint32_t t0, tchk; } port[NPORT + 1]; /* dev: the slot there, -1 none */
} g_hub[NHUB];

static inline uint32_t now_samples(void) { return eng_status(SMP_SG_SAMPLES); }
static inline uint32_t ms_since(uint32_t t) { return (now_samples() - t) / 48; }
static inline void mb(void) { __asm__ volatile("fence" ::: "memory"); }
static uint32_t ptr(const volatile void* p) { return (uint32_t)(uintptr_t)p; }

void usbh_set_pull(int mode) {
#ifdef CSR_USB_PULL_BASE
    /* bits: dp, dn levels, dp_oe, dn_oe. 0: both driven low (host pull-downs), 1: released,
       >= 2: the raw bits (debug, e.g. 5 = D+ resistor driven high like a device) */
    usb_pull_ctrl_write(mode >= 2 ? (uint32_t)mode & 0xFu : mode ? 0x0u : 0xCu);
#else
    (void)mode;
#endif
}

/* the control endpoint's target: address, endpoint 0's packet size, speed */
static void ctrl_target(int addr, int mps, int lowspeed) {
    g_ed_ctrl.ctrl = ED_SKIP | (lowspeed ? ED_LOWSPEED : 0) | ((uint32_t)mps << 16) | (uint32_t)(addr & 0x7F);
}

/* One control transfer on endpoint 0 of the control target. dir_in: data stage IN. Returns bytes
   of data moved or -1 (the TD condition code is printed). */
static int control(uint8_t rtype, uint8_t req, uint16_t val, uint16_t idx, uint16_t len) {
    const int in = (rtype & 0x80) != 0;
    if (len > sizeof(g_cbuf))
        len = sizeof(g_cbuf);
    g_setup[0] = rtype;
    g_setup[1] = req;
    g_setup[2] = (uint8_t)val;
    g_setup[3] = (uint8_t)(val >> 8);
    g_setup[4] = (uint8_t)idx;
    g_setup[5] = (uint8_t)(idx >> 8);
    g_setup[6] = (uint8_t)len;
    g_setup[7] = (uint8_t)(len >> 8);
    struct td *t0 = &g_td[0], *t1 = &g_td[1], *t2 = &g_td[2], *t3 = &g_td[3];
    memset((void*)g_td, 0, sizeof(g_td));
    t0->ctrl = TD_CC_NA | TD_DATA0 | TD_SETUP | TD_NOINT;
    t0->cbp = ptr(g_setup);
    t0->be = ptr(g_setup) + 7;
    t0->next = ptr(len ? t1 : t2);
    if (len) {
        t1->ctrl = TD_CC_NA | TD_DATA1 | (in ? TD_IN : TD_OUT) | TD_NOINT | TD_ROUND;
        t1->cbp = ptr(g_cbuf);
        t1->be = ptr(g_cbuf) + len - 1;
        t1->next = ptr(t2);
    }
    t2->ctrl = TD_CC_NA | TD_DATA1 | ((in && len) ? TD_OUT : TD_IN) | TD_NOINT;
    t2->next = ptr(t3);
    g_ed_ctrl.tailp = ptr(t3);
    g_ed_ctrl.headp = ptr(t0);
    g_ed_ctrl.ctrl &= ~ED_SKIP;
    mb();
    R(HC_CMDSTATUS) = CMD_CLF;
    const uint32_t t = now_samples();
    for (;;) {
        flush_cpu_dcache();
        const uint32_t h = g_ed_ctrl.headp;
        if ((h & ~0xFu) == ptr(t3))
            break;
        if ((h & 1) || ms_since(t) > 500) {
            printf("USB: control %02x %02x %04x at address %lu failed (%s, cc %lu %lu %lu)\n", rtype, req, val,
                   (unsigned long)(g_ed_ctrl.ctrl & 0x7F), (h & 1) ? "halted" : "timeout",
                   (unsigned long)TD_CC(t0->ctrl), (unsigned long)TD_CC(t1->ctrl), (unsigned long)TD_CC(t2->ctrl));
            g_ed_ctrl.headp = ptr(t3);
            g_ed_ctrl.ctrl |= ED_SKIP;
            ++g_u.errors;
            return -1;
        }
    }
    g_ed_ctrl.ctrl |= ED_SKIP;
    if (TD_CC(t0->ctrl) || (len && TD_CC(t1->ctrl) && TD_CC(t1->ctrl) != 9) || TD_CC(t2->ctrl)) {
        printf("USB: control %02x %02x: cc %lu %lu %lu\n", rtype, req, (unsigned long)TD_CC(t0->ctrl),
               (unsigned long)TD_CC(t1->ctrl), (unsigned long)TD_CC(t2->ctrl));
        ++g_u.errors;
        return -1;
    }
    if (!len)
        return 0;
    return t1->cbp ? (int)(t1->cbp - ptr(g_cbuf)) : len;
}

static int get_desc(uint8_t type, uint8_t index, uint16_t len) {
    return control(0x80, 6, (uint16_t)((type << 8) | index), type == 3 ? 0x0409 : 0, len);
}

/* string descriptor -> ASCII */
static void get_string(uint8_t index, char* out, int n) {
    out[0] = 0;
    if (!index)
        return;
    const int got = get_desc(3, index, 64);
    const int lim = got < g_cbuf[0] ? got : g_cbuf[0];
    int k = 0;
    for (int i = 2; i + 1 < lim && k < n - 1; i += 2) /* UTF-16LE, ASCII kept */
        out[k++] = (g_cbuf[i + 1] || g_cbuf[i] < 0x20 || g_cbuf[i] > 0x7E) ? '?' : (char)g_cbuf[i];
    out[k] = 0;
}

static inline int bnext(int i) { return i == NBTD ? 0 : i + 1; }

/* Bulk IN of device di: the dummy at the tail becomes a transfer, the free TD after it the new dummy. */
static void bulk_append(int di) {
    struct dev* d = &g_dev[di];
    const int a = d->btail, n = bnext(a);
    struct td* t = &g_btd[di][a];
    memset((void*)&g_btd[di][n], 0, sizeof(struct td));
    t->ctrl = TD_CC_NA | TD_IN | TD_NOINT | TD_ROUND; /* toggle from the ED */
    t->cbp = ptr(g_bbuf[di][a]);
    t->be = ptr(g_bbuf[di][a]) + d->in_mps - 1;
    t->next = ptr(&g_btd[di][n]);
    mb();
    g_ed_bulk[di].tailp = ptr(&g_btd[di][n]);
    d->btail = n;
}

/* ---- device slots -------------------------------------------------------------------------- */
static int alloc_dev(void) {
    for (int i = 1; i < NDEV; ++i) /* slot 0 is the root port's */
        if (!g_dev[i].used)
            return i;
    return -1;
}

static void hub_free(int h);

/* a device gone: its endpoints out of the lists (the controller may be on them until the next
   frame), a hub's devices with it */
static void dev_free(int di) {
    struct dev* d = &g_dev[di];
    if (d->on) {
        g_ed_bulk[di].ctrl |= ED_SKIP;
        for (int o = 0; o < NOUT; ++o)
            if (g_out[o].dev == di) {
                g_ed_out[o].ctrl |= ED_SKIP;
                g_out[o].dev = -1;
            }
        d->on = 0;
        busy_wait(2);
        if (d->twister)
            twister_attach(0);
        if (d->e16)
            e16_attach(0);
    }
    if (d->hub >= 0)
        hub_free(d->hub);
    d->hub = -1;
    d->used = 0;
}

/* One port reset at a time: a device answers at address 0 until it has its own address, two
   there at once collide (no response). The port being reset (-1: none). */
static int g_reset_h = -1, g_reset_p;
static uint32_t g_hub_at; /* the hubs' last look */

/* a hub port's state; leaving the reset frees address 0 for the next one */
static void port_set(int h, int p, int st) {
    if (g_hub[h].port[p].st == HP_RESET && st != HP_RESET && g_reset_h == h && g_reset_p == p)
        g_reset_h = -1;
    g_hub[h].port[p].st = st;
    g_hub[h].port[p].t0 = now_samples();
}

static void hub_free(int h) {
    struct hub* hb = &g_hub[h];
    if (!hb->used)
        return;
    if (g_reset_h == h)
        g_reset_h = -1;
    g_ed_int[h].ctrl |= ED_SKIP;
    busy_wait(2);
    for (int p = 1; p <= hb->nports; ++p)
        if (hb->port[p].dev >= 0)
            dev_free(hb->port[p].dev);
    hb->used = 0;
}

/* the status-change endpoint of hub h: one IN transfer queued (the ED is idle, so its head may move) */
static void int_queue(int h) {
    memset((void*)g_itd[h], 0, sizeof(g_itd[h]));
    g_itd[h][0].ctrl = TD_CC_NA | TD_IN | TD_NOINT | TD_ROUND;
    g_itd[h][0].cbp = ptr(g_ibuf[h]);
    g_itd[h][0].be = ptr(g_ibuf[h]) + g_hub[h].imps - 1;
    g_itd[h][0].next = ptr(&g_itd[h][1]);
    mb();
    g_ed_int[h].tailp = ptr(&g_itd[h][1]);
    g_ed_int[h].headp = ptr(&g_itd[h][0]) | (g_ed_int[h].headp & 2); /* the toggle carries on */
}

static int hub_setup(int di, uint8_t iep, uint16_t imps);

/* Enumerate the device that is at address 0 now (after a port reset) into slot di, at address
   di + 1. 0 ok; -1 failed (g_u.step says where). A hub gets its ports powered (hub_setup). */
static int enumerate(int di, int parent, int port, int lowspeed) {
    struct dev* d = &g_dev[di];
    if (d->used)
        dev_free(di);
    memset(d, 0, sizeof(*d));
    d->used = 1;
    d->hub = -1;
    d->parent = parent;
    d->port = port;
    d->lowspeed = lowspeed;
    d->addr = (uint8_t)(di + 1);
    /* first read at address 0 as Linux does it: 64 bytes on a 64-byte EP0 (a device with 8-byte
       packets ends the stage with a short packet), up to 3 tries */
    g_u.step = "device descriptor at address 0";
    ctrl_target(0, lowspeed ? 8 : 64, lowspeed);
    int got = -1;
    for (int k = 0; k < 3 && got < 8; ++k) {
        if (k)
            busy_wait(100);
        got = get_desc(1, 0, 64);
    }
    if (got < 8)
        return -1;
    d->mps0 = g_cbuf[7] ? g_cbuf[7] : 8;
    g_u.step = "SET_ADDRESS";
    if (control(0x00, 5, d->addr, 0, 0) < 0)
        return -1;
    busy_wait(10);
    g_u.step = "device descriptor";
    ctrl_target(d->addr, d->mps0, lowspeed);
    if (get_desc(1, 0, 18) < 18)
        return -1;
    g_u.step = "configuration descriptor";
    d->devcls = g_cbuf[4];
    d->vid = (uint16_t)(g_cbuf[8] | (g_cbuf[9] << 8));
    d->pid = (uint16_t)(g_cbuf[10] | (g_cbuf[11] << 8));
    const uint8_t iproduct = g_cbuf[15];
    if (get_desc(2, 0, 9) < 9)
        return -1;
    uint16_t total = (uint16_t)(g_cbuf[2] | (g_cbuf[3] << 8));
    if (total > sizeof(g_cbuf))
        total = sizeof(g_cbuf);
    got = get_desc(2, 0, total);
    if (got < 9)
        return -1;
    d->cfg_len = (uint16_t)got;
    d->cfg = g_cbuf[5];
    /* a hub: its interrupt IN endpoint (the port status changes) */
    uint8_t iep = 0;
    uint16_t imps = 1;
    int hub = d->devcls == 9;
    for (int i = 0, inhub = hub; i + 2 <= got && g_cbuf[i] >= 2; i += g_cbuf[i]) {
        const uint8_t* e = &g_cbuf[i];
        if (e[1] == 4 && e[0] >= 9)
            inhub = e[5] == 9, hub |= inhub;
        else if (e[1] == 5 && e[0] >= 7 && inhub && (e[3] & 3) == 3 && (e[2] & 0x80) && !iep) {
            iep = e[2];
            imps = (uint16_t)((e[4] | (e[5] << 8)) & 0x7FF);
        }
    }
    /* else the MIDIStreaming interface (audio class 1, subclass 3), or any interface with a
       bulk IN endpoint (vendor-specific MIDI interfaces use the same 4-byte packets) */
    uint8_t in_ep = 0, out_ep = 0, alt = 0;
    uint16_t in_mps = 64, out_mps = 64;
    for (int pass = 0; pass < 2 && !in_ep && !hub; ++pass) {
        int match = 0;
        for (int i = 0; i + 2 <= got && g_cbuf[i] >= 2 && !(in_ep && !match); i += g_cbuf[i]) {
            const uint8_t* e = &g_cbuf[i];
            if (e[1] == 4 && e[0] >= 9) { /* interface */
                if (in_ep)
                    break;           /* the matching interface ended */
                match = pass == 1 || (e[5] == 1 && e[6] == 3);
                out_ep = 0;
                d->iface = e[2];
                alt = e[3];
                d->cls = e[5];
            } else if (e[1] == 5 && e[0] >= 7 && match && (e[3] & 3) == 2) { /* bulk endpoint */
                if (e[2] & 0x80) {
                    if (!in_ep) {
                        in_ep = e[2];
                        in_mps = (uint16_t)((e[4] | (e[5] << 8)) & 0x7FF);
                    }
                } else if (!out_ep) {
                    out_ep = e[2];
                    out_mps = (uint16_t)((e[4] | (e[5] << 8)) & 0x7FF);
                }
            }
        }
    }
    get_string(iproduct, d->product, sizeof(d->product));
    g_u.step = "SET_CONFIGURATION";
    if (control(0x00, 9, d->cfg, 0, 0) < 0) /* SET_CONFIGURATION */
        return -1;
    if (hub)
        return hub_setup(di, iep, imps);
    if (alt && control(0x01, 11, alt, d->iface, 0) < 0) /* SET_INTERFACE */
        return -1;
    if (!in_ep) {
        printf("USB: %04x:%04x %s has no bulk IN endpoint (not a MIDI device?)\n", d->vid, d->pid, d->product);
        return -1;
    }
    d->in_ep = in_ep;
    d->out_ep = out_ep;
    d->in_mps = in_mps > 64 || !in_mps ? 64 : in_mps;
    struct ed* ed = &g_ed_bulk[di];
    ed->ctrl = ED_SKIP | (lowspeed ? ED_LOWSPEED : 0) | ((uint32_t)d->in_mps << 16) | ((uint32_t)(in_ep & 0xF) << 7) |
               (uint32_t)d->addr;
    memset((void*)g_btd[di], 0, sizeof(g_btd[di]));
    ed->headp = ptr(&g_btd[di][0]); /* toggle carry 0 (DATA0) */
    ed->tailp = ptr(&g_btd[di][0]);
    d->bhead = d->btail = 0;
    for (int i = 0; i < NBTD; ++i)
        bulk_append(di);
    d->on = 1;
    d->twister = d->vid == TWISTER_VID && d->pid == TWISTER_PID;
    d->e16 = d->vid == E16_VID && d->pid == E16_PID;
    const int o = d->twister ? OUT_TWISTER : d->e16 ? OUT_E16 : -1;
    if (o >= 0 && out_ep) { /* MIDI out to it: an empty ring, the queue cleared */
        struct ed* oe = &g_ed_out[o];
        oe->ctrl = ED_SKIP;
        busy_wait(2);
        g_out[o].mps = out_mps >= 4 && out_mps <= 64 ? out_mps : 64;
        oe->ctrl = ED_SKIP | (lowspeed ? ED_LOWSPEED : 0) | ((uint32_t)g_out[o].mps << 16) |
                   ((uint32_t)(out_ep & 0xF) << 7) | (uint32_t)d->addr;
        memset((void*)g_otd[o], 0, sizeof(g_otd[o]));
        oe->headp = ptr(&g_otd[o][0]);
        oe->tailp = ptr(&g_otd[o][0]);
        g_out[o].head = g_out[o].tail = 0;
        g_oq_r[o] = g_oq_w[o] = 0;
        g_out[o].dev = di;
        mb();
        oe->ctrl &= ~ED_SKIP;
    }
    if (d->e16)
        g_e16rx.n = 0, g_e16rx.bad = 0;
    mb();
    ed->ctrl &= ~ED_SKIP;
    R(HC_CMDSTATUS) = CMD_BLF;
    if (parent >= 0)
        printf("USB: hub %d port %d: ", parent, port);
    else
        printf("USB: ");
    printf("%04x:%04x \"%s\", MIDI in on EP%u (%s interface %u, %u-byte packets)%s\n", d->vid, d->pid, d->product,
           in_ep & 0xF, d->cls == 1 ? "MIDIStreaming" : "vendor", d->iface, d->in_mps,
           o >= 0 && out_ep ? ", its own port, MIDI out" : o >= 0 ? ", its own port, NO MIDI out" : "");
    if (d->twister)
        twister_attach(1);
    if (d->e16)
        e16_attach(1);
    return 0;
}

/* ---- hubs -------------------------------------------------------------------------------------- */
static int hub_req(int h, uint8_t rtype, uint8_t req, uint16_t val, uint16_t idx, uint16_t len) {
    const struct dev* d = &g_dev[g_hub[h].dev];
    ctrl_target(d->addr, d->mps0, d->lowspeed);
    return control(rtype, req, val, idx, len);
}

/* device di, a hub just configured: power its ports, poll its status-change endpoint */
static int hub_setup(int di, uint8_t iep, uint16_t imps) {
    struct dev* d = &g_dev[di];
    int h = -1;
    for (int k = 0; k < NHUB && h < 0; ++k)
        if (!g_hub[k].used)
            h = k;
    g_u.step = "hub descriptor";
    if (h < 0) {
        printf("USB: %04x:%04x %s: more than %d hubs\n", d->vid, d->pid, d->product, NHUB);
        return -1;
    }
    if (!iep || control(0xA0, 6, 0x2900, 0, 16) < 7) /* GET_DESCRIPTOR (hub) */
        return -1;
    struct hub* hb = &g_hub[h];
    memset(hb, 0, sizeof(*hb));
    hb->dev = di;
    hb->ports_all = g_cbuf[2];
    hb->nports = g_cbuf[2] < NPORT ? g_cbuf[2] : NPORT;
    const int pwr_ms = g_cbuf[5] * 2;
    for (int p = 0; p <= NPORT; ++p)
        hb->port[p].dev = -1;
    g_u.step = "hub port power";
    for (int p = 1; p <= hb->nports; ++p)
        if (control(0x23, 3, HUB_PORT_POWER, (uint16_t)p, 0) < 0) /* SET_FEATURE PORT_POWER */
            return -1;
    busy_wait((unsigned)(pwr_ms > 20 ? pwr_ms : 20) + 10);
    hb->imps = imps && imps <= sizeof(g_ibuf[h]) ? imps : 1;
    g_ed_int[h].ctrl = ED_SKIP | (d->lowspeed ? ED_LOWSPEED : 0) | ((uint32_t)hb->imps << 16) |
                       ((uint32_t)(iep & 0xF) << 7) | d->addr;
    g_ed_int[h].headp = 0;
    int_queue(h);
    mb();
    g_ed_int[h].ctrl &= ~ED_SKIP;
    hb->used = 1;
    d->hub = h;
    for (int p = 1; p <= hb->nports; ++p) /* devices plugged in before: read the ports now */
        hb->port[p].tchk = now_samples() - 48 * 1000;
    if (d->parent >= 0)
        printf("USB: hub %d port %d: ", d->parent, d->port);
    else
        printf("USB: ");
    printf("hub %d: %04x:%04x \"%s\", %d ports\n", h, d->vid, d->pid, d->product, hb->ports_all);
    return 0;
}

/* port p of hub h: its status and changes (the changes cleared); -1 failed */
static int port_status(int h, int p, uint32_t* st) {
    if (hub_req(h, 0xA3, 0, 0, (uint16_t)p, 4) < 4) /* GET_STATUS (port) */
        return -1;
    const uint32_t s = (uint32_t)(g_cbuf[0] | (g_cbuf[1] << 8)), ch = (uint32_t)(g_cbuf[2] | (g_cbuf[3] << 8));
    for (int f = 0; f < 5; ++f) /* C_CONNECTION, C_ENABLE, C_SUSPEND, C_OVER_CURRENT, C_RESET */
        if ((ch >> f) & 1)
            hub_req(h, 0x23, 1, (uint16_t)(HUB_C_CONNECTION + f), (uint16_t)p, 0); /* CLEAR_FEATURE */
    *st = s | ch << 16;
    return 0;
}

static void port_empty(int h, int p) {
    struct hub* hb = &g_hub[h];
    const int di = hb->port[p].dev;
    if (di >= 0) {
        const struct dev* d = &g_dev[di];
        printf("USB: hub %d port %d: %s unplugged\n", h, p, d->product[0] ? d->product : "the device");
        dev_free(di);
        hb->port[p].dev = -1;
    }
    port_set(h, p, HP_EMPTY);
}

/* port p of hub h read and acted on: a device in, out, its reset done */
static void port_check(int h, int p) {
    struct hub* hb = &g_hub[h];
    uint32_t s;
    hb->port[p].tchk = now_samples();
    if (port_status(h, p, &s) < 0)
        return;
    ++hb->reads;
    if (!(s & HP_CONNECTION)) {
        if (hb->port[p].st != HP_EMPTY)
            port_empty(h, p);
        return;
    }
    if ((s >> 16) & HP_CONNECTION && hb->port[p].st != HP_EMPTY && hb->port[p].st != HP_DEBOUNCE) /* replugged */
        port_empty(h, p);
    if (hb->port[p].st == HP_EMPTY) {
        port_set(h, p, HP_DEBOUNCE);
    } else if (hb->port[p].st == HP_RESET && !(s & HP_RESETTING) && (s & HP_ENABLE)) { /* reset done */
        busy_wait(10);
        const int di = alloc_dev();
        if (di < 0)
            printf("USB: hub %d port %d: more than %d devices\n", h, p, NDEV);
        else if (enumerate(di, h, p, (s & HP_LOW_SPEED) != 0) == 0) {
            hb->port[p].dev = di;
            port_set(h, p, HP_RUN);
            return;
        } else {
            printf("USB: hub %d port %d: enumeration failed at the %s\n", h, p, g_u.step);
            dev_free(di);
        }
        hub_req(h, 0x23, 1, 1, (uint16_t)p, 0); /* CLEAR_FEATURE PORT_ENABLE: off address 0 */
        port_set(h, p, HP_FAIL);
    }
}

/* hub h's part of usbh_poll() (the data cache invalidated): its status changes, its ports' timers */
static void hub_poll(int h) {
    struct hub* hb = &g_hub[h];
    const uint32_t hd = g_ed_int[h].headp;
    if ((hd & ~0xFu) == ptr(&g_itd[h][1]) || (hd & 1)) { /* the status-change transfer retired */
        const uint32_t cc = TD_CC(g_itd[h][0].ctrl);
        uint32_t bits = 0;
        if (cc == 0 || cc == 9) {
            const int n = g_itd[h][0].cbp ? (int)(g_itd[h][0].cbp - ptr(g_ibuf[h])) : hb->imps;
            for (int i = 0; i < n && i < 4; ++i)
                bits |= (uint32_t)g_ibuf[h][i] << (8 * i);
        } else
            ++hb->int_errors;
        g_ed_int[h].headp &= ~1u; /* a halt cleared: try again */
        int_queue(h);
        for (int p = 1; p <= hb->nports && hb->used; ++p)
            if ((bits >> p) & 1)
                port_check(h, p);
    }
    for (int p = 1; p <= hb->nports && hb->used; ++p) {
        const uint32_t ms = ms_since(hb->port[p].t0);
        switch (hb->port[p].st) {
        case HP_DEBOUNCE:
            if (ms >= 100 && g_reset_h < 0) { /* address 0 free */
                g_reset_h = h, g_reset_p = p;
                hub_req(h, 0x23, 3, HUB_PORT_RESET, (uint16_t)p, 0); /* SET_FEATURE PORT_RESET */
                hb->port[p].st = HP_RESET;
                hb->port[p].t0 = now_samples();
            }
            break;
        case HP_RESET: /* its end is read directly as well: some hubs report it late */
            if (ms_since(hb->port[p].tchk) >= 20)
                port_check(h, p);
            if (hb->port[p].st == HP_RESET && ms > 1000) {
                printf("USB: hub %d port %d: the port reset did not finish\n", h, p);
                hub_req(h, 0x23, 1, 1, (uint16_t)p, 0); /* CLEAR_FEATURE PORT_ENABLE */
                port_set(h, p, HP_FAIL);
            }
            break;
        case HP_FAIL:
            if (ms > 3000) { /* try again, if something is still there */
                port_set(h, p, HP_EMPTY);
                port_check(h, p);
            }
            break;
        case HP_EMPTY: /* a slow look as well (a change the endpoint didn't report) */
            if (ms_since(hb->port[p].tchk) >= 5000)
                port_check(h, p);
            break;
        default:
            break;
        }
    }
}

/* A SysEx packet from the E16 (CIN 4: three bytes on; 5, 6, 7: the end with 1, 2, 3 bytes): the
   whole message, F0 .. F7, to fw/e16.c */
static void e16_rx(const uint8_t* p, int cin) {
    const int k = cin == 0x4 ? 3 : cin - 0x4;
    for (int i = 1; i <= k; ++i) {
        const uint8_t b = p[i];
        if (b == 0xF0)
            g_e16rx.n = 0, g_e16rx.bad = 0;
        else if (!g_e16rx.n) /* not inside one: a single-byte common message (CIN 5), or a piece lost */
            continue;
        if (g_e16rx.n < E16_SXMAX)
            g_e16rx.b[g_e16rx.n++] = b;
        else
            g_e16rx.bad = 1;
        if (b == 0xF7) {
            if (g_e16rx.bad)
                ++g_e16rx.lost;
            else
                ++g_e16rx.whole, e16_sysex(g_e16rx.b, g_e16rx.n);
            g_e16rx.n = 0;
        }
    }
}

/* One USB-MIDI event packet [cable << 4 | CIN, MIDI bytes] from device di that arrived at t.
   The CH345 (1a86:752d) sends a running-status message without its status byte (09 00 01 00
   after 09 94 00 00) and puts a clock that came inside it in a data slot (09 10 f8 00): the
   status comes back from the last one seen, the clock is taken out. */
static void event(int di, const uint8_t* p, uint32_t t) {
    struct dev* d = &g_dev[di];
    const uint8_t cin = p[0] & 0xF;
    if (g_midi_monitor >= 2 && (g_midi_monitor >= 3 || p[1] != 0xF8))
        printf("[usb %6lu.%lu ms  %02x %02x %02x %02x  dev %d]\n", (unsigned long)(t / 48),
               (unsigned long)(t % 48 * 10 / 48), p[0], p[1], p[2], p[3], di);
    uint8_t st = p[1], d1 = p[2], d2 = p[3];
    if (d->e16 && cin >= 0x4 && cin <= 0x7) { /* its SysEx: 3 bytes a packet, the end 1..3 */
        e16_rx(p, cin);
        return;
    }
    if (st >= 0xF8) { /* realtime, whatever the CIN */
        d1 = d2 = 0;
    } else if (cin >= 0x8 && cin <= 0xE) {
        if (st < 0x80) { /* running status */
            if (!d->running)
                return;
            uint8_t b[3];
            int k = 0;
            for (int i = 1; i < 4; ++i) {
                if (p[i] >= 0xF8) {
                    ++d->msgs;
                    if (!d->twister && !d->e16)
                        mapping_midi_at(p[i], 0, 0, t);
                } else if (p[i] >= 0x80)
                    return;
                else
                    b[k++] = p[i];
            }
            st = d->running;
            d1 = b[0];
            d2 = (k > 1 && (st & 0xE0) != 0xC0) ? b[1] : 0; /* program change / channel pressure: one byte */
        } else
            d->running = st;
        if (cin == 0xC || cin == 0xD)
            d2 = 0;
    } else { /* sysex, system common: they end running status */
        d->running = 0;
        return;
    }
    ++d->msgs;
    if (d->twister) { /* its own port, never the MIDI map */
        twister_midi(st, d1, d2);
        return;
    }
    if (d->e16) { /* its own port too (its clock and others ignored) */
        if (st < 0xF0)
            e16_midi(st, d1, d2);
        return;
    }
    if (g_midi_monitor == 1 && st != 0xF8)
        printf("[midi %02x %3u %3u  ch %u]\n", st, d1, d2, (st & 0xF) + 1); /* host/midimap_web.py reads it */
    mapping_midi_at(st, d1, d2, t);
}

/* ---- MIDI out (the Twister, the E16) ---------------------------------------------------------- */
static inline int oq_room(int o) { return NOQ - (int)(g_oq_w[o] - g_oq_r[o]); }
static inline void oq_put(int o, uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
    uint8_t* q = g_oq[o][g_oq_w[o] & (NOQ - 1)];
    q[0] = a, q[1] = b, q[2] = c, q[3] = d;
    ++g_oq_w[o];
}

int usbh_twister_send(uint8_t st, uint8_t d1, uint8_t d2) {
    if (g_out[OUT_TWISTER].dev < 0)
        return 0;
    if (oq_room(OUT_TWISTER) < 1) {
        ++g_out[OUT_TWISTER].drops;
        return 0;
    }
    const uint8_t cin = (st & 0xF0) >> 4; /* channel messages: CIN = the status's high nibble */
    oq_put(OUT_TWISTER, cin, st, d1, (cin == 0xC || cin == 0xD) ? 0 : d2);
    return 1;
}
int usbh_twister_ok(void) { return g_out[OUT_TWISTER].dev >= 0; }

/* a whole SysEx (F0 .. F7) to the E16, all of it queued or none: CIN 4 for three bytes on, the end
   with CIN 5, 6, 7 for its last 1, 2, 3 bytes */
int usbh_e16_sysex(const uint8_t* m, int n) {
    const int o = OUT_E16;
    if (g_out[o].dev < 0 || n < 2)
        return 0;
    if (oq_room(o) < (n + 2) / 3) {
        ++g_out[o].drops;
        return 0;
    }
    int i = 0;
    for (; n - i > 3; i += 3)
        oq_put(o, 0x4, m[i], m[i + 1], m[i + 2]);
    const int k = n - i;
    oq_put(o, (uint8_t)(0x4 + k), m[i], k > 1 ? m[i + 1] : 0, k > 2 ? m[i + 2] : 0);
    return 1;
}
int usbh_e16_room(void) { return g_out[OUT_E16].dev < 0 ? 0 : oq_room(OUT_E16) * 3; }
int usbh_e16_ok(void) { return g_out[OUT_E16].dev >= 0; }

int usbh_devices(void) {
    int n = 0;
    if (g_u.state == ST_RUN)
        for (int i = 0; i < NDEV; ++i)
            n += g_dev[i].used != 0;
    return n;
}

static inline int onext(int i) { return i == NOTD ? 0 : i + 1; }

/* port o: finished OUT transfers retired (one that failed dropped), waiting packets into free ones */
static void out_service(int o) {
    struct ed* oe = &g_ed_out[o];
    struct td* ring = g_otd[o];
    const uint32_t h = oe->headp, hp = h & ~0xFu;
    while (g_out[o].head != g_out[o].tail) {
        const struct td* td = &ring[g_out[o].head];
        if (ptr(td) == hp) {
            if (!(h & 1))
                break; /* the controller is on it */
            ++g_out[o].errors; /* halted on it: drop it, go on with the next one */
            g_out[o].head = onext(g_out[o].head);
            oe->headp = ptr(&ring[g_out[o].head]) | (h & 2);
            break;
        }
        g_out[o].head = onext(g_out[o].head);
    }
    int queued = 0;
    const int maxp = g_out[o].mps / 4 < 16 ? g_out[o].mps / 4 : 16;
    while (onext(g_out[o].tail) != g_out[o].head && g_oq_r[o] != g_oq_w[o]) {
        const int a = g_out[o].tail, n = onext(a);
        uint8_t* b = g_obuf[o][a];
        int k = 0;
        for (; k < maxp && g_oq_r[o] != g_oq_w[o]; ++k, ++g_oq_r[o])
            memcpy(b + 4 * k, g_oq[o][g_oq_r[o] & (NOQ - 1)], 4);
        memset((void*)&ring[n], 0, sizeof(struct td));
        struct td* td = &ring[a];
        td->ctrl = TD_CC_NA | TD_OUT | TD_NOINT | TD_ROUND; /* toggle from the ED */
        td->cbp = ptr(b);
        td->be = ptr(b) + 4 * (uint32_t)k - 1;
        td->next = ptr(&ring[n]);
        mb();
        oe->tailp = ptr(&ring[n]);
        g_out[o].tail = n;
        g_out[o].packets += (uint32_t)k;
        queued = 1;
    }
    if (queued)
        R(HC_CMDSTATUS) = CMD_BLF;
}

void usbh_service(void) {
    if (g_u.state != ST_RUN)
        return;
    R(HC_INTSTATUS) = 2u; /* WritebackDoneHead: let the controller report again */
    flush_cpu_dcache();
    const uint32_t t = now_samples();
    for (int di = 0; di < NDEV; ++di) {
        struct dev* d = &g_dev[di];
        if (!d->on)
            continue;
        const uint32_t h = g_ed_bulk[di].headp, hp = h & ~0xFu;
        int done = 0;
        for (;;) {
            const int a = d->bhead;
            if (a == d->btail)
                break;
            const struct td* td = &g_btd[di][a];
            const uint32_t cc = TD_CC(td->ctrl);
            /* retired: the controller moved past it, or it halted the endpoint on it */
            if (ptr(td) == hp && !((h & 1) && cc != 15))
                break;
            if (cc == 0 || cc == 9) {
                ++d->packets;
                const int n = td->cbp ? (int)(td->cbp - ptr(g_bbuf[di][a])) : d->in_mps;
                for (int i = 0; i + 4 <= n; i += 4) {
                    const uint8_t* e = &g_bbuf[di][a][i];
                    if (!(e[0] | e[1] | e[2] | e[3]))
                        continue; /* padding */
                    if (g_ev_w - g_ev_r >= 256) {
                        ++g_u.ev_drops;
                        continue;
                    }
                    g_ev[g_ev_w & 255].t = t;
                    g_ev[g_ev_w & 255].dev = (uint8_t)di;
                    memcpy(g_ev[g_ev_w & 255].b, e, 4);
                    ++g_ev_w;
                }
            } else {
                ++d->errors;
                ++d->cc_count[cc & 15];
            }
            d->bhead = bnext(a);
            bulk_append(di);
            ++done;
        }
        if (h & 1) /* halted on an error: go on after the failed transfer, keep the toggle */
            g_ed_bulk[di].headp = ptr(&g_btd[di][d->bhead]) | (h & 2);
        if (done > (int)d->ring_max)
            d->ring_max = (uint32_t)done;
    }
    for (int o = 0; o < NOUT; ++o)
        if (g_out[o].dev >= 0)
            out_service(o);
    R(HC_CMDSTATUS) = CMD_BLF; /* keep the bulk list going */
}

void usbh_init(void) {
    memset(&g_u, 0, sizeof(g_u));
    memset(g_dev, 0, sizeof(g_dev));
    memset(g_hub, 0, sizeof(g_hub));
    for (int i = 0; i < NDEV; ++i)
        g_dev[i].hub = -1;
    usbh_set_pull(0);
    R(HC_CMDSTATUS) = CMD_HCR;
    for (int i = 0; i < 100 && (R(HC_CMDSTATUS) & CMD_HCR); ++i)
        busy_wait(1);
    if ((R(HC_REVISION) & 0xFF) != 0x10) {
        printf("USB: no OHCI controller (revision %08lx)\n", (unsigned long)R(HC_REVISION));
        g_u.state = ST_OFF;
        return;
    }
    memset(g_hcca, 0, sizeof(g_hcca));
    memset((void*)&g_ed_ctrl, 0, sizeof(g_ed_ctrl));
    memset((void*)g_ed_bulk, 0, sizeof(g_ed_bulk));
    memset((void*)g_ed_int, 0, sizeof(g_ed_int));
    g_ed_ctrl.ctrl = ED_SKIP;
    memset((void*)g_ed_out, 0, sizeof(g_ed_out));
    for (int o = 0; o < NOUT; ++o) {
        g_ed_out[o].ctrl = ED_SKIP;
        g_ed_out[o].next = o + 1 < NOUT ? ptr(&g_ed_out[o + 1]) : 0;
        g_out[o].dev = -1;
    }
    for (int i = 0; i < NDEV; ++i) {
        g_ed_bulk[i].ctrl = ED_SKIP;
        g_ed_bulk[i].next = i + 1 < NDEV ? ptr(&g_ed_bulk[i + 1]) : ptr(&g_ed_out[0]);
    }
    for (int i = 0; i < NHUB; ++i) {
        g_ed_int[i].ctrl = ED_SKIP;
        g_ed_int[i].next = i + 1 < NHUB ? ptr(&g_ed_int[i + 1]) : 0;
    }
    for (int i = 0; i < 32; ++i) /* the periodic list: the hubs' endpoints, every frame */
        ((volatile uint32_t*)g_hcca)[i] = ptr(&g_ed_int[0]);
    mb();
    R(HC_HCCA) = ptr(g_hcca);
    R(HC_CTRL_HEAD) = ptr(&g_ed_ctrl);
    R(HC_BULK_HEAD) = ptr(&g_ed_bulk[0]);
    R(HC_INTDISABLE) = 0xC000007Fu;
    R(HC_INTSTATUS) = 0x7Fu;
    const uint32_t fi = 11999;
    R(HC_FMINTERVAL) = ((((6 * (fi - 210)) / 7) & 0x7FFF) << 16) | fi;
    R(HC_PERIODICSTART) = fi * 9 / 10;
    R(HC_LSTHRESHOLD) = 0x628;
    R(HC_CONTROL) = CTL_OPER | CTL_CBSR_4 | CTL_PLE | CTL_CLE | CTL_BLE;
    R(HC_RHDESCA) = R(HC_RHDESCA) | (1u << 9); /* no power switching */
    R(HC_RHSTATUS) = 1u << 16;                 /* global power on */
    R(HC_RHPORT1) = PS_PPS;
    g_u.state = ST_IDLE;
    g_u.t0 = now_samples();
}

void usbh_poll(void) {
    if (g_u.state == ST_OFF)
        return;
    const uint32_t ps = R(HC_RHPORT1);
    if (g_u.state != ST_IDLE && !(ps & PS_CCS)) { /* unplugged */
        if (g_u.state == ST_DEBOUNCE)
            ++g_u.bounces; /* connected for less than the debounce time */
        else
            printf("USB: %s unplugged\n", g_dev[0].hub >= 0 ? "hub" : "device");
        if (g_dev[0].used)
            dev_free(0);
        R(HC_RHPORT1) = PS_CSC | PS_PESC | PS_PRSC;
        g_u.state = ST_IDLE;
        return;
    }
    switch (g_u.state) {
    case ST_IDLE:
        if (ps & PS_CCS) {
            R(HC_RHPORT1) = PS_CSC;
            g_u.state = ST_DEBOUNCE;
            g_u.t0 = now_samples();
            ++g_u.attaches;
        }
        break;
    case ST_DEBOUNCE:
        if (ms_since(g_u.t0) >= 100) {
            R(HC_RHPORT1) = PS_PRS;
            g_u.state = ST_RESET;
            g_u.t0 = now_samples();
            g_u.resets = 1;
        }
        break;
    case ST_RESET:
        if (ps & PS_PRSC) {
            R(HC_RHPORT1) = PS_PRSC;
            if (ms_since(g_u.t0) < 50) { /* at least the root-port 50 ms (high-speed devices finish their
                                            chirp in it): repeat a shorter controller reset, as Linux does */
                R(HC_RHPORT1) = PS_PRS;
                ++g_u.resets;
                break;
            }
            R(HC_RHPORT1) = PS_CSC | PS_PESC;
            g_u.lowspeed = (ps & PS_LSDA) != 0;
            busy_wait(10);
            g_ev_r = g_ev_w = 0;
            g_reset_h = -1;
            if (enumerate(0, -1, 0, g_u.lowspeed) == 0)
                g_u.state = ST_RUN;
            else {
                printf("USB: enumeration failed at the %s (reset %d x)\n", g_u.step, g_u.resets);
                dev_free(0);
                g_u.state = ST_FAIL;
                g_u.t0 = now_samples();
            }
        } else if (ms_since(g_u.t0) > 500) {
            printf("USB: port reset did not finish (port status %08lx)\n", (unsigned long)ps);
            g_u.state = ST_FAIL;
            g_u.t0 = now_samples();
        }
        break;
    case ST_FAIL:
        if (ms_since(g_u.t0) > 3000) { /* try again */
            R(HC_RHPORT1) = PS_PRS;
            g_u.state = ST_RESET;
            g_u.t0 = now_samples();
            g_u.resets = 1;
        }
        break;
    case ST_RUN:
        if (g_dev[0].hub >= 0 && now_samples() - g_hub_at >= 4 * 48) { /* the hubs every 4 ms */
            g_hub_at = now_samples();
            flush_cpu_dcache();
            for (int h = 0; h < NHUB; ++h)
                if (g_hub[h].used)
                    hub_poll(h);
        }
        usbh_service();
        while (g_ev_r != g_ev_w) {
            const uint32_t i = g_ev_r++ & 255;
            event(g_ev[i].dev, g_ev[i].b, g_ev[i].t);
        }
        break;
    default:
        break;
    }
}

static const char* const g_cc_name[16] = {"ok", "CRC", "bit stuffing", "toggle mismatch", "stall",
    "no response", "PID check", "unexpected PID", "data overrun", "data underrun", "?", "?",
    "buffer overrun", "buffer underrun", "not accessed", "not accessed"};

static void indent(int n) { /* the firmware's printf has no %*s */
    while (n-- > 0)
        putchar(' ');
}

/* device di and, a hub, what is on its ports (indented by depth) */
static void dev_status(int di, int depth) {
    const struct dev* d = &g_dev[di];
    const int ind = 5 + 2 * depth;
    if (d->hub >= 0) {
        const struct hub* hb = &g_hub[d->hub];
        indent(ind);
        printf("hub %d: %04x:%04x \"%s\" address %u, %d ports, %lu port reads, %lu status-change errors\n", d->hub, d->vid, d->pid, d->product, d->addr, hb->ports_all, (unsigned long)hb->reads,
               (unsigned long)hb->int_errors);
        for (int p = 1; p <= hb->nports; ++p) {
            indent(ind + 2);
            if (hb->port[p].dev >= 0) {
                printf("port %d:\n", p);
                dev_status(hb->port[p].dev, depth + 2);
            } else
                printf("port %d: %s\n", p, g_hp_name[hb->port[p].st]);
        }
        return;
    }
    indent(ind);
    printf("%04x:%04x \"%s\" address %u EP%u  packets %lu  midi messages %lu  errors %lu"
           "  (most transfers finished at once %lu of %d)\n",
           d->vid, d->pid, d->product, d->addr, d->in_ep & 0xF, (unsigned long)d->packets,
           (unsigned long)d->msgs, (unsigned long)d->errors, (unsigned long)d->ring_max, NBTD);
    for (int c = 1; c < 16; ++c)
        if (d->cc_count[c]) {
            indent(ind + 2);
            printf("%lu x %s\n", (unsigned long)d->cc_count[c], g_cc_name[c]);
        }
    const int o = d->twister ? OUT_TWISTER : d->e16 ? OUT_E16 : -1;
    if (o >= 0) {
        indent(ind + 2);
        printf("its own port (%s); MIDI out: %lu packets, %lu failed transfers, %lu dropped (queue full)\n",
               d->twister ? "twister" : "e16", (unsigned long)g_out[o].packets, (unsigned long)g_out[o].errors,
               (unsigned long)g_out[o].drops);
    }
    if (d->e16) {
        indent(ind + 2);
        printf("SysEx in: %lu whole, %lu too long\n", (unsigned long)g_e16rx.whole, (unsigned long)g_e16rx.lost);
    }
}

void usbh_status(void) {
    const uint32_t ps = g_u.state == ST_OFF ? 0 : R(HC_RHPORT1);
    printf("usb: %s  port %08lx (%s%s)", g_st_name[g_u.state], (unsigned long)ps, (ps & PS_CCS) ? "connected" : "empty",
           (ps & PS_CCS) ? ((ps & PS_LSDA) ? ", low speed" : ", full speed") : "");
    if (g_u.state == ST_FAIL && g_u.step)
        printf("  at the %s", g_u.step);
    printf("\n     attaches %lu (bounced %lu)  control errors %lu  events dropped %lu\n", (unsigned long)g_u.attaches,
           (unsigned long)g_u.bounces, (unsigned long)g_u.errors, (unsigned long)g_u.ev_drops);
    if (g_u.state == ST_RUN && g_dev[0].used)
        dev_status(0, 0);
}

/* Debug: controller and bulk-IN descriptor state */
void usbh_debug(void) {
    if (g_u.state == ST_OFF)
        return;
    flush_cpu_dcache();
    printf("HcControl %08lx CmdStatus %08lx IntStatus %08lx FmNumber %lu BulkHead %08lx BulkCur %08lx\n",
           (unsigned long)R(HC_CONTROL), (unsigned long)R(HC_CMDSTATUS), (unsigned long)R(HC_INTSTATUS),
           (unsigned long)(R(HC_FMNUMBER) & 0xFFFF), (unsigned long)R(HC_BULK_HEAD), (unsigned long)R(HC_BULK_CUR));
    for (int h = 0; h < NHUB; ++h)
        if (g_hub[h].used)
            printf("hub %d status-change ED %08lx: ctrl %08lx tail %08lx head %08lx  TD ctrl %08lx\n", h,
                   (unsigned long)ptr(&g_ed_int[h]), (unsigned long)g_ed_int[h].ctrl, (unsigned long)g_ed_int[h].tailp,
                   (unsigned long)g_ed_int[h].headp, (unsigned long)g_itd[h][0].ctrl);
    for (int di = 0; di < NDEV; ++di) {
        if (!g_dev[di].on)
            continue;
        const struct ed* e = &g_ed_bulk[di];
        printf("device %d bulk ED %08lx: ctrl %08lx tail %08lx head %08lx next %08lx\n", di, (unsigned long)ptr(e),
               (unsigned long)e->ctrl, (unsigned long)e->tailp, (unsigned long)e->headp, (unsigned long)e->next);
        for (int i = 0; i <= NBTD; ++i)
            printf("  TD%d %08lx: ctrl %08lx cbp %08lx next %08lx be %08lx%s\n", i, (unsigned long)ptr(&g_btd[di][i]),
                   (unsigned long)g_btd[di][i].ctrl, (unsigned long)g_btd[di][i].cbp, (unsigned long)g_btd[di][i].next,
                   (unsigned long)g_btd[di][i].be,
                   i == g_dev[di].bhead ? "  (oldest)" : i == g_dev[di].btail ? "  (dummy)" : "");
    }
}

/* Debug: sample the port's connect bit for ms milliseconds, print how long each connection
   and each gap lasted (engine sample clock, 20.8 us). */
void usbh_watch(int ms) {
    if (g_u.state == ST_OFF)
        return;
    const uint32_t t0 = now_samples();
    uint32_t last = t0, n = 0;
    int cur = (R(HC_RHPORT1) & PS_CCS) != 0;
    printf("connect bit %d at start\n", cur);
    while (now_samples() - t0 < (uint32_t)ms * 48 && n < 40) {
        const int c = (R(HC_RHPORT1) & PS_CCS) != 0;
        if (c != cur) {
            const uint32_t t = now_samples();
            printf("  %s after %lu us\n", c ? "connect   " : "disconnect", (unsigned long)((t - last) * 125 / 6));
            R(HC_RHPORT1) = PS_CSC;
            last = t;
            cur = c;
            ++n;
        }
    }
}

/* every MIDI device's descriptors */
void usbh_descriptors(void) {
    int any = 0;
    for (int di = 0; di < NDEV && g_u.state == ST_RUN; ++di) {
        const struct dev* d = &g_dev[di];
        if (!d->on)
            continue;
        any = 1;
        printf("device %d: %04x:%04x \"%s\"\n", di, d->vid, d->pid, d->product);
        ctrl_target(d->addr, d->mps0, d->lowspeed);
        const int got = get_desc(2, 0, d->cfg_len);
        for (int i = 0; i + 2 <= got && g_cbuf[i] >= 2; i += g_cbuf[i]) {
            printf("  len %2u type %02x:", g_cbuf[i], g_cbuf[i + 1]);
            for (int k = 2; k < g_cbuf[i] && i + k < got; ++k)
                printf(" %02x", g_cbuf[i + k]);
            printf("\n");
        }
    }
    if (!any)
        printf("usb: no device enumerated\n");
}

#else
void usbh_init(void) {}
int usbh_devices(void) { return 0; }
void usbh_poll(void) {}
void usbh_service(void) {}
void usbh_status(void) { printf("usb: no USB host in this gateware\n"); }
void usbh_descriptors(void) {}
void usbh_set_pull(int mode) { (void)mode; }
void usbh_watch(int ms) { (void)ms; }
void usbh_debug(void) {}
int usbh_e16_sysex(const uint8_t* m, int n) { (void)m, (void)n; return 0; }
int usbh_e16_room(void) { return 0; }
int usbh_e16_ok(void) { return 0; }
#endif
