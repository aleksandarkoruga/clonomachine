/* The wavetable synth on the board, see synth.h. */
#include "synth.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <generated/csr.h>
#include <generated/mem.h>
#include <system.h>

#include "../include/sampler_events.h"
#include "e16.h"
#include "engine.h"
#include "esplink.h"
#include "leds.h"
#include "midimap.h"
#include "samples.h"
#include "scales.h"
#include "slot.h"
#include "synth_ctl.h"
#include "synth_preset.h"
#include "synth_wt.h"
#include "sysroute.h"

#ifdef CSR_SAMPLER_SYNTH_CMD_DATA_ADDR

#include "fatfs/ff.h"

static struct sy_state g_sy;
static int g_on;
static int iparam(int p) { return (sy_natural_q16(&g_sy, p) + 32768) >> 16; } /* an integer parameter */
static uint32_t g_tick_at;
#define WT_BASE ((uint32_t)((MAIN_RAM_SIZE - (SYNTH_TABLE_MB << 20)) / 2)) /* words */
#define WT_END ((uint32_t)(MAIN_RAM_SIZE / 2))
#define WT_DIR "/wavetables"

static void hw_write(uint32_t a, uint32_t d) {
    while (!sampler_synth_cmd_ready_read())
        ;
    sampler_synth_cmd_data_write(d);
    sampler_synth_cmd_addr_write(a);
}
static int16_t* wptr(uint32_t word) { return (int16_t*)(MAIN_RAM_BASE + 2 * word); }

int synth_present(void) { return 1; }

/* ---- tables -------------------------------------------------------------------------------
 * The card's /wavetables/NN_name.wtl (prepared on the PC, host/prepare_wt.sh) are indexed at boot;
 * the 8 MB hold four of them (2 MB regions: the largest table fits). The table an oscillator
 * selects loads in the background (slices from the main loop) while the old one plays on, then
 * the next one in the direction the knob moved is fetched ahead; the least recently used region
 * that no oscillator plays is reused. Read only: the board never writes tables to the card.
 * Without tables on the card a few shapes are built here instead (all resident). */
#define WT_REGIONS 4
#define WT_REGION_WORDS (1u << 20)
#define WT_CAT 2048          /* 16 banks of 128 (aBank / bBank): the file number is the index */
#define WT_BANK 128
#define WT_SLICE (4u << 10)  /* words per main-loop slice (8 KB, ~2.5 ms of SD) */

struct wtl_head {
    uint32_t magic, version, frames, words;
    char name[32];
};
#define WTL_MAGIC 0x54575953u /* "SYWT" */

struct wt_entry {
    char file[64];             /* 63 chars + NUL: the card's longest is 63, the PC tool now writes <= 48 (host/prepare_wt.cpp); longer ones are skipped with a console line */
    char name[28];
    uint16_t frames;           /* known once loaded (the header is read then); 0xFFFF: not a table */
    int num;                   /* the number before the name: the order */
};
static struct wt_entry g_cat[WT_CAT];
static int g_ncat;
static struct {
    int entry;                 /* catalog index held, -1 empty / being filled */
    uint32_t lru;
    struct sy_table T;
} g_reg[WT_REGIONS];
static uint32_t g_lru;
static int g_want[2] = {-1, -1}, g_dir[2] = {1, 1}, g_last_osc;
static struct {
    int active, region, entry;
    uint32_t done, words;
    FIL f;
} g_ld;
static int g_builtin; /* no tables on the card: built-ins, all resident */
static struct sy_table g_bi[SY_MAX_TABLES];
static int g_nbi;
static uint32_t g_loads, g_load_ms;

static int16_t g_x[WT_N0];

static void build_frame(const struct sy_table* T, int f) {
    int16_t* dst[SY_LEVELS] = {0};
    for (int k = 1; k < SY_LEVELS; ++k)
        dst[k] = wptr(T->lvl[k] + (uint32_t)f * (uint32_t)wt_level_size(k));
    wt_build_frame(g_x, dst);
}

static void load_builtins(void) {
    uint32_t a = WT_BASE;
    g_nbi = 0;
    for (int t = 0; t < wt_builtin_count() && g_nbi < SY_MAX_TABLES; ++t) {
        struct sy_table* T = &g_bi[g_nbi];
        const int fr = wt_builtin_frames(t);
        if (wt_words(fr) > WT_END - a)
            break;
        memset(T, 0, sizeof(*T));
        strncpy(T->name, wt_builtin_name(t), sizeof(T->name) - 1);
        T->frames = (uint16_t)fr;
        wt_layout(a, fr, T->lvl);
        for (int f = 0; f < fr; ++f) {
            wt_builtin_frame(t, f, g_x);
            build_frame(T, f);
        }
        a += wt_words(fr);
        ++g_nbi;
    }
}

/* the catalog: each table file at its number (the table index: bank * 128 + table), names from
   the file names; a number without a file is a gap. A header is read when its table loads (boot
   stays quick with many files). */
static void scan_tables(void) {
    g_ncat = 0;
    for (int i = 0; i < WT_CAT; ++i) {
        g_cat[i].file[0] = g_cat[i].name[0] = 0;
        g_cat[i].frames = 0xFFFF;
        g_cat[i].num = i;
    }
    if (!samples_card_ok())
        return;
    DIR dj;
    FILINFO fi;
    if (f_opendir(&dj, WT_DIR) != FR_OK)
        return;
    while (f_readdir(&dj, &fi) == FR_OK && fi.fname[0]) {
        const size_t L = strlen(fi.fname);
        if ((fi.fattrib & AM_DIR) || fi.fname[0] < '0' || fi.fname[0] > '9' || L < 5)
            continue;
        if (L >= sizeof(g_cat[0].file)) {
            printf("  skip (name too long): " WT_DIR "/%s\n", fi.fname);
            continue;
        }
        const char* e = fi.fname + L - 4;
        if (e[0] != '.' || (e[1] | 32) != 'w' || (e[2] | 32) != 't' || (e[3] | 32) != 'l')
            continue;
        const int num = atoi(fi.fname);
        if (num < 0 || num >= WT_CAT || g_cat[num].file[0])
            continue; /* out of range, or a second file with that number: the first stays */
        struct wt_entry* c = &g_cat[num];
        if (num + 1 > g_ncat)
            g_ncat = num + 1;
        strcpy(c->file, fi.fname);
        const char* nm = fi.fname;
        while (*nm >= '0' && *nm <= '9')
            ++nm;
        if (*nm == '_')
            ++nm;
        size_t k = 0;
        for (; nm[k] && nm + k < e && k + 1 < sizeof(c->name); ++k)
            c->name[k] = nm[k];
        c->name[k] = 0;
        c->frames = 0;
    }
    f_closedir(&dj);
}

static int resident(int entry) {
    for (int r = 0; r < WT_REGIONS; ++r)
        if (g_reg[r].entry == entry)
            return r;
    return -1;
}
static int in_use(int r) { /* an oscillator plays it */
    return g_reg[r].entry >= 0 && (g_sy.osc_tab[0] == &g_reg[r].T || g_sy.osc_tab[1] == &g_reg[r].T);
}
static void use_resident(int o) {
    const int r = g_want[o] >= 0 ? resident(g_want[o]) : -1;
    if (r >= 0) {
        g_reg[r].lru = ++g_lru;
        sy_use_table(&g_sy, o, &g_reg[r].T);
    }
}

/* an oscillator's table knob moved: play it now if it's in, else it loads (synth_service) */
static void table_request(int o) {
    if (g_builtin || !g_ncat)
        return;
    /* bank * 128 + table; a bank past the catalogue's end: its last bank */
    int base = iparam(o ? SP_B_BANK : SP_A_BANK) * WT_BANK;
    if (base >= g_ncat)
        base = (g_ncat - 1) / WT_BANK * WT_BANK;
    int idx = base + iparam(o ? SP_B_TABLE : SP_A_TABLE);
    if (idx >= g_ncat)
        idx = g_ncat - 1;
    if (!g_cat[idx].file[0]) /* a gap in the numbers: the table plays on */
        return;
    if (idx == g_want[o])
        return;
    g_dir[o] = idx < g_want[o] ? -1 : 1;
    g_want[o] = idx;
    g_last_osc = o;
    use_resident(o);
}

static void load_start(int entry, int region) {
    char p[128];
    snprintf(p, sizeof(p), WT_DIR "/%s", g_cat[entry].file);
    struct wtl_head h;
    UINT got = 0;
    if (f_open(&g_ld.f, p, FA_READ) != FR_OK)
        return;
    if (f_read(&g_ld.f, &h, sizeof(h), &got) != FR_OK || got != sizeof(h) || h.magic != WTL_MAGIC || h.version != 1 ||
        h.frames < 1 || h.frames > 256 || h.words != wt_words((int)h.frames)) {
        f_close(&g_ld.f);
        printf("synth: %s: not a table file\n", p);
        g_cat[entry].frames = 0xFFFF;
        return;
    }
    g_cat[entry].frames = (uint16_t)h.frames;
    g_reg[region].entry = -1; /* being overwritten */
    struct sy_table* T = &g_reg[region].T;
    memset(T, 0, sizeof(*T));
    h.name[sizeof(h.name) - 1] = 0;
    strncpy(T->name, h.name, sizeof(T->name) - 1);
    T->frames = (uint16_t)h.frames;
    wt_layout(WT_BASE + (uint32_t)region * WT_REGION_WORDS, T->frames, T->lvl);
    g_ld.active = 1;
    g_ld.region = region;
    g_ld.entry = entry;
    g_ld.done = 0;
    g_ld.words = wt_words(T->frames);
    g_load_ms = eng_status(SMP_SG_SAMPLES);
}

/* a free region, else the least recently used one no oscillator plays or wants */
static int pick_region(void) {
    int best = -1;
    for (int r = 0; r < WT_REGIONS; ++r) {
        if (g_reg[r].entry < 0)
            return r;
        if (in_use(r) || g_reg[r].entry == g_want[0] || g_reg[r].entry == g_want[1])
            continue;
        if (best < 0 || g_reg[r].lru < g_reg[best].lru)
            best = r;
    }
    return best;
}

static void tables_service(void) {
    static int busy;
    if (g_builtin || !g_ncat || busy)
        return;
    busy = 1;
    if (!g_ld.active) {
        int entry = -1;
        for (int k = 0; k < 2 && entry < 0; ++k) { /* the wanted ones: the knob last moved first */
            const int o = k ? !g_last_osc : g_last_osc;
            if (g_want[o] >= 0 && resident(g_want[o]) < 0 && g_cat[g_want[o]].frames != 0xFFFF)
                entry = g_want[o];
        }
        if (entry < 0) { /* both in: the next one in the direction the knob last moved */
            const int n = g_want[g_last_osc] + g_dir[g_last_osc];
            if (g_want[g_last_osc] >= 0 && n >= 0 && n < g_ncat && resident(n) < 0 && g_cat[n].frames != 0xFFFF)
                entry = n;
        }
        const int r = entry >= 0 ? pick_region() : -1;
        if (r >= 0)
            load_start(entry, r);
    } else {
        struct sy_table* T = &g_reg[g_ld.region].T;
        uint32_t n = g_ld.words - g_ld.done;
        if (n > WT_SLICE)
            n = WT_SLICE;
        UINT got = 0;
        const int ok = f_read(&g_ld.f, wptr(T->lvl[1] + g_ld.done), n * 2, &got) == FR_OK && got == n * 2;
        g_ld.done += n;
        if (!ok || g_ld.done >= g_ld.words) {
            f_close(&g_ld.f);
            g_ld.active = 0;
            if (ok) {
                flush_cpu_dcache();
                flush_l2_cache(); /* the oscillators read SDRAM behind the CPU's caches */
                g_reg[g_ld.region].entry = g_ld.entry;
                g_reg[g_ld.region].lru = ++g_lru;
                ++g_loads;
                g_load_ms = (eng_status(SMP_SG_SAMPLES) - g_load_ms) / 48;
                for (int o = 0; o < 2; ++o)
                    if (g_want[o] == g_ld.entry)
                        use_resident(o);
            }
        }
    }
    busy = 0;
}

/* ---- presets ------------------------------------------------------------------------------
 * /presets/NNN_name.json (fw/synth_preset.h). presetA and presetB pick two by number (a program
 * change on the synth channel picks A and morphs back to it), the patch is their morph
 * (presetMorph). A preset is read when its number is picked (a few ms of SD in the main loop);
 * "synth save" writes the current patch: with the MIDI map's "Send to board" the board's only
 * writes to the card, and only on request. Preset 0, when the card has it, is the power-up sound. */
#define PR_DIR "/presets"
#define PR_MAX 128
static char g_pfile[PR_MAX][48];   /* file names by number, "" none */
static struct sy_preset g_pr[2];   /* A, B */
static int g_pr_num[2] = {-1, -1}; /* the numbers g_pr was read for (also when there was no file) */
static int g_pr_dirty;             /* the morph needs applying */
static int g_saving;               /* a preset being written (pr_write below) */
static char g_pbuf[8192];

static void scan_presets(void) {
    memset(g_pfile, 0, sizeof(g_pfile));
    if (!samples_card_ok())
        return;
    DIR dj;
    FILINFO fi;
    if (f_opendir(&dj, PR_DIR) != FR_OK)
        return;
    while (f_readdir(&dj, &fi) == FR_OK && fi.fname[0]) {
        const size_t L = strlen(fi.fname);
        if ((fi.fattrib & AM_DIR) || L < 6 || L >= sizeof(g_pfile[0]) || fi.fname[0] < '0' || fi.fname[0] > '9')
            continue;
        const char* e = fi.fname + L - 5;
        if (e[0] != '.' || (e[1] | 32) != 'j' || (e[2] | 32) != 's' || (e[3] | 32) != 'o' || (e[4] | 32) != 'n')
            continue;
        const int n = atoi(fi.fname);
        if (n >= 0 && n < PR_MAX)
            strcpy(g_pfile[n], fi.fname);
    }
    f_closedir(&dj);
}

/* the name part of a preset file name: NNN_name.json -> name */
static void preset_file_name(int n, char* out, int len) {
    const char* f = g_pfile[n];
    while (*f >= '0' && *f <= '9')
        ++f;
    if (*f == '_')
        ++f;
    int k = 0;
    for (; f[k] && strcmp(f + k, ".json") && k < len - 1; ++k)
        out[k] = f[k];
    out[k] = 0;
}

static void preset_load(int o, int n) {
    g_pr[o].valid = 0;
    g_pr_num[o] = n;
    if (n < 0 || n >= PR_MAX || !g_pfile[n][0])
        return;
    char path[64];
    snprintf(path, sizeof(path), PR_DIR "/%s", g_pfile[n]);
    FIL f;
    UINT got = 0;
    if (f_open(&f, path, FA_READ) != FR_OK)
        return;
    const FRESULT r = f_read(&f, g_pbuf, sizeof(g_pbuf) - 1, &got);
    f_close(&f);
    if (r != FR_OK)
        return;
    char err[48];
    g_pr[o].num = n;
    if (!spr_parse(&g_pr[o], g_pbuf, (int)got, err, sizeof(err)))
        printf("synth: %s: %s\n", path, err);
}

static void table_by_name(int o, const char* name);
static void after_param(int p);

/* the morph of A and B onto the patch (the saved parameters and the tables) */
static void presets_apply(void) {
    if (!g_pr[0].valid && !g_pr[1].valid)
        return;
    const int32_t m = g_sy.knob[SP_PRESETMORPH];
    int32_t K[SP_NUM];
    memcpy(K, g_sy.knob, sizeof(K));
    spr_morph(&g_pr[0], &g_pr[1], m, K);
    for (int p = 0; p < SP_NUM; ++p)
        if (spr_saved(p) && K[p] != g_sy.knob[p]) {
            sy_set_knob(&g_sy, p, K[p]);
            after_param(p);
        }
    for (int o = 0; o < 2; ++o) {
        const char* t = spr_table(&g_pr[0], &g_pr[1], m, o);
        if (t[0])
            table_by_name(o, t);
    }
}

static void presets_service(void) {
    for (int o = 0; o < 2; ++o) {
        const int n = iparam(o ? SP_PRESETB : SP_PRESETA);
        if (n != g_pr_num[o] && !g_saving) { /* g_pbuf holds a save meanwhile */
            preset_load(o, n);
            g_pr_dirty = 1;
        }
    }
    if (g_pr_dirty) {
        g_pr_dirty = 0;
        presets_apply();
    }
}

/* the table oscillator o plays now, by name ("" none) */
static const char* table_now(int o) {
    if (g_builtin) {
        const int i = iparam(o ? SP_B_TABLE : SP_A_TABLE);
        return i < g_nbi ? g_bi[i].name : "";
    }
    return g_want[o] >= 0 ? g_cat[g_want[o]].name : "";
}

/* a preset file written safely: to a temporary file, read back and compared, then renamed over
   the number's old file (old: its name, "" none), so a failed write leaves the old one in place.
   A failed write initialises the card again (a transfer left open would block every read). */
#define PR_TMP PR_DIR "/_saving.tmp" /* not NNN_*.json: never a preset */
/* A save takes ~0.4 s of card work (each step searches /presets); between its steps the
   loader's idle hook keeps MIDI, OSC events and the synth going, as during a bank load (shell
   text waits). Meanwhile another save is refused and presets aren't read (g_pbuf is busy). */
static void save_break(void) {
    if (samples_idle_hook)
        samples_idle_hook();
}
static int pr_write(const char* old, const char* file, const char* buf, int len) {
    static char chk[512];
    char path[64];
    f_unlink(PR_TMP); /* one left from before */
    save_break();
    FIL f;
    UINT w = 0;
    FRESULT r = f_open(&f, PR_TMP, FA_CREATE_ALWAYS | FA_WRITE);
    if (r == FR_OK) {
        r = f_write(&f, buf, (UINT)len, &w);
        const FRESULT rc = f_close(&f);
        if (r == FR_OK)
            r = rc;
    }
    if (r != FR_OK || w != (UINT)len) {
        printf("PRESET ERROR writing %s (%d)\n", file, (int)r);
        samples_sd_recover();
        f_unlink(PR_TMP);
        return 0;
    }
    save_break();
    int same = f_open(&f, PR_TMP, FA_READ) == FR_OK;
    if (same) {
        for (int off = 0; same && off < len;) {
            const int n = len - off > (int)sizeof(chk) ? (int)sizeof(chk) : len - off;
            UINT got = 0;
            same = f_read(&f, chk, (UINT)n, &got) == FR_OK && got == (UINT)n && !memcmp(chk, buf + off, (size_t)n);
            off += n;
        }
        f_close(&f);
    }
    if (!same) {
        printf("PRESET ERROR %s read back different: not saved\n", file);
        f_unlink(PR_TMP);
        return 0;
    }
    save_break();
    if (old[0]) {
        snprintf(path, sizeof(path), PR_DIR "/%s", old);
        r = f_unlink(path);
        if (r != FR_OK && r != FR_NO_FILE) {
            printf("PRESET ERROR replacing %s (%d): the new one stays in " PR_TMP "\n", old, (int)r);
            return 0;
        }
        save_break();
    }
    snprintf(path, sizeof(path), PR_DIR "/%s", file);
    r = f_rename(PR_TMP, path);
    if (r != FR_OK) {
        printf("PRESET ERROR renaming to %s (%d): the new one stays in " PR_TMP "\n", file, (int)r);
        return 0;
    }
    return 1;
}

static int preset_save_now(int n, const char* name);
static int preset_save(int n, const char* name) {
    if (g_saving) {
        puts("PRESET ERROR busy saving");
        return 0;
    }
    g_saving = 1;
    const int ok = preset_save_now(n, name);
    g_saving = 0;
    return ok;
}
static int preset_save_now(int n, const char* name) {
    if (n < 0 || n >= PR_MAX || !samples_card_ok()) {
        puts("PRESET ERROR no card or number out of 0..127");
        return 0;
    }
    char nm[33];
    spr_clean_name(nm, sizeof(nm), (name && *name) ? name : "preset"); /* the file's; the name as given inside */
    const int len = spr_write(g_pbuf, sizeof(g_pbuf), g_sy.knob, n, (name && *name) ? name : nm, table_now(0), table_now(1));
    if (!len) {
        puts("PRESET ERROR too long");
        return 0;
    }
    f_mkdir(PR_DIR); /* fails harmlessly when it exists */
    char file[48];
    snprintf(file, sizeof(file), "%03d_%s.json", n, nm);
    if (!pr_write(g_pfile[n], file, g_pbuf, len)) /* the number's old file (maybe another name) goes */
        return 0;
    strcpy(g_pfile[n], file);
    for (int o = 0; o < 2; ++o) /* a slot holding this number takes the saved patch (no re-apply) */
        if (g_pr_num[o] == n)
            spr_parse(&g_pr[o], g_pbuf, len, 0, 0);
    printf("SAVED %d %s\n", n, nm);
    return 1;
}

static void preset_delete(int n) {
    scan_presets();
    if (n < 0 || n >= PR_MAX || !g_pfile[n][0]) {
        printf("PRESET ERROR no preset %d\n", n);
        return;
    }
    char path[64];
    snprintf(path, sizeof(path), PR_DIR "/%s", g_pfile[n]);
    const FRESULT r = f_unlink(path);
    if (r != FR_OK) {
        printf("PRESET ERROR deleting %s (%d)\n", path, (int)r);
        return;
    }
    g_pfile[n][0] = 0;
    for (int o = 0; o < 2; ++o) /* a slot holding it keeps the sound, without a preset */
        if (g_pr_num[o] == n)
            g_pr[o].valid = 0;
    printf("DELETED %d\n", n);
}

/* ---- keep and undo (the Twister's right side buttons, console "synth keep" / "undo") ----------
 * keep: the patch as it sounds now over preset A when the morph is below the middle (0..62 of
 * 127), over B above it (64..127), nothing at 63; the morph then goes to that end (0 or 1: the
 * same sound, A or B is now this patch) and the Machinedrum's morph knob picks it up (below).
 * undo: the last keep's preset back as it was (its file, the slot) and the morph back where it
 * was; the sound stays until the morph moves. One step. */
static struct {
    int have, num;
    int32_t morph;          /* the morph before the keep */
    char file[48];          /* the number's file before ("" there was none) */
    int len;
} g_undo;
static char g_ubuf[8192];   /* its contents */
static int g_pick = 0;      /* the morph waits for the Machinedrum's knob to reach it */
static int g_morph_in = -1; /* the last morph value (0..127) from MIDI, -1 none yet */

static int morph7(void) { return (int)(((int64_t)g_sy.knob[SP_PRESETMORPH] * 127 + 32768) >> 16); }

static int read_file(const char* path, char* buf, int n) {
    FIL f;
    UINT got = 0;
    if (f_open(&f, path, FA_READ) != FR_OK)
        return -1;
    const FRESULT r = f_read(&f, buf, (UINT)n, &got);
    f_close(&f);
    return r == FR_OK && got < (UINT)n ? (int)got : -1;
}

/* 1 A, 2 B, 0 nothing (the middle), -1 failed */
static int keep(void) {
    if (g_saving) {
        puts("KEEP busy saving");
        return -1;
    }
    const int v = morph7();
    if (v == 63) {
        puts("KEEP nothing: the morph is in the middle (63)");
        return 0;
    }
    const int o = v > 63, n = iparam(o ? SP_PRESETB : SP_PRESETA);
    if (n < 0 || n >= PR_MAX || !samples_card_ok()) {
        puts("KEEP ERROR no card or preset number");
        return -1;
    }
    const uint32_t t0 = eng_status(SMP_SG_SAMPLES);
    char path[64], nm[SPR_NAME];
    int len = 0;
    if (g_pfile[n][0]) { /* what it overwrites, for undo */
        snprintf(path, sizeof(path), PR_DIR "/%s", g_pfile[n]);
        len = read_file(path, g_ubuf, sizeof(g_ubuf));
        if (len < 0) {
            printf("KEEP ERROR reading %s: no undo, so not saved\n", path);
            return -1;
        }
        if (g_pr_num[o] == n && g_pr[o].valid && g_pr[o].name[0]) /* its name as written ("bass big reese") */
            snprintf(nm, sizeof(nm), "%s", g_pr[o].name);
        else
            preset_file_name(n, nm, sizeof(nm));
    } else
        strcpy(nm, "preset");
    const int32_t before = g_sy.knob[SP_PRESETMORPH];
    char old[48];
    strcpy(old, g_pfile[n]);
    if (!preset_save(n, nm))
        return -1;
    g_undo.have = 1;
    g_undo.num = n;
    g_undo.morph = before;
    strcpy(g_undo.file, old);
    g_undo.len = len;
    sy_set_knob(&g_sy, SP_PRESETMORPH, o ? 65536 : 0); /* no re-apply: the patch is already this */
    g_pick = 1;
    printf("KEPT %c %d %s (%lu ms)\n", o ? 'B' : 'A', n, nm, (unsigned long)((eng_status(SMP_SG_SAMPLES) - t0) / 48));
    return o + 1;
}

/* 1 done, 0 nothing to undo, -1 failed */
static int undo_now(void);
static int undo(void) {
    if (g_saving) {
        puts("UNDO busy saving");
        return -1;
    }
    g_saving = 1;
    const int r = undo_now();
    g_saving = 0;
    return r;
}
static int undo_now(void) {
    if (!g_undo.have) {
        puts("UNDO nothing");
        return 0;
    }
    const int n = g_undo.num;
    const uint32_t t0 = eng_status(SMP_SG_SAMPLES);
    if (g_undo.file[0]) { /* the old file back over the kept one */
        if (!pr_write(g_pfile[n], g_undo.file, g_ubuf, g_undo.len)) {
            puts("UNDO ERROR: the kept preset stays");
            return -1;
        }
        strcpy(g_pfile[n], g_undo.file);
    } else if (g_pfile[n][0]) { /* it had no file: the kept one goes */
        char path[64];
        snprintf(path, sizeof(path), PR_DIR "/%s", g_pfile[n]);
        const FRESULT r = f_unlink(path);
        if (r != FR_OK && r != FR_NO_FILE) {
            printf("UNDO ERROR removing %s (%d)\n", path, (int)r);
            return -1;
        }
        g_pfile[n][0] = 0;
    }
    for (int o = 0; o < 2; ++o) /* a slot holding it: the old preset again (no re-apply) */
        if (g_pr_num[o] == n) {
            g_pr[o].valid = 0;
            if (g_undo.file[0])
                spr_parse(&g_pr[o], g_ubuf, g_undo.len, 0, 0);
        }
    sy_set_knob(&g_sy, SP_PRESETMORPH, g_undo.morph);
    g_pick = 1;
    g_undo.have = 0;
    printf("UNDONE %d %s (%lu ms)\n", n, g_undo.file[0] ? g_undo.file : "(it had no file: removed)",
           (unsigned long)((eng_status(SMP_SG_SAMPLES) - t0) / 48));
    return 1;
}
int synth_keep(void) { return g_on ? keep() : -1; }
int synth_undo(void) { return g_on ? undo() : -1; }

/* ---- control ------------------------------------------------------------------------------ */
static void apply_send(void) {
    const int32_t x = sy_natural_q16(&g_sy, SP_FXSEND); /* 0..1 -> u4.12 */
    eng_write(SMP_ADDR(SMP_GLOBAL_SLOT, SMP_G_SYN_SEND), (uint32_t)(x > 0 ? x >> 4 : 0));
}
static int harm_param(int p) { return (p >= SP_HARMONY && p <= SP_HARMTRIG) || p == SP_SCALE; }
static int harm_int(int p) { return (sy_natural_q16(&g_sy, p) + 32768) >> 16; }
static int harmony_mode(void) { return harm_int(SP_HARMONY); } /* 0 off, 1 play, 2 offset (harmLead: fw/synth_ctl.c) */

/* offset mode: the ESP sends the next chord's offset ahead, applied here on its step (the 32nd
   tick or the trig) so the notes of that step already get it */
static struct {
    int pending, ofs, bass; /* bass: the chord's (harmLead's inversion), a degree in the octave, -1 none */
    uint32_t at;       /* the 32nd step (harmTrig 0) */
    uint32_t trigs;    /* chords (note-ons together) on the harmTrig channel since the start (every
                          harmBeats-th steps) */
    uint32_t chord_at; /* the sample count of the first note-on of the last chord */
    int mode;          /* the last mode seen */
} g_hm;

/* note-ons this close after the first of a chord belong to it (a Machinedrum chord comes a few ms
   apart): one step for the chord, and every note of it gets that step's chord */
#define HARM_CHORD_MS 20

/* the trig count from the start; the waiting offset goes when the ESP starts over (mode,
   harmTrig: it sends a new one) or its 32nd means nothing any more (a start on the beat); on
   trigs the ESP waits with the first chord through stop and start */
static void harm_reset(int drop) {
    g_hm.trigs = 0;
    if (drop)
        g_hm.pending = 0;
}

/* the generator LFOs: what the ESP has to know, after each tick */
static void gen_service(void) {
    struct smp_event e[SY_GEN_EVENTS];
    const int n = sy_gen_events(&g_sy, e);
    for (int i = 0; i < n; ++i)
        esplink_event(&e[i]);
}
void synth_gen_tick(uint32_t step) {
    if (g_on)
        sy_gen_tick32(&g_sy, step);
}

/* the system routes (fw/sysroute.c): sr1..4, their sources now */
static void sysroutes(void) {
    struct sr_route r[SR_ROUTES];
    int32_t v[9];
    for (int i = 0; i < SR_ROUTES; ++i) {
        r[i].src = (int)sy_natural_of(SP_SR1SRC + 3 * i, g_sy.knob[SP_SR1SRC + 3 * i]);
        r[i].dst = (int)sy_natural_of(SP_SR1DST + 3 * i, g_sy.knob[SP_SR1DST + 3 * i]);
        r[i].amt = sy_natural_q16(&g_sy, SP_SR1AMT + 3 * i);
    }
    v[0] = 0;
    for (int l = 0; l < 4; ++l)
        v[1 + l] = sy_lfo_global(&g_sy, l);
    for (int m = 0; m < 4; ++m)
        v[5 + m] = g_sy.knob[SP_MACRO1 + m];
    sysroute_apply(r, v);
}
int synth_lfo_mode_states(int l) { return g_on ? sy_lfo_mode_states(&g_sy, l) : 3; }

void synth_esp_state(void) {
    if (!g_on)
        return;
    sy_gen_resend(&g_sy); /* the ESP (re)started: each generator's stream from its seed */
    esplink_syn_param(SP_SCALE, sy_natural_q16(&g_sy, SP_SCALE));
    for (int p = SP_HARMONY; p <= SP_HARMTRIG; ++p)
        esplink_syn_param(p, sy_natural_q16(&g_sy, p));
}

static void after_param(int p) {
    if (harm_param(p)) { /* the ESP's harmony generator plays from these */
        esplink_syn_param(p, sy_natural_q16(&g_sy, p));
        if (p == SP_HARMONY) {
            const int m = harmony_mode();
            if (m != g_hm.mode && (m == 0 || g_hm.mode == 1))
                sy_all_off(&g_sy); /* off, or the generator's notes when it stops playing */
            if (m != 2)
                sy_set_harm_offset(&g_sy, 0);
            if (m != g_hm.mode)
                harm_reset(1);
            g_hm.mode = m;
        } else if (p == SP_HARMTRIG || p == SP_HARMBEATS)
            harm_reset(p == SP_HARMTRIG);
    }
    if (p == SP_FXSEND)
        apply_send();
    else if (p == SP_A_TABLE || p == SP_B_TABLE || p == SP_A_BANK || p == SP_B_BANK)
        table_request(p == SP_B_TABLE || p == SP_B_BANK);
    else if (p == SP_PRESETMORPH)
        g_pr_dirty = 1;
}
static void set_knob(int p, int32_t k) {
    sy_set_knob(&g_sy, p, k);
    after_param(p);
}
int32_t synth_knob_get(int p) { return g_on && p >= 0 && p < SP_NUM ? g_sy.knob[p] : 0; }
/* fw/state.c: saved knobs (parameter p[i] = k[i]): the presets and the morph first, their files
   read and the morph applied now, then every other knob over them (the tweaks never kept) */
void synth_state_restore(int n, const int* p, const int32_t* k) {
    if (!g_on)
        return;
    for (int i = 0; i < n; ++i)
        if (p[i] == SP_PRESETA || p[i] == SP_PRESETB || p[i] == SP_PRESETMORPH)
            sy_set_knob(&g_sy, p[i], k[i]);
    g_pr_num[0] = g_pr_num[1] = -1;
    g_pr_dirty = 1;
    presets_service();
    for (int i = 0; i < n; ++i)
        if (p[i] >= 0 && p[i] < SP_NUM && p[i] != SP_PRESETA && p[i] != SP_PRESETB && p[i] != SP_PRESETMORPH)
            set_knob(p[i], k[i]);
}
void synth_knob_set(int p, int32_t knob) {
    if (g_on && p >= 0 && p < SP_NUM)
        set_knob(p, knob);
}

/* a table's index by name (the card's catalog, or the built-ins), else fallback */
static int table_named(const char* name, int fallback) {
    if (g_builtin) {
        for (int i = 0; i < g_nbi; ++i)
            if (!strcmp(g_bi[i].name, name))
                return i;
    } else {
        for (int i = 0; i < g_ncat; ++i)
            if (!strcmp(g_cat[i].name, name))
                return i;
    }
    return fallback;
}

/* a preset's table: its index -> bank and table of oscillator o */
static void table_by_name(int o, const char* name) {
    const int idx = table_named(name, -1);
    if (idx < 0)
        return;
    const int pb = o ? SP_B_BANK : SP_A_BANK, pt = o ? SP_B_TABLE : SP_A_TABLE;
    sy_set_knob(&g_sy, pb, sy_knob_of(pb, idx / WT_BANK));
    sy_set_knob(&g_sy, pt, sy_knob_of(pt, idx % WT_BANK));
    table_request(o);
}

/* the power-up patch: the reese (fw/synth_ctl.c), A on the saw, B on the reese table if the card
   has it */
static void patch_reese(void) {
    sy_patch_reese(&g_sy);
    const int saw = table_named("saw", 0);
    sy_set_natural(&g_sy, SP_A_TABLE, saw << 16);
    sy_set_natural(&g_sy, SP_B_TABLE, table_named("reese_techstep", saw) << 16);
    after_param(SP_A_TABLE);
    after_param(SP_B_TABLE);
    after_param(SP_FXSEND);
}

void synth_init(void) {
    const uint32_t t0 = eng_status(SMP_SG_SAMPLES);
    scales_init();
    wt_init();
#if defined(SRAM_BASE) && defined(SRAM_SIZE)
    if (SRAM_SIZE >= 8192) /* on-chip, unused after the BIOS: the transforms' work array */
        wt_set_work((int32_t*)SRAM_BASE);
#endif
    for (int r = 0; r < WT_REGIONS; ++r)
        g_reg[r].entry = -1;
    scan_tables();
    if (g_ncat)
        leds_boot_done(LB_TABLES);
    scan_presets();
    for (int n = 0; n < PR_MAX; ++n)
        if (g_pfile[n][0]) {
            leds_boot_done(LB_PRESETS);
            break;
        }
    g_builtin = g_ncat == 0;
    if (g_builtin)
        load_builtins();
    flush_cpu_dcache();
    flush_l2_cache();
    sy_init(&g_sy, eng_fs_q16(), hw_write);
    g_hm.mode = harmony_mode(); /* the default mode (offset), sent to the ESP with the rest */
    if (g_builtin)
        sy_set_tables(&g_sy, g_bi, g_nbi);
    sy_set_bpm(&g_sy, g_bpm_milli);
    sy_hw_reset(&g_sy);
    apply_send();
    g_tick_at = eng_status(SMP_SG_SAMPLES);
    g_on = 1;
    patch_reese(); /* the power-up sound; its tables are requested, the first loads now */
    while (g_ncat && resident(g_want[0]) < 0) {
        const uint32_t before = g_ld.done;
        tables_service();
        if (!g_ld.active && resident(g_want[0]) < 0 && g_ld.done == before)
            break;
    }
    printf("synth: %d tables %s, %lu ms\n", g_builtin ? g_nbi : g_ncat,
           g_builtin ? "built in (no " WT_DIR "/NN_name.wtl on the card)" : "on the card (" WT_DIR "), loaded as selected",
           (unsigned long)((eng_status(SMP_SG_SAMPLES) - t0) / 48));
}

/* ---- watch: the parameters that changed, to the console as "W name value" (natural units, as
 * OSC /synth/<name>); host/osc_bridge.py passes them on as /synth/param (the editor follows the
 * board). Every 50 ms at most 24 lines, round robin: a morph's ~150 changes take ~0.3 s. ---- */
#define WATCH_EVERY 2400 /* samples */
#define WATCH_LINES 24
static int g_watch, g_wcur;
static uint32_t g_wat;
static int32_t g_wshadow[SP_NUM];
static uint8_t g_wknown[SP_NUM];

static void watch_service(uint32_t now) {
    if (!g_watch || now - g_wat < WATCH_EVERY)
        return;
    g_wat = now;
    for (int i = 0, lines = 0; i < SP_NUM && lines < WATCH_LINES; ++i) {
        const int p = g_wcur;
        g_wcur = g_wcur + 1 < SP_NUM ? g_wcur + 1 : 0;
        if (g_wknown[p] && g_wshadow[p] == g_sy.knob[p])
            continue;
        g_wknown[p] = 1;
        g_wshadow[p] = g_sy.knob[p];
        char v[24];
        spr_fmt_num(v, sizeof(v), sy_natural_of(p, g_sy.knob[p]));
        printf("W %s %s\n", sy_param_name(p), v);
        ++lines;
    }
}

void synth_service(void) {
    if (!g_on)
        return;
    const uint32_t now = eng_status(SMP_SG_SAMPLES);
    if (now - g_tick_at < SY_TICK)
        return;
    g_tick_at += SY_TICK;
    if (now - g_tick_at > 4 * SY_TICK) /* fell behind (a long SD read): skip ahead */
        g_tick_at = now;
    sy_tick(&g_sy);
    gen_service();
    if ((g_sy.ticks & 3) == 0) /* ~190 Hz */
        sysroutes();
    presets_service();
    tables_service();
    watch_service(now);
}

void synth_bpm(uint32_t bpm_milli) {
    if (g_on)
        sy_set_bpm(&g_sy, bpm_milli);
}

static void harm_note_trig(void);

/* a parameter from MIDI (0..127). The morph after a keep or undo: only once the knob reaches the
   board's value, or passes it (the Machinedrum can't be told the new value) */
static void midi_knob(int p, int v) {
    if (p == SP_PRESETMORPH) {
        const int last = g_morph_in;
        g_morph_in = v;
        if (g_pick) {
            const int t = morph7();
            if (v != t && (last < 0 || (last < t) == (v < t)))
                return;
            g_pick = 0;
        }
    }
    set_knob(p, v * 65536 / 127);
}

/* a note on, and the pitch it sounds at to the E16's harmony view (its voice: the newest with it) */
static void note_on(int note, int vel, int degree) {
    sy_note_on(&g_sy, note, vel, degree);
    if (!e16_attached())
        return;
    for (int i = 0; i < SY_VOICES; ++i) {
        const struct sy_voice* v = &g_sy.v[i];
        if (v->active && v->gate && v->note == note && v->degree == (degree != 0) && v->age == 0) {
            e16_synth_note((v->target + 32768) >> 16, vel);
            return;
        }
    }
}

void synth_midi(const struct mm_synth* pg, uint8_t st, uint8_t d1, uint8_t d2) {
    if (!g_on)
        return;
    switch (st & 0xF0) {
    case 0x90:
        if (d2)
            harm_note_trig();
        if (harmony_mode() == 1) /* the harmony generator plays the voices */
            break;
        if (d2) {
            note_on(d1, d2, 0);
            break;
        }
        /* fall through: velocity 0 = note off */
    case 0x80:
        if (harmony_mode() != 1)
            sy_note_off(&g_sy, d1, 0);
        break;
    case 0xB0:
        if (d1 == 120 || d1 == 123) {
            sy_all_off(&g_sy);
            break;
        }
        if (d1 == 1 && pg->mw < SP_NUM) {
            midi_knob(pg->mw, d2 & 127);
            break;
        }
        if (d1 >= pg->cc && d1 - pg->cc < pg->nknobs && pg->knobs[d1 - pg->cc] < SP_NUM)
            midi_knob(pg->knobs[d1 - pg->cc], d2 & 127);
        break;
    case 0xC0: /* a program change: that preset as A, the morph back to A */
        set_knob(SP_PRESETA, sy_knob_of(SP_PRESETA, d1 & 127));
        set_knob(SP_PRESETMORPH, 0);
        g_pr_dirty = 1;
        break;
    case 0xD0:
        if (pg->at < SP_NUM)
            midi_knob(pg->at, d1 & 127);
        break;
    case 0xE0:
        if (pg->pb == MM_SYN_BEND)
            sy_bend(&g_sy, d1 | d2 << 7);
        else if (pg->pb < SP_NUM)
            midi_knob(pg->pb, d2 & 127);
        break;
    default: break;
    }
}

void synth_event(const struct smp_event* e) {
    if (!g_on)
        return;
    if (e->type == EV_SYN_NOTE) {
        if (e->b)
            note_on(e->a, e->b, 1);
        else
            sy_note_off(&g_sy, e->a, 1);
    } else if (e->type == EV_GEN) {
        sy_gen_in(&g_sy, e->chan, e->b, e->value);
    } else if (e->type == EV_SYN_PARAM && e->a < SP_NUM) {
        sy_set_natural(&g_sy, e->a, e->value);
        after_param(e->a);
    } else if (e->type == EV_SYN_HOFS && harmony_mode() == 2) {
        const int bass = e->chan ? e->chan - 1 : -1; /* an older ESP sends none */
        if (!e->b)
            sy_set_harm_chord(&g_sy, (int)e->a - 64, bass);
        else {
            g_hm.ofs = (int)e->a - 64;
            g_hm.bass = bass;
            g_hm.at = (uint32_t)e->value;
            g_hm.pending = 1;
        }
    }
}

/* a note-on on the synth's channel with harmTrig 1: every harmBeats-th chord steps the chords,
   before the note plays (it gets the new offset). The notes of one chord (HARM_CHORD_MS) count
   once: the ones after the first neither step nor take an offset that came meanwhile */
static void harm_note_trig(void) {
    if (!harmony_mode() || !harm_int(SP_HARMTRIG))
        return;
    const uint32_t now = eng_status(SMP_SG_SAMPLES), chord = (eng_fs_q16() >> 16) * HARM_CHORD_MS / 1000;
    if (g_hm.trigs && now - g_hm.chord_at < chord)
        return; /* the same chord */
    g_hm.chord_at = now;
    const uint32_t n = g_hm.trigs++, beats = (uint32_t)harm_int(SP_HARMBEATS);
    if (n % (beats ? beats : 1))
        return;
    if (g_hm.pending) {
        g_hm.pending = 0;
        sy_set_harm_chord(&g_sy, g_hm.ofs, g_hm.bass);
    }
    esplink_syn_trig();
}

void synth_harm_tick(uint32_t step) {
    if (g_on && g_hm.pending && !harm_int(SP_HARMTRIG) && (int32_t)(step - g_hm.at) >= 0) {
        g_hm.pending = 0;
        sy_set_harm_chord(&g_sy, g_hm.ofs, g_hm.bass);
    }
}

void synth_harm_transport(void) { harm_reset(!harm_int(SP_HARMTRIG)); }

/* ---- console ------------------------------------------------------------------------------- */
static int32_t parse_q16(const char* s) {
    int neg = *s == '-';
    if (*s == '-' || *s == '+')
        ++s;
    int64_t ip = 0, fr = 0, div = 1;
    while (*s >= '0' && *s <= '9')
        ip = ip * 10 + (*s++ - '0');
    if (*s == '.')
        for (++s; *s >= '0' && *s <= '9' && div < 100000000; ++s)
            fr = fr * 10 + (*s - '0'), div *= 10;
    const int64_t v = (ip << 16) + (fr << 16) / div;
    return (int32_t)(neg ? -v : v);
}
static void print_q16(int32_t v) {
    const int neg = v < 0;
    const uint32_t a = (uint32_t)(neg ? -v : v);
    const uint64_t m = ((uint64_t)a * 1000 + 32768) >> 16; /* thousandths, rounded (1.99998 -> 2.000) */
    printf("%s%lu.%03lu", neg ? "-" : "", (unsigned long)(m / 1000), (unsigned long)(m % 1000));
}

static void status(void) {
    const uint32_t cy = sampler_synth_cycles_read();
    printf("synth: %d of %d voices active, %d tables, most cycles per sample: oscillators %lu, filter %lu "
           "(of 1024); lag %lu; register writes %lu\n",
           sy_active_voices(&g_sy), SY_VOICES, g_builtin ? g_nbi : g_ncat, (unsigned long)(cy & 0x7ff), (unsigned long)(cy >> 11),
           (unsigned long)sampler_synth_lag_read(), (unsigned long)g_sy.writes);
    printf("  scale %s, tuning %s, root %d, scaleMap %d, noteOffset %d\n",
           scale_name(sy_natural_q16(&g_sy, SP_SCALE) >> 16), tuning_name(sy_natural_q16(&g_sy, SP_TUNING) >> 16),
           (int)(sy_natural_q16(&g_sy, SP_ROOT) >> 16), (int)(sy_natural_q16(&g_sy, SP_SCALEMAP) >> 16),
           (int)(sy_natural_q16(&g_sy, SP_NOTEOFFSET) >> 16));
    {
        char m[16];
        spr_fmt_num(m, sizeof(m), g_sy.knob[SP_PRESETMORPH] / 65536.0);
        printf("  presets: A %d %s, B %d %s, morph %s%s%s\n", iparam(SP_PRESETA), g_pr[0].valid ? g_pr[0].name : "(none)",
               iparam(SP_PRESETB), g_pr[1].valid ? g_pr[1].name : "(none)", m,
               g_pick ? " (waiting for the MIDI knob)" : "", g_undo.have ? ", undo ready" : "");
    }
    static const char* const modes[] = {"off", "play", "offset"};
    const int m = harmony_mode();
    printf("  harmony %s, steps on ", modes[m < 0 ? 0 : m > 2 ? 2 : m]);
    if (harm_int(SP_HARMTRIG))
        printf("its chords (%lu so far, every %d; note-ons within %d ms are one)", (unsigned long)g_hm.trigs,
               harm_int(SP_HARMBEATS), HARM_CHORD_MS);
    else
        printf("the beat (every %d)", harm_int(SP_HARMBEATS));
    printf(", offset %d degrees%s%s\n", g_sy.harm_ofs, g_hm.pending ? ", the next one waiting" : "",
           m == 2 && harm_int(SP_HARMLEAD) ? "; harmLead: each note to the chord's nearest tone, a chord's lowest to its bass" : "");
    if (m == 2 && harm_int(SP_HARMLEAD))
        printf("  chord bass: degree %d%s\n", g_sy.harm_bass, g_sy.harm_bass < 0 ? " (none: the ESP sends none)" : "");
}

void synth_console(int argc, char** argv) {
    if (argc < 2) {
        status();
        puts("synth tables | params | scales | note <n> [vel] | deg <d> [vel] | off | reese (the power-up patch) | "
             "<param> <value> | reg <hex> <hex>\n"
             "      presets | save <n> [name] | load <n> | delete <n> | dump (every parameter, full precision) | table <a|b> <name>\n"
             "      keep (the patch over A or B by the morph) | undo (the last keep)\n"
             "      watch <1|0> (the parameters that change, as W name value) | routes (the system routes)");
        return;
    }
    const char* c = argv[1];
    if (!strcmp(c, "routes")) { /* the system routes */
        for (int i = 0; i < SR_ROUTES; ++i) {
            const int sr = (int)sy_natural_of(SP_SR1SRC + 3 * i, g_sy.knob[SP_SR1SRC + 3 * i]);
            const int d = (int)sy_natural_of(SP_SR1DST + 3 * i, g_sy.knob[SP_SR1DST + 3 * i]);
            const int a = (int)((int64_t)sy_natural_q16(&g_sy, SP_SR1AMT + 3 * i) * 100 / 65536);
            printf("sr%d: %s -> %s, %+d %%\n", i + 1, sysroute_source_name(sr), sysroute_dest_name(d), a);
        }
        sysroute_status();
        return;
    }
    if (!strcmp(c, "tables")) {
        if (g_builtin)
            for (int i = 0; i < g_nbi; ++i)
                printf("  %3d %-28s %3u frames (built in)\n", i, g_bi[i].name, g_bi[i].frames);
        for (int i = 0; i < g_ncat; ++i) {
            if (!g_cat[i].file[0]) /* a gap in the numbers */
                continue;
            const int r = resident(i);
            char fr[16];
            if (g_cat[i].frames == 0xFFFF)
                snprintf(fr, sizeof(fr), "not a table");
            else if (g_cat[i].frames)
                snprintf(fr, sizeof(fr), "%3u frames", g_cat[i].frames);
            else
                fr[0] = 0;
            printf("  %3d %-28s %-11s%s%s%s\n", i, g_cat[i].name, fr, r >= 0 ? "  in memory" : "",
                   (g_want[0] == i) ? "  A" : "", (g_want[1] == i) ? "  B" : "");
        }
        printf("  %lu loads, the last %lu ms\n", (unsigned long)g_loads, (unsigned long)g_load_ms);
    } else if (!strcmp(c, "params")) {
        for (int p = 0; p < SP_NUM; ++p) {
            printf("  %-12s ", sy_param_name(p));
            print_q16(sy_natural_q16(&g_sy, p));
            putchar((p % 4) == 3 ? '\n' : ' ');
        }
        putchar('\n');
    } else if (!strcmp(c, "scales")) {
        for (int i = 0; i < scales_count(); ++i)
            printf("  scale %2d %s (%d)\n", i, scale_name(i), scale_size(i));
        for (int i = 0; i < tunings_count(); ++i)
            printf("  tuning %2d %s\n", i, tuning_name(i));
        for (int i = 0; i < SYS_NUM; ++i)
            printf("  source %2d %s\n", i, sy_source_name(i));
    } else if (!strcmp(c, "note") && argc > 2) {
        sy_note_on(&g_sy, atoi(argv[2]), argc > 3 ? atoi(argv[3]) : 100, 0);
    } else if (!strcmp(c, "deg") && argc > 2) {
        sy_note_on(&g_sy, 64 + atoi(argv[2]), argc > 3 ? atoi(argv[3]) : 100, 1);
    } else if (!strcmp(c, "presets")) { /* machine-readable: host/osc_bridge.py */
        scan_presets();
        for (int n = 0; n < PR_MAX; ++n)
            if (g_pfile[n][0]) {
                char nm[SPR_NAME];
                preset_file_name(n, nm, sizeof(nm));
                printf("PRESET %d %s\n", n, nm);
            }
        puts("PRESETS END");
    } else if (!strcmp(c, "save") && argc > 2) {
        char nm[SPR_NAME];
        size_t k = 0;
        for (int i = 3; i < argc; ++i) { /* the words of the name, joined by _ */
            if (i > 3 && k + 1 < sizeof(nm))
                nm[k++] = '_';
            for (const char* w = argv[i]; *w && k + 1 < sizeof(nm); ++w)
                nm[k++] = *w;
        }
        nm[k] = 0;
        preset_save(atoi(argv[2]), nm);
    } else if (!strcmp(c, "keep")) {
        keep();
    } else if (!strcmp(c, "undo")) {
        undo();
    } else if (!strcmp(c, "watch") && argc > 2) { /* 1: every parameter once, then the changes */
        g_watch = atoi(argv[2]) != 0;
        memset(g_wknown, 0, sizeof(g_wknown));
        printf("WATCH %d\n", g_watch);
    } else if (!strcmp(c, "delete") && argc > 2) {
        preset_delete(atoi(argv[2]));
    } else if (!strcmp(c, "load") && argc > 2) {
        const int n = atoi(argv[2]);
        set_knob(SP_PRESETA, sy_knob_of(SP_PRESETA, n));
        set_knob(SP_PRESETMORPH, 0);
        g_pr_num[0] = -1; /* read it again (the card's file, not the edits since) */
        presets_service();
        printf("LOADED %d %s\n", n, g_pr[0].valid ? g_pr[0].name : "(no such preset)");
    } else if (!strcmp(c, "table") && argc > 3 && (argv[2][0] == 'a' || argv[2][0] == 'b')) {
        const int o = argv[2][0] == 'b', idx = table_named(argv[3], -1);
        if (idx < 0)
            printf("TABLE ERROR no table named %s\n", argv[3]);
        else {
            table_by_name(o, argv[3]);
            printf("TABLE %c %d %s\n", o ? 'b' : 'a', idx, argv[3]);
        }
    } else if (!strcmp(c, "dump")) {
        for (int p = 0; p < SP_NUM; ++p) {
            char v[24];
            spr_fmt_num(v, sizeof(v), sy_natural_of(p, g_sy.knob[p]));
            printf("P %s %s\n", sy_param_name(p), v);
        }
        puts("DUMP END");
    } else if (!strcmp(c, "reese")) { /* the power-up patch again */
        sy_all_off(&g_sy);
        patch_reese();
        puts("  the reese patch");
    } else if (!strcmp(c, "off")) {
        sy_all_off(&g_sy);
    } else if (!strcmp(c, "reg") && argc > 3) {
        hw_write((uint32_t)strtoul(argv[2], NULL, 16), (uint32_t)strtoul(argv[3], NULL, 16));
    } else if (argc > 2) {
        const int p = sy_param_of(c);
        if (p < 0) {
            printf("synth: unknown parameter %s (synth params)\n", c);
            return;
        }
        sy_set_natural(&g_sy, p, parse_q16(argv[2]));
        after_param(p);
        printf("  %s = ", sy_param_name(p));
        print_q16(sy_natural_q16(&g_sy, p));
        putchar('\n');
    } else {
        status();
    }
}

/* ---- the E16's views (fw/e16_board.c) ---------------------------------------------------------- */
int synth_table_count(void) { return g_on ? (g_builtin ? g_nbi : g_ncat) : 0; }
const char* synth_table_name(int idx) {
    if (g_builtin)
        return idx >= 0 && idx < g_nbi ? g_bi[idx].name : 0;
    return idx >= 0 && idx < g_ncat && g_cat[idx].name[0] ? g_cat[idx].name : 0;
}
/* oscillator o's table now: its name, the frame its position plays, 128 of the frame's samples
   (every 8th of mip level 1); 0 when it has none */
int synth_table_view(int o, char* name, int nname, int* frame, int* frames, int16_t* x128) {
    if (!g_on)
        return 0;
    const struct sy_table* T = 0;
    if (g_builtin) {
        const int i = iparam(o ? SP_B_TABLE : SP_A_TABLE);
        T = i >= 0 && i < g_nbi ? &g_bi[i] : 0;
    } else
        for (int r = 0; r < WT_REGIONS; ++r)
            if (g_want[o] >= 0 && g_reg[r].entry == g_want[o])
                T = &g_reg[r].T;
    if (!T || !T->frames)
        return 0;
    const double pos = sy_natural_of(o ? SP_B_POS : SP_A_POS, g_sy.knob[o ? SP_B_POS : SP_A_POS]);
    int f = (int)(pos * (T->frames - 1) + 0.5);
    f = f < 0 ? 0 : f >= T->frames ? T->frames - 1 : f;
    const int16_t* x = wptr(T->lvl[1] + (uint32_t)f * (uint32_t)wt_level_size(1));
    const int step = wt_level_size(1) / 128;
    for (int k = 0; k < 128; ++k)
        x128[k] = x[k * step];
    snprintf(name, (size_t)nname, "%s", T->name);
    *frame = f, *frames = T->frames;
    return 1;
}

/* a mod source's value now for the E16 (a modulation's dot, the routes' lanes): the LFOs' free
   running copies (the system routes'), the macros, the wheel and aftertouch; the envelopes,
   velocity, note and random draw of the newest voice sounding (0 with none); -65536..65536 */
int32_t synth_source_value(int src) {
    if (!g_on)
        return 0;
    if (src >= SYS_LFO1 && src <= SYS_LFO4)
        return sy_lfo_global(&g_sy, src - SYS_LFO1);
    if (src >= SYS_MACRO1 && src <= SYS_MACRO4)
        return g_sy.knob[SP_MACRO1 + src - SYS_MACRO1];
    if (src == SYS_MODWHEEL || src == SYS_AFTERTOUCH)
        return g_sy.knob[src == SYS_MODWHEEL ? SP_MODWHEEL : SP_AFTERTOUCH];
    const struct sy_voice* v = 0;
    for (int k = 0; k < SY_VOICES; ++k)
        if (g_sy.v[k].active && (!v || g_sy.v[k].age < v->age))
            v = &g_sy.v[k];
    if (!v)
        return 0;
    if (src >= SYS_ENV1 && src <= SYS_ENV3)
        return v->env[src - SYS_ENV1].v >> 8;
    return src == SYS_VEL ? v->vel : src == SYS_NOTE ? v->note * 65536 / 127 : src == SYS_RAND ? v->rnd : 0;
}

int synth_gen_trace(int l, uint8_t* v, int max, uint32_t* ver) {
    *ver = 0;
    return g_on ? sy_gen_trace(&g_sy, l, v, max, ver) : 0;
}

#else /* no synth in the gateware */

int synth_present(void) { return 0; }
void synth_init(void) {}
void synth_service(void) {}
void synth_bpm(uint32_t bpm_milli) { (void)bpm_milli; }
int32_t synth_knob_get(int p) { (void)p; return 0; }
void synth_state_restore(int n, const int* p, const int32_t* k) { (void)n, (void)p, (void)k; }
void synth_knob_set(int p, int32_t knob) { (void)p, (void)knob; }
void synth_midi(const struct mm_synth* pg, uint8_t st, uint8_t d1, uint8_t d2) { (void)pg, (void)st, (void)d1, (void)d2; }
void synth_event(const struct smp_event* e) { (void)e; }
void synth_harm_tick(uint32_t step) { (void)step; }
void synth_harm_transport(void) {}
void synth_console(int argc, char** argv) { (void)argc, (void)argv; puts("synth: not in this gateware"); }
void synth_esp_state(void) {}
void synth_gen_tick(uint32_t step) { (void)step; }
int synth_lfo_mode_states(int l) { (void)l; return 3; }
int synth_keep(void) { return -1; }
int synth_undo(void) { return -1; }
int32_t synth_source_value(int src) { (void)src; return 0; }
int synth_gen_trace(int l, uint8_t* v, int max, uint32_t* ver) { (void)l, (void)v, (void)max; *ver = 0; return 0; }
const char* synth_table_name(int idx) { (void)idx; return 0; }
int synth_table_count(void) { return 0; }
int synth_table_view(int o, char* name, int nname, int* frame, int* frames, int16_t* x128) {
    (void)o, (void)name, (void)nname, (void)frame, (void)frames, (void)x128;
    return 0;
}

#endif
