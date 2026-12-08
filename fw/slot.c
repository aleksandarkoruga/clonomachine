/* Slot parameter logic. All runtime maths is integer; see slot.h.
 *
 * Tempo (absolute mode):
 *   trackBpm   = bpm_of_length(frames, sr)       (samples.c, beats = 2^k)
 *   tempoRatio = globalBpm / trackBpm            (1 when tempo lock is off)
 *   PHASOR_INC = rate * tempoRatio * bufSR / fs  (fs = measured engine rate)
 *   gate       = envBars * 240/globalBpm s       (real time, the same for every loop)
 *   note->pos  = note / 127 of the sample (noteMode 0), transient note mod n (1)
 *   bgAdvance  = pos + (time since Start * bufSR) mod frames: the file's own playhead
 *                in real time (no tempo, no rate), whichever file is playing
 *
 * Buffer switches are seamless: the engine keeps every running grain on the buffer it
 * started in, and the playhead is moved (SEEK) to the same sixteenth of the bar in the
 * new loop, so a switch crossfades through the grain overlap without a gap.
 */
#include "slot.h"
#include "synth.h"

#include <string.h>

#include "e16.h"
#include "engine.h"
#include "samples.h"

struct slot g_slots[NUM_SLOTS];
uint32_t g_bpm_milli = 120000;

static uint32_t g_last_base[NUM_SLOTS];
static uint32_t g_bg_t0; /* sample count at the last Start: bgAdvance's time 0 */

static inline int32_t clampi(int64_t v, int64_t lo, int64_t hi) {
    return (int32_t)(v < lo ? lo : v > hi ? hi : v);
}

static int slot_lib(int s) {
    const int l = g_slots[s].lib;
    return (l >= 0 && l < MAX_LIBS && g_libs[l].count) ? l : 0;
}

static int wrap(int v, int n) {
    if (n <= 0)
        return -1;
    v %= n;
    return v < 0 ? v + n : v;
}

static int bank_count(int s, int bank) {
    const struct bank* b = samples_bank(slot_lib(s), bank);
    return b ? b->count : 0;
}

/* The buffer the engine is playing (resident). */
static const struct sample* cur_sample(int s) {
    const struct slot* sl = &g_slots[s];
    if (samples_base(slot_lib(s), sl->bank, sl->buf) == NOT_RESIDENT)
        return 0;
    return samples_get(slot_lib(s), sl->bank, sl->buf);
}

int samples_bank_keep(int lib, int bank) {
    int keep = 0;
    for (int s = 0; s < NUM_SLOTS; ++s) {
        const struct slot* sl = &g_slots[s];
        if (slot_lib(s) != lib)
            continue;
        if (sl->bank == bank || sl->want_bank == bank)
            return 2;
        const int nb = g_libs[lib].nbanks;
        if (nb > 1 && sl->bank >= 0 && bank == wrap(sl->bank + 1, nb))
            keep = 1;
    }
    return keep;
}

/* bufSR / fs as Q8.24 */
static uint32_t sr_factor_q24(const struct sample* smp) {
    return (uint32_t)((((uint64_t)smp->sr * ENGINE_CYCLES_PER_SAMPLE) << 24) / AUDIO_CLK_FREQ);
}

uint64_t bar_samples_q16(void) {
    /* 240 s / bpm * fs in Q16 samples: > 2^32 at every usable tempo, keep 64 bit */
    return ((uint64_t)240000 * eng_fs_q16()) / g_bpm_milli;
}

static uint32_t seconds_to_samples(int32_t sec_q16) {
    if (sec_q16 <= 0)
        return 0;
    return (uint32_t)(((uint64_t)sec_q16 * eng_fs_q16()) >> 32);
}

uint32_t slot_tempo_ratio_q24(int s) {
    const struct sample* smp = cur_sample(s);
    if (!smp || !g_slots[s].tempo_lock || !smp->bpm_q16)
        return 1u << 24;
    return (uint32_t)((((uint64_t)g_bpm_milli << 16) << 24) / ((uint64_t)smp->bpm_q16 * 1000));
}

static uint32_t sixteenths_of(const struct sample* smp) {
    if (!smp)
        return 16;
    if (smp->n16)
        return smp->n16;
    const int32_t k = smp->beats_log2;
    if (k < -2)
        return 1;
    if (k > 20)
        return 1u << 22;
    return 1u << (k + 2); /* 4 * 2^k */
}

uint32_t slot_sixteenths(int s) { return sixteenths_of(cur_sample(s)); }

void slots_init(void) {
    memset(g_slots, 0, sizeof(g_slots));
    for (int s = 0; s < NUM_SLOTS; ++s) {
        struct slot* sl = &g_slots[s];
        sl->lib = s == 0 ? 0 : 1;       /* voice 0 /drums, every other voice /melody */
        sl->bank = -1;
        sl->buf = -1;
        sl->enabled = 1;
        sl->tempo_lock = 1;
        sl->algo = 1;                   /* the time stretcher (phase vocoder) */
        sl->note_mode = s == 0 ? 1 : 0; /* drum notes start on transients */
        sl->pv_transient = 1;
        sl->out = s == 0 ? 0 : 1;       /* drums left, every other voice right */
        sl->bg_advance = s != 0;        /* melody voices: notes start from the file's own playhead */
        sl->max_grains = 32;
        /* initial BufGrainPlay values: a smooth time-stretch; any other texture is just
           other values of the same parameters */
        sl->rate_q16 = 65536;
        sl->pitch_q16 = 65536;
        sl->graindur_q16 = 2621;        /* 40 ms */
        sl->overlap_q16 = 4 * 65536;
        sl->prob_q16 = 65536;
        sl->env_bars_q16 = 65536;       /* 1 bar */
        sl->interval_q16 = 6554;        /* 0.1 s (SC default) */
        sl->amp_q16 = 65536;
        sl->vol_q16 = 65536;
        sl->fxsend_q16 = 0;
        sl->attack_q16 = sl->release_q16 = 66; /* 1 ms */
        sl->algo_q16 = 65536;
        g_last_base[s] = NOT_RESIDENT;
    }
}

void slot_apply_flags(int s) {
    const struct slot* sl = &g_slots[s];
    const uint32_t ctrl = (sl->enabled && cur_sample(s) ? SMP_CTRL_ENABLE : 0)
        | (sl->pos_pin ? SMP_CTRL_POS_PIN : 0) | (sl->env_hold ? SMP_CTRL_ENV_HOLD : 0)
        | (sl->bg_advance ? SMP_CTRL_POS_BG : 0);
    eng_slot_write(s, SMP_R_CTRL, ctrl);
    slot_apply_pv(s); /* pinned or not: the speed the PV sees */
}

static void apply_rate_pitch(int s) {
    const struct slot* sl = &g_slots[s];
    const struct sample* smp = cur_sample(s);
    if (!smp)
        return;
    slot_apply_pv(s); /* Paulstretch as the playhead slows follows the speed */
    const int64_t srf = sr_factor_q24(smp);
    const int64_t t24 = slot_tempo_ratio_q24(s);
    const int64_t r24 = ((int64_t)sl->rate_q16 * t24) >> 16;
    eng_slot_write(s, SMP_R_PHASOR_INC, (uint32_t)clampi((r24 * srf) >> 24, -0x7F000000LL, 0x7F000000LL));
    /* the background (bgAdvance) runs in real time at the file's own speed: no tempo, no rate */
    eng_slot_write(s, SMP_R_BG_INC, (uint32_t)clampi(srf, 0, 0x7F000000LL));
    eng_slot_write(s, SMP_R_PITCH,
                   (uint32_t)clampi(((int64_t)sl->pitch_q16 * srf) >> 16, -0x7F000000LL, 0x7F000000LL));
}

static void apply_env(int s) {
    const struct slot* sl = &g_slots[s];
    uint64_t n;
    if (sl->env_abs)
        n = seconds_to_samples(sl->env_sec_q16);
    else
        n = ((uint64_t)(uint32_t)clampi(sl->env_bars_q16, 0, 64 << 16) * bar_samples_q16()) >> 32;
    eng_slot_write(s, SMP_R_ENV_DUR, (uint32_t)clampi((int64_t)n, 48, 0xFFFFFF));
}

void slot_apply_grain(int s) {
    const struct slot* sl = &g_slots[s];
    const struct sample* smp = cur_sample(s);
    /* winInc = 2^32 / grain samples (Q16 samples for precision), clip [1, 2^32-1] */
    const uint64_t gs_q16 = ((uint64_t)clampi(sl->graindur_q16, 1, 0x7FFFFFFF) * eng_fs_q16()) >> 16;
    uint64_t wi = gs_q16 ? (1ull << 48) / gs_q16 : 0xFFFFFFFFull;
    if (wi < 1)
        wi = 1;
    if (wi > 0xFFFFFFFFull)
        wi = 0xFFFFFFFFull;
    const int32_t ov = clampi(sl->overlap_q16, 0, 16 * 65536);
    eng_slot_write(s, SMP_R_WIN_INC, (uint32_t)wi);
    eng_slot_write(s, SMP_R_OVERLAP, (uint32_t)ov << 8);
    eng_slot_write(s, SMP_R_AMP_TARGET, (uint32_t)((1ull << 32) / (uint32_t)(ov > 65536 ? ov : 65536)));
    eng_slot_write(s, SMP_R_PROB, (uint32_t)clampi(sl->prob_q16, 0, 65536));
    eng_slot_write(s, SMP_R_SEPARATION, (uint32_t)clampi(sl->separation_q16, 0, 65535));
    eng_slot_write(s, SMP_R_RANDPITCH, (uint32_t)clampi(sl->randompitch_q16 >> 4, -16384, 16384) & 0xFFFF);
    eng_slot_write(s, SMP_R_MAX_GRAINS, (uint32_t)clampi(sl->max_grains, 1, 32));
    if (smp)
        eng_slot_write(s, SMP_R_RANDPOS,
                       (uint32_t)(((uint64_t)clampi(sl->randpos_q16, 0, 65536) * smp->frames) >> 16));
    slot_apply_pv(s); /* overlap and grainDur on the PV */
}

/* the gate level's step per sample (full = 2^24) for a ramp of t seconds (Q16); up to 1 ms the
   engine's own 1 ms step (1366 << 8, as before attack / release) */
static uint32_t gate_step(int32_t t_q16) {
    if (t_q16 <= 66)
        return 1366u << 8;
    const uint64_t d = (uint64_t)(t_q16 > 10 * 65536 ? 10 * 65536 : t_q16) * eng_fs_q16(); /* samples, Q32 */
    const uint64_t st = ((1ull << 56) + d - 1) / d;
    return (uint32_t)(st < 1 ? 1 : st > (1366u << 8) ? (1366u << 8) : st);
}

void slot_apply_output(int s) {
    const struct slot* sl = &g_slots[s];
    const int64_t gain = ((int64_t)sl->amp_q16 * sl->vol_q16) >> 16; /* amp x MIDI volume */
    eng_slot_write(s, SMP_R_AMP, (uint32_t)clampi((int32_t)(gain >> 4), 0, 65535));
    slot_apply_pv(s); /* PV_AMP after AMP (writing AMP set it to AMP) */
    eng_slot_write(s, SMP_R_ALGO_AMP, (uint32_t)clampi(sl->algo_q16 >> 1, 0, 32768));
    eng_slot_write(s, SMP_R_OUT, sl->out == 0 ? 1u : sl->out == 1 ? 2u : 3u);
    eng_slot_write(s, SMP_R_FX_SEND, (uint32_t)clampi(sl->fxsend_q16 >> 4, 0, 8192)); /* u4.12, <= 2 */
    eng_slot_write(s, SMP_R_ATTACK, gate_step(sl->attack_q16));
    eng_slot_write(s, SMP_R_RELEASE, gate_step(sl->release_q16));
}

void slot_apply_tempo(int s) {
    apply_rate_pitch(s);
    apply_env(s);
}

static uint32_t pos_reg(const struct slot* sl, const struct sample* smp) {
    const uint32_t p = (uint32_t)(((uint64_t)(sl->pos_q30 & 0x3FFFFFFF) * smp->frames) >> 22); /* u24.8 */
    if (!sl->bg_advance)
        return p;
    return (uint32_t)(((uint64_t)p + sl->bg_off) % ((uint64_t)smp->frames << 8)); /* + background's start */
}

/* bgAdvance: the background restarts from 0 at the file's own speed and bg_off holds the
   file's playhead at this moment (time since Start * bufSR, mod its length), so POS +
   background is always pos + that playhead, also across buffer switches. */
static void bg_restart(int s, const struct sample* smp) {
    const uint64_t t = (uint32_t)(eng_status(SMP_SG_SAMPLES) - g_bg_t0);
    g_slots[s].bg_off = (uint32_t)(((t * sr_factor_q24(smp)) >> 16) % ((uint64_t)smp->frames << 8));
    eng_slot_write(s, SMP_R_STROBE, SMP_STROBE_BG_RESET);
}

/* Writes the new buffer; moves the playhead to the same sixteenth of the bar. */
static void apply_buffer(int s, const struct sample* old) {
    const struct slot* sl = &g_slots[s];
    const struct sample* smp = cur_sample(s);
    if (smp) {
        const uint32_t base = samples_base(slot_lib(s), sl->bank, sl->buf);
        if (base != g_last_base[s]) {
            uint32_t seek = NOT_RESIDENT;
            if (old && !sl->pos_pin) {
                /* phasor (u24.8 samples) -> sixteenth position in the old loop, modulo the
                   new loop's length in sixteenths -> samples in the new loop */
                const uint64_t ph8 = eng_status((unsigned)(s * 8 + SMP_S_PHASOR));
                const uint64_t frac32 = (ph8 << 24) / old->frames;      /* Q32 of loop   */
                const uint64_t n16o = sixteenths_of(old), n16n = sixteenths_of(smp);
                const uint64_t p16 = (frac32 * n16o) % (n16n << 32);     /* Q32 16ths     */
                seek = (uint32_t)(((p16 / n16n) * smp->frames) >> 24);   /* u24.8 samples */
            }
            eng_slot_write(s, SMP_R_BASE, base);
            eng_slot_write(s, SMP_R_FRAMES, smp->frames);
            bg_restart(s, smp);
            if (sl->pos_pin)
                eng_slot_write(s, SMP_R_POS, pos_reg(sl, smp));
            else if (seek != NOT_RESIDENT) {
                eng_slot_write(s, SMP_R_POS, seek);
                eng_slot_write(s, SMP_R_STROBE, SMP_STROBE_SEEK);
            }
            g_last_base[s] = base;
        }
    }
    slot_apply_flags(s);
    slot_apply_tempo(s);
    slot_apply_grain(s);
}

void slot_apply_algo(int s) {
    const struct slot* sl = &g_slots[s];
    /* the PV with Paulstretch: algo 2 (as the playhead slows) or 3; Paulstretch has no transients */
    const uint32_t a = !sl->algo ? SMP_ALGO_GRAIN : sl->paul == 1 ? SMP_ALGO_PV_PAUL : sl->paul == 2 ? SMP_ALGO_PAUL : SMP_ALGO_PV;
    eng_slot_write(s, SMP_R_ALGO, a | (sl->pv_transient && a != SMP_ALGO_PAUL ? 0 : SMP_ALGO_NO_TRANSIENT));
    slot_apply_pv(s);
}

static uint32_t isqrt_u64(uint64_t v) {
    uint64_t r = 0, b = 1ull << 62;
    while (b > v)
        b >>= 2;
    for (; b; b >>= 2)
        if (v >= r + b) {
            v -= r + b;
            r = (r >> 1) + b;
        } else
            r >>= 1;
    return (uint32_t)r;
}

/* The grain knobs on the phase vocoder (and Paulstretch), relative to the voice's defaults so
   that at the defaults the PV is the plain one, bit for bit: overlap 4 is its own hop of 512
   (any other: 2048 / overlap, 256..8192); grainDur 40 ms or more keeps the whole 85 ms analysis
   window, shorter shrinks it in proportion; prob, separation, randPos and randomPitch reach the PV
   grains in the engine (SMP_R_PROB .. RANDPITCH as written). Paulstretch: the share of random
   phase (all of it when on; as the playhead slows, from none at 0.25x to all at 0.05x). The level
   put back by PV_AMP: random-phase grains add in power (1.63 at all of it, from the synthesis
   window), the hop (up to 2x for sparse grains), the shorter window (its square root). */
void slot_apply_pv(int s) {
    const struct slot* sl = &g_slots[s];
    const int32_t ov = clampi(sl->overlap_q16, 0, 16 * 65536);
    const uint32_t hop = ov >= 8 * 65536 ? 256u : ov <= 16384 ? 8192u
                       : (uint32_t)clampi((int32_t)((2048ll * 65536 + ov / 2) / ov), 256, 8192);
    uint32_t winc = 0, wlen = 4096;
    if (sl->graindur_q16 < 2621) { /* below 40 ms: a Hann over 4096 x grainDur / 40 ms samples */
        wlen = (uint32_t)clampi((int32_t)((4096ll * (sl->graindur_q16 < 0 ? 0 : sl->graindur_q16)) / 2621), 64, 4095);
        winc = (uint32_t)((1ull << 32) / wlen);
    }
    uint32_t share = 0;
    if (sl->algo && sl->paul == 2)
        share = 65536;
    else if (sl->algo && sl->paul == 1) { /* the playhead's speed (rate at the tempo; 0 pinned, 1 bgAdvance) */
        int64_t v;
        if (sl->pos_pin)
            v = sl->bg_advance ? 65536 : 0;
        else
            v = ((int64_t)sl->rate_q16 * slot_tempo_ratio_q24(s)) >> 24;
        if (v < 0)
            v = -v;
        share = v >= 16384 ? 0 : v <= 3277 ? 65536 : (uint32_t)(((16384 - v) * 65536) / (16384 - 3277));
    }
    /* the level: Paulstretch 1 + 0.63 share, the hop min(2, hop / 512), the window sqrt(4096 / len) */
    uint64_t g = 65536 + ((41288ull * share) >> 16);
    if (hop != 512)
        g = (g * (hop >= 1024 ? 131072u : hop * 128u)) >> 16;
    if (winc)
        g = (g * isqrt_u64((4096ull << 32) / wlen)) >> 16;
    const int64_t amp = ((int64_t)sl->amp_q16 * sl->vol_q16) >> 16;
    const int32_t a12 = clampi((int32_t)(amp >> 4), 0, 65535); /* AMP as slot_apply_output writes it */
    eng_slot_write(s, SMP_R_PV_HOP, hop);
    eng_slot_write(s, SMP_R_PV_SHARE, share);
    eng_slot_write(s, SMP_R_PV_WIN, winc);
    eng_slot_write(s, SMP_R_PV_AMP, (uint32_t)clampi((int32_t)(((int64_t)a12 * (int64_t)g) >> 16), 0, 65535));
}

void slot_apply(int s) {
    apply_buffer(s, 0);
    slot_apply_output(s);
    slot_apply_algo(s);
}

/* Switches to the wanted buffer if it is in SDRAM. Returns 1 when playing it. */
static int try_switch(int s) {
    struct slot* sl = &g_slots[s];
    if (sl->want_bank == sl->bank && sl->want_buf == sl->buf)
        return 1;
    if (samples_base(slot_lib(s), sl->want_bank, sl->want_buf) == NOT_RESIDENT)
        return 0;
    const struct sample* old = cur_sample(s);
    if (old && sl->bank != sl->want_bank) {
        /* grains started before the switch still read the old bank for <= grainDur */
        uint32_t ms = (uint32_t)(((uint64_t)(uint32_t)sl->graindur_q16 * 1000) >> 16) + 50;
        samples_hold(slot_lib(s), sl->bank, ms > 1100 ? 1100 : ms);
    }
    sl->bank = sl->want_bank;
    sl->buf = sl->want_buf;
    apply_buffer(s, old);
    return 1;
}

void slot_select(int s, int idx) {
    struct slot* sl = &g_slots[s];
    sl->cc1 = idx;
    if (sl->want_bank < 0)
        sl->want_bank = 0;
    sl->want_buf = wrap(idx, bank_count(s, sl->want_bank));
    if (sl->want_buf < 0)
        return;
    samples_want(slot_lib(s), sl->want_bank, sl->want_buf, 1);
    try_switch(s);
}

void slot_select_bank(int s, int bank) {
    struct slot* sl = &g_slots[s];
    sl->want_bank = wrap(bank, g_libs[slot_lib(s)].nbanks);
    if (sl->want_bank < 0)
        return;
    sl->want_buf = wrap(sl->cc1, bank_count(s, sl->want_bank));
    samples_want(slot_lib(s), sl->want_bank, sl->want_buf, 1);
    try_switch(s);
}

void slots_service(void) {
    int busy = 0;
    for (int s = 0; s < NUM_SLOTS; ++s) {
        struct slot* sl = &g_slots[s];
        if (sl->want_buf < 0 || try_switch(s))
            continue;
        samples_want(slot_lib(s), sl->want_bank, sl->want_buf, 1);
        busy = 1;
    }
    if (busy)
        return;
    /* idle: finish the playing banks, then prefetch the next bank of each slot */
    for (int s = 0; s < NUM_SLOTS; ++s)
        if (g_slots[s].bank >= 0)
            samples_want(slot_lib(s), g_slots[s].bank, -1, 0);
    for (int s = 0; s < NUM_SLOTS; ++s)
        if (g_slots[s].bank >= 0 && g_libs[slot_lib(s)].nbanks > 1)
            samples_want(slot_lib(s), wrap(g_slots[s].bank + 1, g_libs[slot_lib(s)].nbanks), -1, 0);
}

void slot_set_pos(int s, int32_t pos_q30) {
    struct slot* sl = &g_slots[s];
    const struct sample* smp = cur_sample(s);
    if (pos_q30 < 0) { /* BufGrainPlay pos = -1: continue from wherever the playhead is */
        sl->pos_pin = 0;
    } else {
        sl->pos_q30 = (uint32_t)pos_q30 & 0x3FFFFFFF;
        sl->pos_pin = 1;
        if (smp)
            eng_slot_write(s, SMP_R_POS, pos_reg(sl, smp));
    }
    slot_apply_flags(s);
}

void slot_set_bg_advance(int s, int on) {
    struct slot* sl = &g_slots[s];
    const struct sample* smp = cur_sample(s);
    sl->bg_advance = !!on;
    if (sl->pos_pin && smp) /* a pinned position gains / drops the file's playhead now */
        eng_slot_write(s, SMP_R_POS, pos_reg(sl, smp));
    slot_apply_flags(s);
}

void slots_transport_start(void) {
    g_bg_t0 = eng_status(SMP_SG_SAMPLES);
    for (int s = 0; s < NUM_SLOTS; ++s) {
        struct slot* sl = &g_slots[s];
        const struct sample* smp = cur_sample(s);
        sl->bg_off = 0;
        eng_slot_write(s, SMP_R_STROBE, SMP_STROBE_BG_RESET);
        if (sl->pos_pin && smp)
            eng_slot_write(s, SMP_R_POS, pos_reg(sl, smp));
    }
}

void slot_trig(int s) {
    const struct slot* sl = &g_slots[s];
    const struct sample* smp = cur_sample(s);
    if (!smp)
        return;
    const uint32_t pr = pos_reg(sl, smp);
    eng_slot_write(s, SMP_R_POS, pr);
    eng_slot_write(s, SMP_R_REPEATS, (uint32_t)clampi(sl->repeats, 0, 126));
    eng_slot_write(s, SMP_R_INTERVAL, (uint32_t)clampi(seconds_to_samples(sl->interval_q16), 1, 12000));
    eng_slot_write(s, SMP_R_STROBE, SMP_STROBE_TRIG); /* strobe last: params land first */
    if (smp->frames) /* the E16's views: where the note starts (u24.8 frames -> Q30 of the sample) */
        e16_voice_trig(s, (uint32_t)(((uint64_t)pr << 22) / smp->frames), sl->rate_q16 < 0);
}

static int32_t fmod_i(int32_t a, int32_t n) {
    const int32_t m = a % n;
    return m < 0 ? m + n : m; /* SC % is a floored modulo */
}

/* note -> start position. noteMode 0: notes 0..127 spread over the sample (0 = the first
   frame, 127 = the last); 1: note k = transient k mod n (note 0 = the first); 2: the note's
   position moved to the nearest transient within half a 16th. Without transients (or not
   analysed yet) every mode is 0. */
void slot_note_on(int s, int note, int repeats) {
    struct slot* sl = &g_slots[s];
    const struct sample* smp = cur_sample(s);
    const int32_t k = clampi(note, 0, 127);
    if (smp && smp->frames) {
        uint32_t p = (uint32_t)(((uint64_t)k * (smp->frames - 1)) / 127);
        const uint32_t* tp;
        const int nt = sl->note_mode ? samples_transients(smp, &tp) : -1;
        if (nt > 0) {
            if (sl->note_mode == 1) {
                p = tp[fmod_i(note, nt)];
            } else {
                const uint32_t g = p;
                uint32_t best = smp->frames / (2 * slot_sixteenths(s)) + 1;
                for (int i = 0; i < nt; ++i) {
                    const uint32_t d = tp[i] > g ? tp[i] - g : g - tp[i];
                    if (d < best) {
                        best = d;
                        p = tp[i];
                    }
                }
            }
        }
        sl->pos_q30 = (uint32_t)(((uint64_t)p << 30) / smp->frames);
    } else {
        sl->pos_q30 = (uint32_t)(((uint64_t)k * 0x3FFFFFFF) / 127);
    }
    if (repeats >= 0)
        sl->repeats = repeats;
    if (sl->pos_pin) { /* as in SC: Latch(pos, trig), the playhead runs from there */
        sl->pos_pin = 0;
        slot_apply_flags(s);
    }
    slot_apply_tempo(s); /* the tempo, on every note */
    slot_trig(s);
}

/* Note-off ends the gate (1 ms ramp): the gate length / envHold is the longest a note
   plays, the note's own length can cut it shorter. */
void slot_note_off(int s) { eng_slot_write(s, SMP_R_STROBE, SMP_STROBE_GATE_OFF); }

void set_global_bpm(uint32_t bpm_milli) {
    if (bpm_milli < 20000)
        bpm_milli = 20000;
    if (bpm_milli > 400000)
        bpm_milli = 400000;
    g_bpm_milli = bpm_milli;
    /* beat phasor: bpm/60/fs beats per sample, u0.32 */
    const uint64_t inc = (((uint64_t)bpm_milli << 32) * ENGINE_CYCLES_PER_SAMPLE) / ((uint64_t)60000 * AUDIO_CLK_FREQ);
    eng_write(SMP_ADDR(SMP_GLOBAL_SLOT, SMP_G_BEAT_INC), (uint32_t)inc);
    for (int s = 0; s < NUM_SLOTS; ++s)
        slot_apply_tempo(s);
    synth_bpm(bpm_milli); /* synced LFOs */
}
