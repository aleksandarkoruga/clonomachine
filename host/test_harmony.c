/* The harmony generator (esp/harmony/harmony.c) on the PC: the function chain keeps the rules,
 * phrases end in cadences, the voicing avoids parallels where it can, and the note events from
 * the ticks are balanced. Prints a few phrases.
 *
 *   gcc -O2 -Wall -Iinclude host/test_harmony.c esp/harmony/harmony.c fw/scales.c -lm -o test_harmony && ./test_harmony
 */
#include <stdio.h>
#include <string.h>

#include "../esp/harmony/harmony.h"
#include "../fw/scales.h"
#include "../include/synth_params.h"

static int fails;
static void check(int ok, const char* what) {
    printf("  %-60s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok)
        ++fails;
}

static void param(struct harmony* h, int p, double v) {
    struct smp_event e = {EV_SYN_PARAM, 0, (uint8_t)p, 0, (int32_t)(v * 65536)};
    harm_rx(h, &e);
}

int main(void) {
    static struct harmony h;
    harm_init(&h, 12345);
    param(&h, SP_HARMPHRASE, 8);
    /* the chain: 4000 steps */
    static const char* const allowed[8] = {"", "1234567", "2457", "234567", "457", "1567", "24567", "136"};
    int bad = 0, cad_ok = 0, cad_n = 0, par = 0, steps = 4000, forbidden = 0;
    int notone = 0, bent = 0, order = 0, uleap = 0, bleap = 0;
    int prev = 1;
    h.fresh = 1;
    harm_step(&h);
    int pc[3];
    memcpy(pc, h.chord, sizeof(pc));
    printf("phrases (functions, chords as degrees):\n");
    for (int i = 0; i < steps; ++i) {
        const int pos = h.pos;
        harm_step(&h);
        const int f = h.func;
        const int cadence_step = pos == h.phrase - 1 || pos == h.phrase - 2;
        if (!strchr(allowed[prev], '0' + f) && !(cadence_step && (f == 5 || f == 1 || f == 6)))
            ++bad;
        if ((prev == 3 && f == 1) || (prev == 4 && f == 2) || (prev == 6 && (f == 1 || f == 3)) ||
            (prev == 2 && f == 1) || (prev == 4 && f == 1))
            ++forbidden;
        if (pos == h.phrase - 1) {
            ++cad_n;
            cad_ok += f == 1 || f == 6 || f == 5;
        }
        /* real parallel fifths / octaves (C major semitones, both voices moving the same way) */
        for (int a = 0, hit = 0; a < 2 && !hit; ++a)
            for (int b = a + 1; b < 3 && !hit; ++b) {
                const int ma = h.chord[a] - pc[a], mb = h.chord[b] - pc[b];
                int x = scale_semis12(0, pc[a]) - scale_semis12(0, pc[b]), y = scale_semis12(0, h.chord[a]) - scale_semis12(0, h.chord[b]);
                x = (x < 0 ? -x : x) % 12, y = (y < 0 ? -y : y) % 12;
                if (ma && mb && (ma > 0) == (mb > 0) && x == y && (x == 7 || x == 0))
                    ++par, hit = 1;
            }
        /* the bass a tone of the chord, the voices in order, no leaps beyond an octave above or
           a fifth in the bass */
        const int bpc = ((h.chord[0] % 7) + 7) % 7, r = f - 1;
        if (bpc != r && bpc != (r + 2) % 7 && bpc != (r + 4) % 7)
            ++notone;
        bent += h.bent;
        order += !(h.chord[0] < h.chord[1] && h.chord[1] < h.chord[2]);
        for (int v = 1; v < 3; ++v)
            uleap += (h.chord[v] - pc[v] > 7 || pc[v] - h.chord[v] > 7);
        bleap += (h.chord[0] - pc[0] > 4 || pc[0] - h.chord[0] > 4);
        memcpy(pc, h.chord, sizeof(pc));
        if (i < 24) {
            printf("%d[%d %d %d] ", f, h.chord[0], h.chord[1], h.chord[2]);
            if (pos == h.phrase - 1)
                printf("|\n");
        }
        prev = f;
    }
    printf("\n%d steps: %d off the chain, %d forbidden, cadences %d of %d phrase ends, %d with parallel "
           "fifths / octaves, melody %d notes\n", steps, bad, forbidden, cad_ok, cad_n, par, h.mlen);
    printf("bass: %d off the chord, %d bent from the melody; %d out of order, %d upper leaps > octave, "
           "%d bass leaps > fifth\n", notone, bent, order, uleap, bleap);
    check(bad == 0, "every step follows the chain (or is a cadence)");
    check(forbidden == 0, "never 3-1, 4-2, 6-1, 6-3, 2-1, 4-1");
    check(cad_ok == cad_n, "every phrase ends in a cadence (1, 6 or 5)");
    check(par < steps / 100, "parallel fifths / octaves under 1 % (only where unavoidable)");
    check(notone == 0, "the bass is always the chord's root, third or fifth");
    check(bent < steps / 2, "the bass follows the melody most of the time");
    check(order < steps / 100 && uleap < steps / 100, "voices in order, the upper ones never leap an octave");
    check(bleap < steps / 10, "the bass moves by a fifth at most, nearly always");

    /* ticks: a bar per chord, notes balanced, at most three sounding */
    harm_init(&h, 777);
    param(&h, SP_HARMONY, 1);
    struct smp_event st = {EV_START, 0, 0, 0, 0};
    harm_rx(&h, &st);
    int sounding[128] = {0}, ons = 0, offs = 0, maxs = 0, nows = 0, frames = 0;
    for (uint32_t s = 0; s < 32 * 64; ++s) { /* 64 bars of 32nds */
        struct smp_event t = {EV_TICK, 0, 1, 0, (int32_t)s};
        harm_rx(&h, &t);
        struct harm_frame f;
        while (harm_pop(&h, &f)) {
            ++frames;
            for (int k = 0; k < f.n; ++k) {
                const struct smp_event* e = &f.ev[k];
                if (e->type != EV_SYN_NOTE)
                    continue;
                if (e->b) {
                    ++ons;
                    nows += !sounding[e->a]++;
                } else {
                    ++offs;
                    if (sounding[e->a])
                        nows -= !--sounding[e->a];
                }
            }
            if (nows > maxs)
                maxs = nows;
        }
    }
    struct smp_event sp = {EV_SYN_PARAM, 0, SP_HARMONY, 0, 0};
    harm_rx(&h, &sp);
    struct harm_frame f;
    while (harm_pop(&h, &f))
        for (int k = 0; k < f.n; ++k)
            if (!f.ev[k].b && sounding[f.ev[k].a])
                nows -= !--sounding[f.ev[k].a], ++offs;
    printf("ticks: %d frames, %d note ons, %d offs, at most %d sounding, %d left after off\n", frames, ons, offs,
           maxs, nows);
    check(ons > 20 && maxs <= 3, "chords play, never more than three notes");
    check(nows == 0, "turning it off silences every note");

    /* offset mode on the beat: the next chord's offset goes out a step ahead with its 32nd; the
       FPGA (simulated) applies it on that tick */
    harm_init(&h, 4242);
    param(&h, SP_HARMSEED, 3);
    param(&h, SP_HARMONY, 2);
    harm_rx(&h, &st);
    {
        int applied = 0, pend = 0, pend_ofs = 0, now_n = 0, late = 0, notes = 0, out_of_range = 0, distinct = 0;
        uint32_t pend_at = 0, last_at = 0;
        int bad_grid = 0, seen[16] = {0};
        for (uint32_t s = 0; s < 32 * 32; ++s) {
            if (pend && (int32_t)(s - pend_at) >= 0) { /* the FPGA's tick: before the ESP sees it */
                if (s != pend_at)
                    ++late;
                applied = pend_ofs, pend = 0;
            }
            struct smp_event t = {EV_TICK, 0, 1, 0, (int32_t)s};
            harm_rx(&h, &t);
            struct harm_frame f;
            while (harm_pop(&h, &f))
                for (int k = 0; k < f.n; ++k) {
                    const struct smp_event* e = &f.ev[k];
                    if (e->type == EV_SYN_NOTE) {
                        ++notes;
                        continue;
                    }
                    if (e->type != EV_SYN_HOFS)
                        continue;
                    const int o = (int)e->a - 64;
                    if (o <= -7 || o >= 7)
                        ++out_of_range;
                    if (!e->b)
                        applied = o, ++now_n;
                    else {
                        if ((uint32_t)e->value % 32 || (last_at && (uint32_t)e->value != last_at + 32) ||
                            (int32_t)((uint32_t)e->value - s) <= 0)
                            ++bad_grid;
                        last_at = pend_at = (uint32_t)e->value, pend_ofs = o, pend = 1;
                    }
                }
            if (!seen[applied + 8]++)
                ++distinct;
        }
        printf("offset mode, beat: %lu chords, %d sent now, %d applied late, %d off the grid, %d out of range, "
               "%d distinct offsets, %d notes\n", (unsigned long)h.chords, now_n, late, bad_grid, out_of_range,
               distinct, notes);
        check(now_n == 1 && late == 0 && bad_grid == 0, "the first chord now, then each one ahead on its bar");
        check(out_of_range == 0 && distinct >= 3, "offsets within an octave of the root, the chords move");
        check(notes == 0, "offset mode plays no notes itself");
    }

    /* offset mode on trigs (harmTrig 1): a pending offset is out before every trig */
    harm_init(&h, 99);
    param(&h, SP_HARMSEED, 7);
    param(&h, SP_HARMTRIG, 1);
    param(&h, SP_HARMONY, 2);
    {
        int pend = 0, pend_ofs = 0, missing = 0, applied = 0, distinct = 0, seen[16] = {0}, trigs = 0;
        struct harm_frame f;
        while (harm_pop(&h, &f)) /* what turning it on sent: the first chord, waiting for a trig */
            for (int k = 0; k < f.n; ++k)
                if (f.ev[k].type == EV_SYN_HOFS && f.ev[k].b)
                    pend_ofs = (int)f.ev[k].a - 64, pend = 1;
        for (uint32_t s = 0; s < 32 * 16; ++s) {
            if (s % 8 == 0) { /* a kick every beat: the FPGA applies, then tells the ESP */
                ++trigs;
                if (pend)
                    applied = pend_ofs, pend = 0;
                else
                    ++missing;
                struct smp_event tr = {EV_SYN_TRIG, 0, 0, 0, 0};
                harm_rx(&h, &tr);
            }
            struct smp_event t = {EV_TICK, 0, 1, 0, (int32_t)s};
            harm_rx(&h, &t);
            while (harm_pop(&h, &f))
                for (int k = 0; k < f.n; ++k)
                    if (f.ev[k].type == EV_SYN_HOFS) {
                        if (f.ev[k].b)
                            pend_ofs = (int)f.ev[k].a - 64, pend = 1;
                        else
                            applied = (int)f.ev[k].a - 64;
                    }
            if (s % 8 == 0 && !seen[applied + 8]++)
                ++distinct;
        }
        /* the parameters again (the FPGA repeats them every second): nothing restarts */
        const uint32_t before = h.chords;
        const int midx = h.midx;
        param(&h, SP_HARMONY, 2);
        param(&h, SP_HARMTRIG, 1);
        param(&h, SP_HARMSEED, 7);
        printf("offset mode, trigs: %d trigs, %d without an offset ready, %d distinct offsets\n", trigs, missing,
               distinct);
        check(missing == 0 && distinct >= 3, "every trig finds the next chord's offset waiting");
        check(h.chords == before && h.midx == midx, "repeated parameters change nothing (the melody runs on)");
        while (harm_pop(&h, &f))
            ;
    }

    /* play mode on trigs with a gate: chords on the trigs, off after half the trig interval */
    harm_init(&h, 5);
    param(&h, SP_HARMTRIG, 1);
    param(&h, SP_HARMGATE, 0.5);
    param(&h, SP_HARMONY, 1);
    {
        int on_at_trig = 0, on_elsewhere = 0, off_mid = 0, trigs = 0;
        struct harm_frame f;
        for (uint32_t s = 0; s < 32 * 16; ++s) {
            struct smp_event t = {EV_TICK, 0, 0, 0, (int32_t)s}; /* stopped: trigs work anyway */
            harm_rx(&h, &t);
            if (s % 16 == 0) {
                ++trigs;
                struct smp_event tr = {EV_SYN_TRIG, 0, 0, 0, 0};
                harm_rx(&h, &tr);
            }
            while (harm_pop(&h, &f))
                for (int k = 0; k < f.n; ++k) {
                    if (f.ev[k].type != EV_SYN_NOTE)
                        continue;
                    if (f.ev[k].b)
                        (s % 16 == 0 ? ++on_at_trig : ++on_elsewhere);
                    else if (s % 16 == 8)
                        ++off_mid;
                }
        }
        printf("play mode, trigs: %d trigs, %d note ons on them, %d elsewhere, %d offs half way\n", trigs,
               on_at_trig, on_elsewhere, off_mid);
        check(on_at_trig >= 3 * (trigs - 1) && on_elsewhere == 0, "the chords strike on the trigs");
        check(off_mid >= 3 * (trigs - 2), "harmGate 0.5: off half way to the next trig");
    }
    /* the FPGA's offset on MIDI notes without scaleMap (fw/synth_ctl.c note_pitch): moved by
       scale degrees, so a C major line stays in C major on every chord */
    {
        scales_init();
        static const int maj[7] = {0, 2, 4, 5, 7, 9, 11};
        int out_of_key = 0, wrong = 0;
        for (int o = -6; o <= 6; ++o)
            for (int k = 0; k < 7; ++k)
                for (int oct = -1; oct <= 1; ++oct) {
                    const int note = 60 + 12 * oct + maj[k];
                    const int32_t p = scale_shift_q16(0, 0, 0, note << 16, o);
                    const int semi = (p + 32768) >> 16;
                    if (p & 0xFFFF)
                        ++wrong;
                    const int pcl = ((semi - 60) % 12 + 12) % 12;
                    int in = 0;
                    for (int j = 0; j < 7; ++j)
                        in |= pcl == maj[j];
                    out_of_key += !in;
                    /* exactly degree k + o */
                    if (p != scale_pitch_q16(0, 0, 0, 7 * oct + k + o))
                        ++wrong;
                }
        /* a chromatic note keeps its place between the degrees: C# up two degrees = F (E#) */
        const int32_t cs = scale_shift_q16(0, 0, 0, 61 << 16, 2);
        printf("scaleMap 0 offsets: %d of %d C-major notes out of key, %d not on the moved degree, C# + 2 -> %d\n",
               out_of_key, 13 * 7 * 3, wrong, (cs + 32768) >> 16);
        check(out_of_key == 0 && wrong == 0, "MIDI notes in the key move by degrees and stay in the key");
        check(cs == (65 << 16), "a note between degrees stays between them (C# + 2 degrees = F)");
    }
    {
        /* a chord that stays moves to its next inversion: never the same function on the same bass
           twice in a row (except a cadence on its roots); without the melody the bass walks root,
           third, fifth */
        for (int mel = 0; mel < 2; ++mel) {
            static struct harmony g;
            harm_init(&g, 777);
            param(&g, SP_HARMPHRASE, 11);
            param(&g, SP_HARMMELODY, mel);
            g.fresh = 1;
            harm_step(&g);
            int same = 0, stays = 0, walk_bad = 0;
            for (int i = 0; i < 3000; ++i) {
                const int pf = g.func, pb = g.bass_pc;
                harm_step(&g);
                if (g.func == pf && !g.cad) {
                    ++stays;
                    same += g.bass_pc == pb;
                    if (!mel) {
                        const int k = (pb - (g.func - 1) % 7 + 7) % 7; /* 0 root, 2 third, 4 fifth */
                        walk_bad += g.bass_pc != (g.func - 1 + (k + 2) % 6) % 7;
                    }
                }
            }
            printf("  %s: the chord stays %d times, %lu turned to the next inversion\n", mel ? "melody" : "no melody", stays,
                   (unsigned long)g.turns);
            check(stays > 100 && same == 0, mel ? "melody: a staying chord never keeps its bass" : "no melody: a staying chord never keeps its bass");
            if (!mel)
                check(walk_bad == 0, "no melody: the bass walks root, third, fifth, root");
        }
    }
    printf(fails ? "%d FAILED\n" : "ALL PASS\n", fails);
    return fails ? 1 : 0;
}
