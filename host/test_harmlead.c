/* harmLead (fw/synth_ctl.c lead_solve) on the PC: offset mode's MIDI notes moved to the nearest
 * tones of the harmony generator's chord. The textbook moves from a held C E G (I -> IV, I -> V,
 * I -> ii without the parallel fifth), a chord arriving note by note, chromatic input (scaleMap
 * off), a six-note scale, harmOctave, and harmLead off as before.
 *
 *   gcc -O2 -Wall -Iinclude -Ifw host/test_harmlead.c fw/synth_ctl.c fw/synth_filt_ctl.c fw/scales.c -lm \
 *       -o build/test_harmlead && build/test_harmlead
 */
#include <stdio.h>
#include <string.h>

#include "../fw/scales.h"
#include "../fw/synth_ctl.h"
#include "../include/synth_params.h"

static int fails;
static void check(int ok, const char* what) {
    printf("  %-66s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok)
        ++fails;
}

static void wr(uint32_t a, uint32_t d) { (void)a, (void)d; }
static struct sy_state S;

static void set(int p, double v) { sy_set_natural(&S, p, (int32_t)(v * 65536)); }
static void tick(int n) {
    while (n-- > 0)
        sy_tick(&S);
}
static void all_off(void) {
    for (int i = 0; i < SY_VOICES; ++i)
        if (S.v[i].active && S.v[i].gate)
            sy_note_off(&S, S.v[i].note, 0);
    tick(400); /* releases end, the voices come free */
}
/* the sounding pitches (MIDI, 12-TET) of the held notes, low to high */
static int held(int* out) {
    int n = 0;
    for (int i = 0; i < SY_VOICES; ++i)
        if (S.v[i].active && S.v[i].gate)
            out[n++] = (S.v[i].target + 32768) >> 16;
    for (int i = 1; i < n; ++i)
        for (int j = i; j > 0 && out[j] < out[j - 1]; --j) {
            const int t = out[j];
            out[j] = out[j - 1], out[j - 1] = t;
        }
    return n;
}
static int is(int a, int b, int c) {
    int p[SY_VOICES];
    const int n = held(p);
    printf("    -> %d %d %d (want %d %d %d)\n", n > 0 ? p[0] : -1, n > 1 ? p[1] : -1, n > 2 ? p[2] : -1, a, b, c);
    return n == 3 && p[0] == a && p[1] == b && p[2] == c;
}
static void chord(int a, int b, int c) { /* one chord: the notes a sample apart, as from MIDI */
    sy_note_on(&S, a, 100, 0);
    sy_note_on(&S, b, 100, 0);
    sy_note_on(&S, c, 100, 0);
    tick(10);
}
static void reset(int scale, int map, int lead) {
    sy_init(&S, 48000u << 16, wr);
    set(SP_SCALE, scale);
    set(SP_SCALEMAP, map);
    set(SP_HARMONY, 2);
    set(SP_HARMLEAD, lead);
    set(SP_PORTA, 0);
}

int main(void) {
    scales_init();
    /* scaleMap on, C major: keys 60 62 64 are the degrees 0 2 4 (C E G) */
    printf("C major, scale map, the Machinedrum holding C E G:\n");
    reset(0, 1, 1);
    chord(60, 62, 64);
    check(is(60, 64, 67), "I: C E G stay");
    sy_set_harm_offset(&S, 3);
    check(is(60, 65, 69), "I -> IV, held: C stays, E -> F, G -> A");
    sy_set_harm_offset(&S, 4);
    check(is(59, 62, 67), "IV -> V, held: G stays, the others to B D");
    sy_set_harm_offset(&S, 0);
    check(is(60, 64, 67), "V -> I, held: back to C E G");
    sy_set_harm_offset(&S, 1);
    check(is(57, 62, 65), "I -> ii: A D F (the bass down), not D F A (parallel fifths)");
    all_off();

    printf("chords played again after each step (the last chord's notes remembered):\n");
    sy_set_harm_offset(&S, 0);
    chord(60, 62, 64);
    all_off();
    sy_set_harm_offset(&S, 4);
    chord(60, 62, 64);
    check(is(59, 62, 67), "I then V: B D G");
    all_off();
    sy_set_harm_offset(&S, 5);
    chord(60, 62, 64);
    {
        int p[3];
        held(p);
        check(p[0] != p[1] && p[1] != p[2], "vi: three different notes");
    }
    all_off();

    printf("the notes of a chord a tick (1.3 ms) apart, I then ii:\n");
    sy_set_harm_offset(&S, 0);
    chord(60, 62, 64);
    all_off();
    sy_set_harm_offset(&S, 1);
    sy_note_on(&S, 60, 100, 0);
    tick(1);
    sy_note_on(&S, 62, 100, 0);
    tick(1);
    sy_note_on(&S, 64, 100, 0);
    tick(10);
    check(is(57, 62, 65), "A D F: the first note moved again when the others came");
    all_off();

    printf("a note at a time (each alone): the nearest tone of the chord:\n");
    sy_set_harm_offset(&S, 0);
    static const int key[7] = {60, 61, 62, 63, 64, 65, 66};
    int ok = 1;
    for (int k = 0; k < 7; ++k) {
        sy_note_on(&S, key[k], 100, 0);
        tick(10);
        int p[3];
        const int n = held(p);
        const int pc = ((p[0] - 60) % 12 + 12) % 12;
        printf("    degree %d -> %d\n", k, p[0]);
        ok &= n == 1 && (pc == 0 || pc == 4 || pc == 7);
        sy_note_off(&S, key[k], 0);
        tick(400);
    }
    check(ok, "every note a tone of C E G");

    printf("close notes (C D E) take different tones:\n");
    chord(60, 61, 62);
    {
        int p[3];
        held(p);
        printf("    -> %d %d %d\n", p[0], p[1], p[2]);
        check(p[0] != p[1] && p[1] != p[2], "three different notes");
    }
    all_off();

    printf("harmOctave 1:\n");
    set(SP_HARMOCTAVE, 1);
    chord(60, 62, 64);
    check(is(72, 76, 79), "an octave up");
    set(SP_HARMOCTAVE, 0);
    check(is(60, 64, 67), "and back, held");
    all_off();

    printf("scale map off (MIDI notes as they are), C major:\n");
    reset(0, 0, 1);
    chord(60, 64, 67);
    check(is(60, 64, 67), "I: C E G stay");
    sy_set_harm_offset(&S, 4);
    check(is(59, 62, 67), "I -> V: B D G");
    all_off();
    chord(61, 63, 66); /* C# D# F#: between the degrees */
    {
        int p[3];
        held(p);
        int in_v = 1;
        for (int i = 0; i < 3; ++i) {
            const int pc = ((p[i] - 60) % 12 + 12) % 12;
            in_v &= pc == 7 || pc == 11 || pc == 2;
        }
        printf("    -> %d %d %d\n", p[0], p[1], p[2]);
        check(in_v && p[0] != p[1] && p[1] != p[2], "notes outside the key land on G B D");
    }
    all_off();

    printf("hexAeolian (six degrees: two triads, C F Ab and Eb G Bb):\n");
    reset(scales_count() > 70 ? 70 : 0, 1, 1);
    {
        int sc = -1;
        for (int i = 0; i < scales_count(); ++i)
            if (!strcmp(scale_name(i), "hexAeolian"))
                sc = i;
        set(SP_SCALE, sc);
        chord(60, 62, 64);
        int p[3];
        held(p);
        printf("    I -> %d %d %d\n", p[0], p[1], p[2]);
        int a = 1;
        for (int i = 0; i < 3; ++i) {
            const int pc = ((p[i] - 60) % 12 + 12) % 12;
            a &= pc == 0 || pc == 5 || pc == 8;
        }
        sy_set_harm_offset(&S, 4); /* V: degrees 4 0 2, the same three notes */
        int q[3];
        held(q);
        printf("    V -> %d %d %d\n", q[0], q[1], q[2]);
        check(a && !memcmp(p, q, sizeof(p)), "I and V: the same notes (C F Ab)");
        sy_set_harm_offset(&S, 1);
        held(q);
        printf("    ii -> %d %d %d\n", q[0], q[1], q[2]);
        int b = 1;
        for (int i = 0; i < 3; ++i) {
            const int pc = ((q[i] - 60) % 12 + 12) % 12;
            b &= pc == 3 || pc == 7 || pc == 10;
        }
        check(b, "ii: Eb G Bb");
    }
    all_off();

    printf("harmLead off: the whole chord moves by the root, as before:\n");
    reset(0, 1, 0);
    chord(60, 62, 64);
    sy_set_harm_offset(&S, 1);
    check(is(62, 65, 69), "ii: D F A");
    set(SP_HARMLEAD, 1);
    check(is(62, 65, 69), "harmLead on while held: D F A (already ii's tones)");
    sy_set_harm_offset(&S, 4);
    check(is(59, 62, 67), "then V: B D G");

    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails != 0;
}
