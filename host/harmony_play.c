/* What the synth plays from the harmony generator, on the PC: the ESP's generator
 * (esp/harmony/harmony.c) stepped once per chord, its offset handed to the board's synth core
 * (fw/synth_ctl.c, offset mode with or without harmLead), the same MIDI chord played on every step
 * (as from the Machinedrum); prints each step's function, root, bass and the notes that sound.
 *
 *   gcc -O2 -Wall -Iinclude -Ifw host/harmony_play.c esp/harmony/harmony.c fw/synth_ctl.c \
 *       fw/synth_filt_ctl.c fw/scales.c -lm -o build/harmony_play
 *   build/harmony_play [-s scale] [-p phrase] [-e seed] [-m melody 0|1] [-o octave] [-l lead 0|1]
 *                      [-n steps] [-M scaleMap 0|1] note [note ...]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../esp/harmony/harmony.h"
#include "../fw/scales.h"
#include "../fw/synth_ctl.h"
#include "../include/synth_params.h"

static struct sy_state S;
static struct harmony H;
static void wr(uint32_t a, uint32_t d) { (void)a, (void)d; }
static void hparam(int p, double v) {
    struct smp_event e = {EV_SYN_PARAM, 0, (uint8_t)p, 0, (int32_t)(v * 65536)};
    harm_rx(&H, &e);
}
static void both(int p, double v) {
    hparam(p, v);
    sy_set_natural(&S, p, (int32_t)(v * 65536));
}
static const char* name(int midi) {
    static char b[8][16];
    static int k;
    static const char* const n[12] = {"C", "C#", "D", "Eb", "E", "F", "F#", "G", "Ab", "A", "Bb", "B"};
    char* o = b[k++ & 7];
    snprintf(o, 16, "%s%d", n[((midi % 12) + 12) % 12], midi / 12 - 1);
    return o;
}

int main(int argc, char** argv) {
    int scale = 0, phrase = 8, seed = 0, melody = 1, octave = 0, lead = 1, steps = 24, map = 1, opt;
    while ((opt = getopt(argc, argv, "s:p:e:m:o:l:n:M:")) != -1)
        switch (opt) {
        case 's': scale = atoi(optarg); break;
        case 'p': phrase = atoi(optarg); break;
        case 'e': seed = atoi(optarg); break;
        case 'm': melody = atoi(optarg); break;
        case 'o': octave = atoi(optarg); break;
        case 'l': lead = atoi(optarg); break;
        case 'n': steps = atoi(optarg); break;
        case 'M': map = atoi(optarg); break;
        default: return 2;
        }
    int notes[8], nn = 0;
    for (int i = optind; i < argc && nn < 8; ++i)
        notes[nn++] = atoi(argv[i]);
    if (!nn)
        notes[nn++] = 60;
    scales_init();
    sy_init(&S, 48000u << 16, wr);
    harm_init(&H, (uint32_t)seed);
    both(SP_SCALE, scale);
    both(SP_HARMPHRASE, phrase);
    both(SP_HARMMELODY, melody);
    both(SP_HARMSEED, seed);
    both(SP_HARMOCTAVE, octave);
    both(SP_HARMONY, 2);
    sy_set_natural(&S, SP_HARMLEAD, lead << 16);
    sy_set_natural(&S, SP_SCALEMAP, map << 16);
    sy_set_natural(&S, SP_PORTA, 0);
    printf("scale %s (%d notes), phrase %d, seed %d, melody %d, octave %d, harmLead %d; played:", scale_name(scale),
           scale_size(scale), phrase, seed, melody, octave, lead);
    for (int i = 0; i < nn; ++i)
        printf(" %d", notes[i]);
    printf("\n step pos func root bass  offset   sounding\n");
    H.fresh = 1;
    for (int st = 0; st < steps; ++st) {
        const int pos = H.pos;
        harm_step(&H);
        sy_set_harm_chord(&S, harm_offset(&H), H.bass_pc); /* as the ESP sends it (EV_SYN_HOFS) */
        for (int i = 0; i < nn; ++i)
            sy_note_on(&S, notes[i], 100, 0);
        for (int t = 0; t < 10; ++t)
            sy_tick(&S);
        int p[SY_VOICES], n = 0;
        for (int i = 0; i < SY_VOICES; ++i)
            if (S.v[i].active && S.v[i].gate)
                p[n++] = (S.v[i].target + 32768) >> 16;
        for (int i = 1; i < n; ++i)
            for (int j = i; j > 0 && p[j] < p[j - 1]; --j) {
                const int t = p[j];
                p[j] = p[j - 1], p[j - 1] = t;
            }
        printf(" %4d %3d %4d %4d %4d  %6d  ", st, pos, H.func, H.root, H.bass_pc, harm_offset(&H));
        for (int i = 0; i < n; ++i)
            printf(" %-4s", name(p[i]));
        printf("\n");
        for (int i = 0; i < nn; ++i)
            sy_note_off(&S, notes[i], 0);
        for (int t = 0; t < 400; ++t)
            sy_tick(&S);
    }
    return 0;
}
