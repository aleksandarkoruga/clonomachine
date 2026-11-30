/* The harmony generator: functional harmony for the synth's voices, on the ESP32 beside the break
 * cutter. Portable C (no allocation), shared by the ESP firmware and the PC test (host/
 * test_harmony.c). After the user's SuperCollider HarmonyGenerator:
 *
 *   functions   a chain of scale degrees 1..7 with weighted steps: 1 3 6 the tonic group
 *               (resolution), 2 4 preparation, 5 7 tension; it moves forward through the groups
 *               (1 3 6 -> 2 4 -> 5 7 -> back to the tonic only from 5 / 7, jumps forward allowed,
 *               3 never back to 1, 4 never back to 2, 6 never back to 1 or 3), and often stays
 *   melody      a seed of degrees grown by inversion, retrograde, transposition, shuffle and
 *               rotation of pieces of itself: the bass line (a bassetto), one note a step
 *   chords      thirds stacked on the function's degree. With the melody on, the function is
 *               picked among the chain's moves so that the bass note is its root, third or fifth
 *               (root position, first, second inversion, in that preference); when no move fits,
 *               the chain's choice stands and the bass bends to the nearest chord tone. Without
 *               the melody the bass is the root. Voice 0 is the bass (in its octave nearest the
 *               last bass note), the upper voices take the other chord tones, each in the octave
 *               that moves least, above the bass and in order, avoiding parallel (and contrary)
 *               fifths and octaves between any two voices and resolving the leading tone
 *   inversions  a chord that stays on the same bass moves its bass to its next tone up (root,
 *               third, fifth: the next inversion), except on a cadence
 *   cadences    the last steps of a phrase lead to a cadence: authentic (5 or 7 -> 1), deceptive
 *               (5 -> 6) or half (ending on 5), the bass on the roots; never preparation straight
 *               to the tonic
 *   any scale   degrees count in the selected scale: thirds are every other degree, functions 6
 *               and 7 wrap in a five-note scale; intervals are judged in the scale's semitones
 *
 * Modes (harmony): 1 play, EV_SYN_NOTE (scale degrees: the synth maps them through its scale
 * and tuning) for the voices whose note changes; 2 offset, the chord's root (in degrees, in the
 * octave nearest the last offset and within one of the key's root, + harmOctave) goes to the
 * synth as EV_SYN_HOFS and is added to its MIDI notes like noteOffset (with the synth's harmLead
 * the FPGA moves each note to the nearest tone of the chord on that root instead, the lowest of a
 * chord to the bass, sent with it: EV_SYN_HOFS chan = 1 + the bass, a degree in the octave). The next chord's offset is sent a step ahead and the FPGA
 * applies it on the step itself, so the notes of that step already get it.
 *
 * Time: harmTrig 0, the FPGA's 32nd ticks (EV_TICK, while the transport plays), a chord step
 * every harmBeats beats; harmTrig 1, a step on each EV_SYN_TRIG (the FPGA counts the chords on
 * the synth's channel, note-ons within 20 ms as one, every harmBeats-th is one), the ticks only
 * time harmGate (of the last
 * trig interval). Parameters: EV_SYN_PARAM with the harm* ids of include/synth_params.h (and scale, for
 * its size); the FPGA repeats them every second, so they act only when they change. */
#ifndef HARMONY_H
#define HARMONY_H

#include <stdint.h>

#include "../../include/sampler_events.h"

#define HARM_VOICES 3
#define HARM_MAX_MELODY 512
#define HARM_MAX_EV 12

struct harm_frame {
    int n;
    struct smp_event ev[HARM_MAX_EV];
};

struct harmony {
    /* parameters */
    int mode, beats, phrase, octave, voices, melody_on, vel, seed; /* mode 0 off, 1 play, 2 offset */
    int trig;                       /* 0 the beat, 1 the FPGA's trigs (synth note-ons) step it */
    float gate;
    int scale_n;                    /* degrees per octave of the synth's scale */
    int scale;                      /* its index (fw/scales.c), for intervals in semitones */
    /* state */
    uint32_t rng;
    int playing, have_step;
    uint32_t step;                  /* the last tick's step (32nds since start) */
    uint32_t next_at, off_at;       /* the next chord step / gate end, in 32nds */
    int func;                       /* the current function degree 1..7 */
    int pos;                        /* chord step within the phrase */
    int chord[HARM_VOICES];         /* degrees from the key's root per voice; voice 0 the bass */
    int root;                       /* the chord's root, a degree within the octave */
    int bass_pc;                    /* the bass note, a degree within the octave */
    int bent;                       /* the bass left the melody for a chord tone (tests) */
    int cad;                        /* this step is a cadence's (on its roots) */
    uint32_t turns;                 /* a repeated chord moved to its next inversion (tests) */
    int ofs;                        /* offset mode: the last chord's offset (before harmOctave) */
    int ahead;                      /* offset mode: the next chord's offset is out */
    uint32_t last_trig, trig_len;   /* trig mode: the last trig's step, the interval (32nds) */
    int have_trig;
    int sounding[HARM_VOICES];      /* the note each voice plays (-1 none) */
    int16_t melody[HARM_MAX_MELODY];
    int mlen, midx;
    int fresh;                      /* the first chord after a start */
    uint32_t chords, cadences;      /* counters (status, tests) */
    /* output: frames due now */
    struct harm_frame out[4];
    int nout;
};

void harm_init(struct harmony* h, uint32_t seed);
void harm_rx(struct harmony* h, const struct smp_event* e);  /* ticks, transport, parameters */
int harm_pop(struct harmony* h, struct harm_frame* f);        /* 1 while frames are waiting */
int harm_offset(const struct harmony* h);                     /* offset mode: the chord's offset */
void harm_new_melody(struct harmony* h, uint32_t seed);
/* one chord step by hand (tests): the next function and chord */
void harm_step(struct harmony* h);

#endif
