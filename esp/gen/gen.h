/* Generators: streams of values 0..1 for the synth's LFOs (a generator shape) and the routes.
 * Portable C (no allocation, floats), for the ESP32 and the PC (host/test_gen.c).
 *
 * A generator steps when its LFO's rate says so (the board's phase, the ESP's ticks); each step
 * gives one value. It always knows its next value one step ahead (gen_peek): the board holds it
 * before it is due, so a step costs no latency, and a screen can draw it.
 *
 * The LFO's knobs keep one role per place for every generator:
 *   mode       the variant (states, order, map, neurons, octaves, sieve family)
 *   phase      the seed: the same seed and knobs give the same stream
 *   bounce     the character, -1 .. 1: one knob from tame to wild (or from habit to avoidance)
 *
 *   GEN_MARKOV  a feedback Markov chain (MarkovFb in SuperColliderCode): a random row-stochastic
 *               matrix; each step picks the next state from the current row, then the weight it
 *               took moves by a triangular step of at most 1 / states and the row is renormalised.
 *               mode: states 2..16; value = state / (states - 1).
 *               character: 0 the chain as it is; +1 punishes a taken path (its weight halves, the
 *               rare ones come out); -1 rewards it (habits). Noise shrinks toward either end.
 *   GEN_WALK    a GENDY-style random walk between two barriers: Cauchy steps (rare large jumps).
 *               mode: 0 first order (the value walks), 1 second order (the step walks, then the
 *               value: momentum, two moods). character: |c| the step size (0.004 .. 0.25),
 *               sign the barriers: + elastic (mirror), - sticky (clip: it rests at the edges).
 *   GEN_CHAOS   one-dimensional maps from order to chaos. mode: 0 logistic, 1 sine, 2 tent.
 *               character -1 .. 1: a fixed point -> period doubling -> chaos (the parameter from
 *               2.8 to 4 for the logistic map). phase: x0.
 *   GEN_NET     a feedback neural net (NeuralNetFb in SuperColliderCode): layers of tanh neurons
 *               in a ring, each layer reading the one before; a neuron that stagnates (its output
 *               changed less than the threshold allows) gets its bias and weights nudged at
 *               random. Each net step gives a row of outputs (the last layer), played one value a
 *               step. mode: 0 4 neurons, 1 8, 2 16 (8 layers). character: plasticity (the
 *               threshold, (1 - c) * 0.505): at -1 the weights stay and the net settles into a
 *               repeating row (a fixed sequence of 4, 8 or 16 steps); toward +1 stagnating neurons
 *               are rewired more often and the sequence keeps changing (the class's usual 0.3
 *               is about +0.4).
 *   GEN_PINK    1/f^a noise: octave sources (source k changes every 2^k steps), weighted.
 *               mode: octaves 4 .. 12 (mode + 4). character: a = 1 + c (white at -1, 1/f at 0,
 *               brown at +1).
 *   GEN_SIEVE   a sieve: the union of residue classes (m, r) on the step counter (lawful long
 *               periods: the lcm of the moduli). mode: the moduli family. character: how many
 *               classes (1 .. 6). phase: the residues (seeded). value: the share of the classes
 *               the step belongs to (0 or 1 with one class).
 */
#ifndef GEN_H
#define GEN_H

#include <stdint.h>

enum gen_type { GEN_MARKOV, GEN_WALK, GEN_CHAOS, GEN_NET, GEN_PINK, GEN_SIEVE, GEN_NUM };

#define GEN_MARKOV_MAX 16
#define GEN_NET_MAX 16
#define GEN_NET_LAYERS 8
#define GEN_PINK_MAX 12
#define GEN_SIEVE_MAX 6

struct gen {
    int type, mode;
    float character;   /* -1 .. 1 */
    uint32_t seed, rng;
    uint32_t step;     /* steps taken since the seed */
    float cur, next;   /* the value now, the one after */
    union {
        struct { int n, state; float w[GEN_MARKOV_MAX][GEN_MARKOV_MAX]; } mk;
        struct { float x, v; } wk;
        struct { float x; } ch;
        struct {
            int n, row_at;
            float x[GEN_NET_LAYERS][GEN_NET_MAX], b[GEN_NET_LAYERS][GEN_NET_MAX];
            float w[GEN_NET_LAYERS][GEN_NET_MAX][GEN_NET_MAX];
            float row[GEN_NET_MAX];
        } nt;
        struct { int n; float src[GEN_PINK_MAX]; } pk;
        struct { int n; uint8_t m[GEN_SIEVE_MAX], r[GEN_SIEVE_MAX]; } sv;
    } s;
};

const char* gen_name(int type);
/* the modes of each type (also for the FPGA, which doesn't link gen.c) */
static inline int gen_nmodes(int type) {
    static const unsigned char k[GEN_NUM] = {15, 2, 3, 3, 9, 5};
    return type >= 0 && type < GEN_NUM ? k[type] : 1;
}
/* a generator from its knobs; the same arguments give the same stream */
void gen_init(struct gen* g, int type, int mode, float character, uint32_t seed);
/* the knobs live: the character changes the next steps; a new mode or seed starts it again
   (the mode keeps the state where it can) */
void gen_set_character(struct gen* g, float character);
void gen_set_mode(struct gen* g, int mode);
void gen_reseed(struct gen* g, uint32_t seed);
/* one step: the value now due (it was gen_peek's), and the next one computed */
float gen_step(struct gen* g);
static inline float gen_value(const struct gen* g) { return g->cur; }
static inline float gen_peek(const struct gen* g) { return g->next; }

#endif
