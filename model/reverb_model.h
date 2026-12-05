// Bit-exact model of rtl/reverb_unit.v: the 2x2 PMWave plate in fixed point.
//
// 16 rails (4 junctions x {W->J, N->J, J->W, J->N}), each a 2048-sample ring of s18 (Q2.16). Per
// sample, for every rail: length D (Q11.20) -> delay d and fraction k (10 bits) -> 4-point
// Lagrange taps (Q15) from two tables, t0 t1 at k and, by the taps' symmetry (t2(f) = t1(1-f),
// t3(f) = t0(1-f)), t2 t3 at 1024-k -> x = taps . ring[w-d .. w-d-3] -> loop filter y = gain x + pole y[n-1] (Q1.17
// coefficients). Junction pressures p = (sum of the 4 arriving waves) / 2, the input joins at
// junction 0 with 0.4, the outgoing waves p - arriving go into the rings at slot w-1. Output:
// (p[3] + p[1]) / 2 (the UGen's two pickups, mixed: the plate feeds the right output only).
//
// Inside one sample everything is s24 (Q2.22), rounded to nearest. Only the rings hold 18 bits,
// stored with stochastic rounding (a random 6-bit offset from a xorshift32 before dropping 6
// bits): unbiased, so the network's loop gain near 1 can't build a DC offset or hold a limit
// cycle, and it doesn't drain the tail either (rounding towards zero would, the tail sits a few
// bits above the LSB).
//
// Every 256 samples the next block's registers (written by the soft core, fw/reverb_ctl.c) are
// taken: gains, poles and each rail's target length, which it then reaches linearly.
//
// Shimmer: a pitch shifter in the plate's feedback loop (every pass another octave up). The plate's
// output (Q2.16) goes into a 2048-sample delay; one or two shifters read it with two taps each,
// sliding at the pitch ratio (phase p: delay 2048 (1 - p), linear interpolation), crossfaded with
// smoothsteps of triangles (3x^2 - 2x^3, close to sin^2; each tap jumps back at zero gain); then a one-pole low-pass (~5 kHz), a one-pole
// high-pass (~240 Hz: the shifters' sidebands would pile up as a low drone), a cubic soft clip
// (x - x^3 / 4, flat from 1.155) and the feedback gain (0..4: the octaves build up from ~1); the
// result joins the next sample's input before its DC blocker. Feedback 0: the plate as without it,
// bit for bit. Its own 18 x 18 multiplier in the RTL, run while the plate works. Up and down
// together oscillate on their own above ~0.55 (the two shifts undo each other).
#pragma once
#include <cstdint>

#include "../fw/reverb_ctl.h"

struct ReverbModel {
    static constexpr int NR = 16, LEN = 2048, MASK = LEN - 1;
    int32_t ram[NR][LEN]{};
    uint32_t len[NR];        // Q20
    int32_t inc[NR]{};       // Q20 per sample
    int32_t gain[NR]{}, pole[NR]{}, lp[NR]{}, wave[NR]{}, p[4]{}; // lp, wave, p: s24
    uint32_t rng = 0x2545F491u;  // stochastic rounding of the ring writes
    rv_regs next{};          // the soft core's writes, taken at the next block start
    // DC blockers on the input and the output (one-pole high-pass, y = x - x1 + y1 - y1/1024,
    // 8 fraction bits): the plate's gain at DC is large, a DC offset in the send would pin it
    int32_t hx_in = 0, hx_out = 0, hp_in = 0, out_raw = 0, out_hp = 0;
    int64_t hy_in = 0, hy_out = 0;
    int w = 0, cnt = 0;
    // shimmer: registers (written directly, between samples) and state
    uint32_t sh_fb = 0;            // feedback gain Q3.15, 0..131071 (0: off)
    int32_t sh_inc[2] = {0, 0};    // phase per sample: (ratio - 1) * 2^21
    bool sh_dual = false;          // both shifters, mixed / 2 (else the first)
    int32_t shd[2048]{};
    uint32_t sh_p[2] = {0, 0};
    int32_t sh_lp = 0, sh_hx = 0, sh_hy = 0, sh_f = 0; // sh_hy: 8 fraction bits; sh_f the feedback, Q2.16
    int sh_w = 0;

    ReverbModel() {
        for (int r = 0; r < NR; ++r)
            len[r] = next.target[r] = 1024u << 20;
    }
    int32_t step(int32_t in); // in, out: s24 Q2.22 (the input a sample late, the output two, both DC blocked)
    static void taps(uint32_t D, int32_t t[4]); // the interpolation taps for a length
    static int32_t tap_table(int which, int k);  // T0 / T1 at k (0..1023), Q15: the ROMs' contents
    void shimmer(int32_t x24);                   // one step from the plate's output: the next feedback
};
