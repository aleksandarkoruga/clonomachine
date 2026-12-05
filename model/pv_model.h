// SPDX-License-Identifier: MPL-2.0
// Derived from Bungee (https://github.com/bungee-audio-stretch/bungee), Copyright (C) 2020-2026
// Parabola Research Limited, and therefore under the Mozilla Public License 2.0
// (https://mozilla.org/MPL/2.0/); the rest of this repository is MIT (LICENSE).
//
// Bit-exact fixed-point model of the phase-vocoder unit (rtl/pv_unit.v).
//
// The algorithm is Bungee "Basic" (see model/pv_float.cpp, validated against the
// library): per synthesis hop H one analysis frame of N = 8H samples centred on the
// playhead is transformed, the phases are advanced per spectral partial with
// transient suppression and vertical (group delay) scaling, and the inverse
// transform is overlap-added with a 4H synthesis window.
//
// Hardware formulation (this file is the arithmetic spec):
//   - frame read like a grain: 16-bit samples, linear interpolation at READ RATE
//     (= |PITCH|, pitch by resampling the input), zero-phase Hann window (Q16)
//   - real N-point FFT as N/2-point complex radix-2 DIF, 27-bit data, /2 per stage
//   - split / merge passes for the packed real transform, Q16 twiddles
//   - CORDIC (vectoring: magnitude + 16-bit phase; rotation: resynthesis)
//   - Mitchell log2 magnitude (Q11) for the partial / transient comparisons
//   - Bungee's partial enumeration, transient suppression and phase rules on int16
//   - synthesis weights from rtl/pv_win.hex (gain folded in) into a per-slot
//     overlap-add ring
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace smp {

constexpr int PV_LOG2H = 9;
constexpr int PV_H = 1 << PV_LOG2H;       // synthesis hop (output samples per grain)
constexpr int PV_N = 8 * PV_H;            // real transform length
constexpr int PV_M = PV_N / 2;            // complex FFT length
constexpr int PV_BINS = PV_M + 1;         // bins 0..N/2
constexpr int PV_CORDIC_ITER = 18;
constexpr int PV_INV_SCALE = 0;           // inverse FFT stages scaled by 1/2 (from stage 0)
constexpr int PV_FADE = 64;
constexpr int PV_DATA_BITS = 27;
constexpr int PV_TRANSIENT_T = 599;       // log2(sqrt(1.5)) * 2048: Bungee's energy ratio 1.5
constexpr int PV_RING = 4096;             // overlap-add ring per slot (power of two)

enum PvWin { PV_WIN_NORMAL = 0, PV_WIN_R0 = 1, PV_WIN_R1 = 2, PV_WIN_R2 = 3 };

struct PvTables {
    uint32_t sin[PV_N / 4 + 1];
    uint32_t atan[PV_CORDIC_ITER];
    uint32_t win[2 * PV_H + 1 + 3 * PV_H]; // ws | W0 | W1 | W2  (u0.18, gain folded in)
    uint32_t fadeOut[PV_FADE];             // u0.16
    bool load(const std::string& dir);
    // cos/sin of 2*pi*a/N, Q16, a taken modulo N
    void cs(uint32_t a, int32_t& c, int32_t& s) const;
};

// Per-slot state kept between grains (bins 0..N/2).
struct PvSlotState {
    uint16_t pL[PV_BINS + 2] = {};
    int16_t pPhase[PV_BINS] = {}, pRot[PV_BINS] = {};
    bool valid = false;
    int64_t pPos = 0;    // Q32 input samples, position of the previous grain
    int64_t pErr = 0;    // Q16 frame samples (Bungee positionError)
    int32_t pHop = 0;    // previous analysis hop, frame samples
    uint32_t rng = 0x9E3779B9; // xorshift32 for the random phases (Paulstretch), stepped per bin
};

struct PvJob {
    int64_t pos = 0;        // Q32 playhead at the grain centre, [0, frames << 32)
    int64_t inc = 0;        // Q32 playhead increment per output sample (hop after a reset)
    uint32_t rate = 1u << 24; // u8.24 read rate, (0, 4]
    uint32_t base = 0, frames = 128;
    bool reset = false;
    int win = PV_WIN_NORMAL;
    // extensions (2026-12-05; the defaults are the plain phase vocoder, bit for bit):
    uint32_t share = 0;        // random phase share u1.16 (65536: Paulstretch, every bin's phase random)
    uint32_t winInc = 0;       // analysis window: Hann over 2^32 / winInc samples when that is
                               // shorter than the frame (winInc > 2^20), else the whole frame
    uint32_t hop = PV_H;       // synthesis hop between this grain and the last, 256..8192 samples
};

struct PvStats {
    int64_t maxFwd = 0, maxInv = 0, maxSplit = 0, maxRot = 0;
    uint64_t sat = 0;
    int partials = 0;
};

// Optional snapshots of every intermediate stage (testbench debugging).
struct PvDebug {
    int32_t frameR[PV_M], frameI[PV_M];   // packed frame (natural order)
    int32_t fftR[PV_M], fftI[PV_M];       // after the forward FFT (bit-reversed order)
    int32_t xr[PV_BINS], xi[PV_BINS];     // split spectrum
    int32_t mag[PV_BINS];
    uint16_t L[PV_BINS];
    int16_t phase[PV_BINS], rotF[PV_BINS], rot[PV_BINS];
    int peak[1024], end[1024], P = 0, strongest = 0;
    int16_t delta[1024];
    int32_t xpr[PV_BINS], xpi[PV_BINS];   // resynthesised (CORDIC rotation) bins
    int32_t zr[PV_M], zi[PV_M];           // merged spectrum (natural order)
    int32_t ifftR[PV_M], ifftI[PV_M];     // after the inverse FFT (bit-reversed order)
    int64_t hopIdeal = 0, err = 0, pos = 0;
    int32_t hop = 0, mul = 0, mulT = 0;
};

class PvCore {
public:
    PvDebug* dbg = nullptr;
    bool loadTables(const std::string& dir) { return tab.load(dir); }
    // Runs one grain: analysis, phase processing, resynthesis. Returns the synthesised
    // frame y(t), t = -2H .. 2H-1 (index t + 2H), before the synthesis window.
    void run(const PvJob& job, PvSlotState& st, const std::vector<int16_t>& mem);
    // Overlap-adds the last frame into a ring at output time c (ring index c + t).
    void accumulate(int32_t* ring, uint32_t c, int win) const;

    int32_t frame[4 * PV_H] = {};
    PvStats stats;
    bool transientSuppression = true;
    bool binPartials = false; // test: every bin its own partial (plain phase vocoder)
    const PvTables& tables() const { return tab; }

private:
    PvTables tab;
    int32_t zr[PV_M], zi[PV_M];
    int32_t mag[PV_BINS];
    uint16_t L[PV_BINS + 2];
    int16_t phase[PV_BINS], rotF[PV_BINS], rot[PV_BINS];
    struct Partial { int peak, end; int16_t delta; };
    std::vector<Partial> partials;

    int32_t sat27(int64_t v);
    void fft(bool inverse);
    void cordicVector(int32_t x, int32_t y, int32_t& m, int16_t& ph) const;
    void cordicRotate(int32_t m, int16_t ph, int32_t& x, int32_t& y) const;
};

uint16_t pvLog2(uint32_t m);

} // namespace smp
