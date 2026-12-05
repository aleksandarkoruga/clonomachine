// SPDX-License-Identifier: MPL-2.0
// Uses the phase-vocoder model derived from Bungee (https://github.com/bungee-audio-stretch/bungee),
// Copyright (C) 2020-2026 Parabola Research Limited, under the Mozilla Public License 2.0
// (https://mozilla.org/MPL/2.0/); the rest of this repository is MIT (LICENSE).
//
// The phase vocoder's extensions in the bit-exact model (docs: README.nfo, "the sampler"), offline:
// Paulstretch (random phases, by share) and the grain parameters on the PV's grains, scheduled
// the way the engine is to issue them (one xorshift per voice, four numbers per grain as the
// grain path draws them: r1 separation, r2 prob, r3 random pitch, r4 random position).
//
//   pv_lab in.wav out.wav [--speed S | --ramp S0 S1 SEC] [--pitch ST] [--start SEC] [--dur SEC]
//          [--algo 1|2|3] [--lo 0.05 --hi 0.25] [--overlap X | --hop 256..4096] [--prob P] [--sep S]
//          [--randpos R] [--randpitch RP] [--graindur SEC] [--seed N] [--no-transient]
//
//   algo 1 the phase vocoder, 2 the PV turning into Paulstretch as |speed| falls from --hi to
//   --lo, 3 Paulstretch. --ramp: the playhead speed goes from S0 to S1 over SEC, then stays.
//   The knobs at their defaults leave the PV exactly as it was (bit for bit): overlap 4 is the
//   PV's own hop (512: 4 grains on each sample), others round to the nearest power-of-two hop
//   (2048 / overlap, 256..4096); grainDur 40 ms (its default) or longer keeps the whole 85 ms
//   analysis window, shorter shrinks it in proportion; prob 1, separation / randPos / randomPitch
//   0 draw no random numbers at all. --randpos is a share of the sample, --randpitch -1..1 is up
//   to two octaves either way (as the grain knobs).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "pv_model.h"
#include "../include/sampler_regs.h"
#include "wav.h"

static uint32_t xorshift(uint32_t a) {
    a ^= a << 13;
    a ^= a >> 17;
    return a ^ (a << 5);
}

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s in.wav out.wav [options] (see the file)\n", argv[0]);
        return 1;
    }
    double speed0 = 1, speed1 = 1, rampSec = 0, pitchSt = 0, start = 0, dur = 10, lo = 0.05, hi = 0.25;
    double prob = 1, sep = 0, randpos = 0, randpitch = 0, grainDur = 0;
    int algo = 1, hop = 512;
    uint32_t seed = 0x9E3779B9;
    bool noTransient = false;
    for (int i = 3; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() { return i + 1 < argc ? argv[++i] : (char*)"0"; };
        if (a == "--speed") speed0 = speed1 = std::atof(next());
        else if (a == "--ramp") { speed0 = std::atof(next()); speed1 = std::atof(next()); rampSec = std::atof(next()); }
        else if (a == "--pitch") pitchSt = std::atof(next());
        else if (a == "--start") start = std::atof(next());
        else if (a == "--dur") dur = std::atof(next());
        else if (a == "--algo") algo = std::atoi(next());
        else if (a == "--lo") lo = std::atof(next());
        else if (a == "--hi") hi = std::atof(next());
        else if (a == "--hop") hop = std::atoi(next());
        else if (a == "--overlap") { // 2048 / overlap, the nearest power of two in the log domain
            const double ov = std::max(0.01, std::atof(next()));
            hop = 1 << int(std::lround(std::log2(2048.0 / ov)));
        }
        else if (a == "--prob") prob = std::atof(next());
        else if (a == "--sep") sep = std::atof(next());
        else if (a == "--randpos") randpos = std::atof(next());
        else if (a == "--randpitch") randpitch = std::atof(next());
        else if (a == "--graindur") grainDur = std::atof(next());
        else if (a == "--seed") seed = uint32_t(std::strtoul(next(), nullptr, 0));
        else if (a == "--no-transient") noTransient = true;
        else { std::fprintf(stderr, "unknown option %s\n", a.c_str()); return 1; }
    }
    int log2Hop = 0;
    while ((1 << log2Hop) < hop) ++log2Hop;
    log2Hop = std::clamp(log2Hop, 8, 12);
    const int Hs = 1 << log2Hop, H = smp::PV_H;

    wav::Audio in;
    if (!wav::read(argv[1], in)) {
        std::fprintf(stderr, "cannot read %s\n", argv[1]);
        return 1;
    }
    // the buffer in a 16-bit memory image with the engine's pads, looping
    const int64_t fr = int64_t(in.x.size());
    std::vector<int16_t> mem(fr + SMP_PREPAD + SMP_POSTPAD);
    auto q = [](float v) { double s = v * 32768.0; return int16_t(s > 32767 ? 32767 : s < -32768 ? -32768 : std::lround(s)); };
    for (int64_t i = 0; i < fr; ++i) mem[SMP_PREPAD + i] = q(in.x[i]);
    for (int i = 0; i < SMP_PREPAD; ++i) mem[i] = mem[SMP_PREPAD + ((fr - SMP_PREPAD + i) % fr + fr) % fr];
    for (int i = 0; i < SMP_POSTPAD; ++i) mem[SMP_PREPAD + fr + i] = mem[SMP_PREPAD + (i % fr)];

    smp::PvCore core;
#ifndef PV_RTL_DIR
#define PV_RTL_DIR "../rtl"
#endif
    if (!core.loadTables(PV_RTL_DIR) && !core.loadTables("rtl")) {
        std::fprintf(stderr, "cannot load rtl/pv_*.hex\n");
        return 1;
    }
    const auto& tab = core.tables();
    core.transientSuppression = !(noTransient || algo == 3);

    // the synthesis window (4H, gain folded in) overlapped every H: S1 the sum (coherent grains),
    // S2 the sum of squares (random-phase grains add in power): Paulstretch's gain = S1 / sqrt(S2)
    double s1 = 0, s2 = 0;
    for (int t = 0; t < H; ++t) {
        double a = 0, b = 0;
        for (int k = -2; k < 2; ++k) {
            const int u = t + k * H;
            const double w = tab.win[std::abs(u)] / 262144.0;
            a += w;
            b += w * w;
        }
        s1 += a;
        s2 += b;
    }
    s1 /= H, s2 /= H;
    const double paulGain = s1 / std::sqrt(s2);
    const double hopGain = std::min(2.0, double(Hs) / H);
    int winLen = 0;
    uint32_t winInc = 0;
    constexpr double GRAINDUR_DEFAULT = 0.040; // fw/slot.c
    if (grainDur > 0 && grainDur < GRAINDUR_DEFAULT) {
        winLen = std::max(64, int(smp::PV_N * grainDur / GRAINDUR_DEFAULT));
        winInc = uint32_t((uint64_t(1) << 32) / uint64_t(winLen));
    }
    // a shorter analysis window takes in less of the signal: put the level back (partly)
    const double winGain = winLen ? std::sqrt(double(smp::PV_N) / winLen) : 1.0;

    const int64_t outLen = int64_t(dur * in.rate);
    std::vector<double> out(outLen + 8 * smp::PV_N, 0.0);
    const int64_t F = fr << 32;
    const double rate = std::pow(2.0, pitchSt / 12.0);
    const uint32_t prob17 = uint32_t(std::lround(std::clamp(prob, 0.0, 1.0) * 65536));
    const uint32_t sep16 = uint32_t(std::lround(std::clamp(sep, 0.0, 1.0) * 65535));
    const int32_t randpit = int32_t(std::lround(std::clamp(randpitch, -1.0, 1.0) * 2 * 4096)); // s4.12 octaves
    const uint64_t span = uint64_t(std::clamp(randpos, 0.0, 1.0) * double(fr));                // samples
    uint32_t rng = seed;
    smp::PvSlotState st;
    double pos = start * in.rate;   // the playhead (input samples)
    int64_t c = 0, prevC = 0;       // grain centre (output samples)
    int played = 0, skipped = 0;
    bool first = true;
    double shareSum = 0;
    while (c < outLen + 2 * H) {
        const double tsec = double(c) / in.rate;
        const double sp = rampSec > 0 ? speed0 + (speed1 - speed0) * std::min(1.0, tsec / rampSec) : speed0;
        pos += sp * double(c - prevC);
        prevC = c;
        // the four numbers of a grain onset, as the grain path draws them; none at the defaults
        // (the voice's random stream stays the grain path's own)
        uint32_t r[4] = {0, 0, 0, 0};
        if (prob17 < 65536 || sep16 || randpit || span)
            for (auto& v : r) v = rng = xorshift(rng);
        // separation: the time to the next grain x (1 +- 0.9 sep r1), Q16 as ST_HOP0/1
        const int64_t sepMul = ((int64_t(sep16) * 58982) >> 16) * int64_t(int16_t(r[0] >> 16));
        const int64_t hopMul = 65536 + (sepMul >> 15);
        const bool play = prob17 > (r[1] >> 16);
        // random pitch (octaves Q12) and random position, per grain
        const int32_t e12 = int32_t((int64_t(randpit) * int16_t(r[2] >> 16)) >> 15);
        const double rateJ = std::clamp(rate * std::pow(2.0, e12 / 4096.0), 1.0 / 64, 4.0);
        const uint64_t off = (uint64_t(r[3]) * span); // Q32 samples
        double pw = std::fmod(pos, double(fr));
        if (pw < 0) pw += double(fr);
        if (play) {
            smp::PvJob j;
            j.pos = (int64_t(std::llround(pw * 4294967296.0)) + int64_t(off)) % F;
            j.inc = int64_t(std::llround(sp * 4294967296.0));
            j.rate = uint32_t(std::lround(rateJ * 16777216.0));
            j.base = 0;
            j.frames = uint32_t(fr);
            j.reset = first;
            j.log2Hop = log2Hop;
            j.winInc = winInc;
            const double asp = std::abs(sp);
            const double share = algo == 3 ? 1.0 : algo == 2 ? std::clamp((hi - asp) / (hi - lo), 0.0, 1.0) : 0.0;
            j.share = uint32_t(std::lround(share * 65536));
            shareSum += share;
            core.run(j, st, mem);
            const double g = hopGain * winGain * (1.0 + (paulGain - 1.0) * share);
            for (int t = -2 * H; t < 2 * H; ++t) {
                const int64_t o = c + t;
                if (o < 0) continue;
                const int32_t w = int32_t(tab.win[std::abs(t)]);
                out[o] += double((int64_t(core.frame[t + 2 * H]) * w + (1 << 17)) >> 18) * g;
            }
            ++played;
            first = false;
        } else
            ++skipped;
        c += std::max<int64_t>(64, (int64_t(Hs) * hopMul) >> 16);
    }
    std::vector<float> fo(outLen);
    double peak = 0, ss = 0;
    for (int64_t i = 0; i < outLen; ++i) {
        // drop the 2H latency so output 0 = the first grain's centre minus 2H
        const double v = out[i + 2 * H] / 256.0 / 32768.0;
        fo[i] = float(std::clamp(v, -1.0, 1.0));
        peak = std::max(peak, std::abs(v));
        ss += v * v;
    }
    wav::write(argv[2], fo, in.rate);
    std::printf("%s: %.1f s, algo %d, hop %d, %d grains (%d skipped), mean share %.2f, peak %.2f, rms %.3f, "
                "gains: Paulstretch %.2f, hop %.2f, window %.2f%s\n",
                argv[2], dur, algo, Hs, played, skipped, played ? shareSum / played : 0.0, peak,
                std::sqrt(ss / std::max<int64_t>(1, outLen)), paulGain, hopGain, winGain, peak > 1 ? "  CLIPPED" : "");
    return 0;
}
