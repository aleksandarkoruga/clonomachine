// Shimmer prototype: the plate reverb's fixed-point model (model/reverb_model + fw/reverb_ctl)
// with a pitch shifter in its feedback loop, as shimmer reverbs do (an octave up fed back into
// the reverb: every pass adds another octave). The shifter is the delay-line kind: two read taps
// sliding through a short delay at the pitch ratio, crossfaded with sin^2 windows (each tap jumps
// back while its window is at zero). In the loop: a one-pole low-pass (the octaves would pile up
// harsh), a one-pole high-pass, a soft clip (the loop can't run away).
//
//   g++ -O2 -std=c++17 -Ifw -o build/host/shimmer_lab host/shimmer_lab.cpp model/reverb_model.cpp \
//       build/host/reverb_ctl.o          (gcc -O2 -c -Ifw fw/reverb_ctl.c -o build/host/reverb_ctl.o)
//   build/host/shimmer_lab in.wav out.wav [--fb G] [--shift ST] [--shift2 ST] [--lp HZ]
//       [--decay S] [--hfdecay S] [--size 0..1] [--win MS] [--wet W] [--tail SEC]
//
//   --fb: feedback into the plate (0: the plain plate). --shift: semitones (12: an octave up);
//   --shift2: a second shifter mixed in (7 a fifth, -12 an octave down: "dual"). --wet: the
//   plate's level against the dry input. --hw: the hardware's shimmer instead (inside the bit-exact
//   model: 2048-sample window, triangle crossfades, cubic soft clip; --win / --lp don't apply).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "../model/reverb_model.h"
#include "../model/wav.h"

struct Shifter {
    std::vector<float> buf;
    int mask = 0, w = 0;
    float win = 0, rate = 0, phase = 0; // phase 0..1: tap A's place in its window
    Shifter(int fs, float ms, float semis) {
        win = ms * 1e-3f * fs;
        int n = 1;
        while (n < int(win) + 8)
            n <<= 1;
        buf.assign(n, 0.0f);
        mask = n - 1;
        rate = (std::pow(2.0f, semis / 12.0f) - 1.0f) / win; // the delay shrinks by ratio - 1 per sample
    }
    float read(float d) const { // d samples back, linear interpolation
        const float p = float(w) - d;
        const int i = int(std::floor(p));
        const float f = p - float(i);
        return buf[i & mask] * (1 - f) + buf[(i + 1) & mask] * f;
    }
    float step(float x) {
        buf[w & mask] = x;
        const float pa = phase, pb = std::fmod(phase + 0.5f, 1.0f);
        const float da = 1.0f + win * (1.0f - pa), db = 1.0f + win * (1.0f - pb);
        const float ga = std::sin(float(M_PI) * pa), gb = std::sin(float(M_PI) * pb);
        const float y = read(da) * ga * ga + read(db) * gb * gb;
        phase += rate;
        phase -= std::floor(phase);
        ++w;
        return y;
    }
};

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s in.wav out.wav [options] (see the file)\n", argv[0]);
        return 1;
    }
    float fb = 0.4f, shift = 12, shift2 = 0, lpHz = 5000, hpHz = 80, decay = 6, hfDecay = 2, size = 0.3f, winMs = 50, wet = 0.7f,
          tail = 6;
    bool two = false, hw = false;
    for (int i = 3; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() { return i + 1 < argc ? float(std::atof(argv[++i])) : 0.0f; };
        if (a == "--fb") fb = next();
        else if (a == "--shift") shift = next();
        else if (a == "--shift2") { shift2 = next(); two = true; }
        else if (a == "--lp") lpHz = next();
        else if (a == "--hp") hpHz = next();
        else if (a == "--decay") decay = next();
        else if (a == "--hfdecay") hfDecay = next();
        else if (a == "--size") size = next();
        else if (a == "--win") winMs = next();
        else if (a == "--wet") wet = next();
        else if (a == "--tail") tail = next();
        else if (a == "--hw") hw = true;
        else { std::fprintf(stderr, "unknown option %s\n", a.c_str()); return 1; }
    }
    wav::Audio in;
    if (!wav::read(argv[1], in)) {
        std::fprintf(stderr, "cannot read %s\n", argv[1]);
        return 1;
    }
    const int fs = in.rate;
    rv_params rp;
    rv_defaults(&rp);
    rp.decay = int32_t(std::lround(decay * 65536)), rp.hf_decay = int32_t(std::lround(hfDecay * 65536));
    rp.time = int32_t(std::lround(size * 65536));
    static rv_ctl ctl;
    rv_init(&ctl, uint32_t(fs), 1, &rp);
    static ReverbModel m;
    for (int k = 0; k < ReverbModel::NR; ++k)
        m.len[k] = ctl.len[k];
    Shifter s1(fs, winMs, shift), s2(fs, winMs, shift2);
    if (hw) { // the registers as the firmware writes them
        m.sh_fb = uint32_t(std::lround(std::clamp(fb, 0.0f, 3.9999f) * 32768));
        m.sh_inc[0] = int32_t(std::lround((std::pow(2.0, shift / 12.0) - 1) * 2097152.0));
        m.sh_inc[1] = int32_t(std::lround((std::pow(2.0, shift2 / 12.0) - 1) * 2097152.0));
        m.sh_dual = two;
    }
    const float alp = 1.0f - std::exp(-2.0f * float(M_PI) * lpHz / fs), ahp = std::exp(-2.0f * float(M_PI) * hpHz / fs);
    float lp = 0, hpx = 0, hpy = 0, fbOut = 0, peak = 0;
    const size_t n = in.x.size() + size_t(tail * fs);
    std::vector<float> out(n);
    double ssw = 0;
    for (size_t i = 0; i < n; ++i) {
        const float x = i < in.x.size() ? in.x[i] : 0.0f;
        if (i % 256 == 0)
            rv_block(&ctl, &m.next);
        const float send = x + (hw ? 0.0f : fbOut);
        const int32_t xi = int32_t(std::lrint(std::clamp(send, -1.99f, 1.99f) * 4194304));
        const float r = float(m.step(xi)) / 4194304.0f;
        // the loop: shift, low-pass, high-pass, soft clip, feedback gain
        float sh = s1.step(r);
        if (two)
            sh = 0.5f * (sh + s2.step(r));
        lp += alp * (sh - lp);
        hpy = ahp * (hpy + lp - hpx);
        hpx = lp;
        fbOut = fb * std::tanh(hpy);
        const float y = x + wet * r;
        out[i] = std::clamp(y, -1.0f, 1.0f);
        peak = std::max(peak, std::abs(y));
        ssw += double(r) * r;
    }
    wav::write(argv[2], out, fs);
    std::printf("%s: %.1f s, fb %.2f, shift %+g%s, lp %g Hz, plate decay %g s, wet rms %.3f, peak %.2f%s\n",
                argv[2], double(n) / fs, fb, shift, two ? (" and " + std::to_string(int(shift2))).c_str() : "", lpHz,
                decay, std::sqrt(ssw / double(n)), peak, peak > 1 ? "  CLIPPED" : "");
    return 0;
}
