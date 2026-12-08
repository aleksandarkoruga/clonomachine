// The synth firmware (fw/synth_ctl.c, synth_filt_ctl.c, synth_wt.c, scales.c) driving rtl/synth_top.v:
// the built-in tables built by the firmware's integer FFT (checked against model/wt_tables.cpp),
// put in the simulated SDRAM where the board keeps them, then notes and parameter changes as the
// MIDI / OSC handlers would make them, with a control tick every SY_TICK samples. Checks pitch,
// level, the release, the filter, scales and degree notes, glide; writes build/synth/fw_*.wav.
//
//   make synthfw && ./obj_sfw/Vsynth_top [scenario]
#include <cmath>
#include <fstream>
#include <iterator>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "Vsynth_top.h"
#include "verilated.h"
#include "../model/wav.h"
#include "../model/wt_tables.h"
#include "../fw/scales.h"
#include "../fw/synth_ctl.h"
#include "../fw/synth_preset.h"
#include "../fw/synth_wt.h"
extern "C" {
#include "../esp/gen/genlink.h"
}

namespace {
Vsynth_top* top;
std::vector<uint16_t> mem;  // SDRAM words (32 MB)
std::deque<uint32_t> reqq;
int64_t serveAt = -1;
int wordIdx = 0;
uint64_t cyc = 0;
std::vector<float> out;
const uint32_t kBase = (32u << 20) / 2 - (8u << 20) / 2;  // the synth's 8 MB at the top (word address)
const uint32_t kFsQ16 = 48000u << 16;

void cycle() {
    const bool tick = cyc % 1024 == 0;
    top->tick = tick;
    top->req_ready = reqq.size() < 32;
    top->fill_valid = 0;
    if (!reqq.empty()) {
        if (serveAt < 0)
            serveAt = int64_t(cyc) + 60;
        if (int64_t(cyc) >= serveAt) {
            top->fill_valid = 1;
            top->fill_data = mem[(reqq.front() + wordIdx) & (mem.size() - 1)];
        }
    }
    top->eval();
    const bool rq = top->req_valid && top->req_ready;
    const uint32_t ra = top->req_addr;
    const bool fv = top->fill_valid;
    top->clk = 0;
    top->eval();
    top->clk = 1;
    top->eval();
    ++cyc;
    if (rq)
        reqq.push_back(ra);
    if (fv && ++wordIdx == 64) {
        wordIdx = 0;
        reqq.pop_front();
        serveAt = -1;
    }
    if (tick)
        out.push_back(float((int32_t(top->out << 8) >> 8) / 8388608.0));
}
void hw_write(uint32_t addr, uint32_t data) {
    top->cmd_valid = 1;
    top->cmd_addr = addr;
    top->cmd_data = data;
    do
        cycle();
    while (!top->cmd_ready);
    top->cmd_valid = 0;
}
// the ESP's side of the generator LFOs (esp/gen/genlink.c), with no delay, and the 32nd ticks at
// the synth's tempo (fw/esplink.c's): what fw/synth.c and the link do around each control tick
static genlink g_gl;
static double g_next32;
static uint32_t g_step32;
static void gen_reset(sy_state& s) {
    genlink_init(&g_gl);
    sy_gen_resend(&s);
    g_next32 = double(out.size()), g_step32 = 0;
}
static void gen_link(sy_state& s) {
    smp_event e[SY_GEN_EVENTS], o[16];
    const int n = sy_gen_events(&s, e);
    for (int i = 0; i < n; ++i)
        genlink_rx(&g_gl, &e[i]);
    for (int k; (k = genlink_pop(&g_gl, o, 16)) > 0;)
        for (int i = 0; i < k; ++i)
            sy_gen_in(&s, o[i].chan, o[i].b, o[i].value);
}
void samples(sy_state& s, int n) {  // n samples, a control tick every SY_TICK
    for (int i = 0; i < n; ++i) {
        const uint64_t until = (cyc / 1024 + 1) * 1024;
        while (cyc < until)
            cycle();
        if (out.size() % SY_TICK == 0) {
            for (; g_next32 <= double(out.size()); g_next32 += 48000.0 * 60000.0 / s.bpm_milli / 8)
                sy_gen_tick32(&s, g_step32++);
            sy_tick(&s);
            gen_link(s);
        }
    }
}

// f0 of x[a, b) from the FFT peak, refined by the neighbours (Hann window)
double f0_of(const std::vector<float>& x, size_t a, size_t n) {
    std::vector<std::complex<double>> X(n);
    for (size_t i = 0; i < n; ++i)
        X[i] = x[a + i] * (0.5 - 0.5 * std::cos(2 * M_PI * i / n));
    wt::fft(X, false);
    size_t k = 2;
    for (size_t i = 2; i < n / 2; ++i)
        if (std::abs(X[i]) > std::abs(X[k]))
            k = i;
    const double l = std::abs(X[k - 1]), c = std::abs(X[k]), r = std::abs(X[k + 1]);
    const double d = 0.5 * (l - r) / (l - 2 * c + r);
    return (k + d) * 48000.0 / n;
}
// f0 of a sine-like x[a, a + n) from its rising zero crossings (interpolated)
double f0_zc(const std::vector<float>& x, size_t a, size_t n) {
    double first = -1, last = -1;
    int count = 0;
    for (size_t i = a + 1; i < a + n; ++i)
        if (x[i - 1] < 0 && x[i] >= 0) {
            const double t = (i - 1) + x[i - 1] / (x[i - 1] - x[i]);
            if (first < 0)
                first = t;
            else
                ++count;
            last = t;
        }
    return count > 0 ? count * 48000.0 / (last - first) : 0;
}
double rms(const std::vector<float>& x, size_t a, size_t n) {
    double s = 0;
    for (size_t i = a; i < a + n && i < x.size(); ++i)
        s += double(x[i]) * x[i];
    return std::sqrt(s / n);
}
double hf_ratio(const std::vector<float>& x, size_t a, size_t n, double fc) {  // energy above fc / total
    std::vector<std::complex<double>> X(n);
    for (size_t i = 0; i < n; ++i)
        X[i] = x[a + i] * (0.5 - 0.5 * std::cos(2 * M_PI * i / n));
    wt::fft(X, false);
    double hi = 0, all = 0;
    for (size_t i = 1; i < n / 2; ++i) {
        const double e = std::norm(X[i]);
        all += e;
        if (i * 48000.0 / n > fc)
            hi += e;
    }
    return hi / (all + 1e-30);
}

int fails = 0;
void check(bool ok, const char* what) {
    std::printf("  %-58s %s\n", what, ok ? "ok" : "FAIL");
    if (!ok)
        ++fails;
}
}  // namespace

static sy_table g_tabs[SY_MAX_TABLES];
static int g_ntab;

// the firmware's built-in tables into mem, and a check of the builder against the model
static void build_tables() {
    wt_init();
    uint32_t a = kBase;
    std::vector<int16_t> x(WT_N0);
    for (int t = 0; t < wt_builtin_count(); ++t) {
        sy_table& T = g_tabs[g_ntab++];
        std::snprintf(T.name, sizeof T.name, "%s", wt_builtin_name(t));
        T.frames = uint16_t(wt_builtin_frames(t));
        wt_layout(a, T.frames, T.lvl);
        for (int f = 0; f < T.frames; ++f) {
            wt_builtin_frame(t, f, x.data());
            int16_t* dst[SY_LEVELS] = {};
            for (int k = 1; k < SY_LEVELS; ++k)
                dst[k] = reinterpret_cast<int16_t*>(&mem[T.lvl[k] + uint32_t(f) * wt_level_size(k)]);
            wt_build_frame(x.data(), dst);
        }
        a += wt_words(T.frames);
    }
    // the model's "basic" (same shapes, 64 frames): every level of a few frames
    wt::Table M = wt::builtin("basic", 64, 2048, 256);
    double worst = 1e9;
    for (int f : {0, 13, 21, 42, 63})
        for (int k = 1; k < SY_LEVELS; ++k) {
            const int N = wt_level_size(k);
            double se = 0, ss = 0;
            for (int i = 0; i < N; ++i) {
                const double ref = M.at(k, f, i) * 0.78;  // the firmware's headroom
                const double got = int16_t(mem[g_tabs[0].lvl[k] + uint32_t(f) * N + i]) / 32768.0;
                se += (got - ref) * (got - ref);
                ss += ref * ref;
            }
            const double snr = 10 * std::log10(ss / (se + 1e-30));
            if (std::getenv("WTDBG") && snr < 70)
                std::printf("  frame %d level %d: %.1f dB (ref[1] %.4f got %.4f, ref[5] %.4f got %.4f)\n", f, k, snr,
                            M.at(k, f, 1) * 0.78, int16_t(mem[g_tabs[0].lvl[k] + uint32_t(f) * N + 1]) / 32768.0,
                            M.at(k, f, 5) * 0.78, int16_t(mem[g_tabs[0].lvl[k] + uint32_t(f) * N + 5]) / 32768.0);
            worst = std::min(worst, snr);
        }
    std::printf("tables: %d built-in, %u words; firmware levels vs the model: worst %.1f dB\n", g_ntab,
                a - kBase, worst);
    check(worst > 70, "the integer FFT's levels match the model's (> 70 dB)");
}

static void fresh(sy_state& s) {
    sy_init(&s, kFsQ16, hw_write);
    sy_set_tables(&s, g_tabs, g_ntab);
    sy_hw_reset(&s);
    gen_reset(s);
}

static void set(sy_state& s, const char* name, double v) {
    const int p = sy_param_of(name);
    if (p < 0) {
        std::printf("unknown param %s\n", name);
        ++fails;
        return;
    }
    sy_set_natural(&s, p, int32_t(std::lrint(v * 65536)));
}

static void save(const char* name, size_t from) {
    std::system("mkdir -p ../build/synth");
    std::vector<float> y(out.begin() + from, out.end());
    wav::write(std::string("../build/synth/fw_") + name + ".wav", y, 48000);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const std::string only = argc > 1 ? argv[1] : "";
    top = new Vsynth_top;
    mem.assign(size_t(16) << 20, 0);
    scales_init();
    build_tables();
    top->rst = 1;
    for (int i = 0; i < 8; ++i)
        cycle();
    top->rst = 0;
    {   // scales and tunings (pure arithmetic): a maqam in quarter tones, Bohlen-Pierce, Partch, harmonic
        auto st = [](const char* sc, const char* tu, int deg) {
            int a = -1, b = -1;
            for (int i = 0; i < scales_count(); ++i)
                if (!std::strcmp(scale_name(i), sc)) a = i;
            for (int i = 0; i < tunings_count(); ++i)
                if (!std::strcmp(tuning_name(i), tu)) b = i;
            return (a < 0 || b < 0) ? -1e9 : scale_pitch_q16(a, b, 0, deg) / 65536.0 - 60;
        };
        std::printf("scales: %d scales, %d tunings; rast 2 = %.3f, bp chromatic 13 = %.3f, partch_o1 1 = %.3f,"
                    " harmonic chromatic 2 = %.3f, major -1 = %.3f\n", scales_count(), tunings_count(),
                    st("rast", "et12", 2), st("chromatic", "bp", 13), st("partch_o1", "partch", 1),
                    st("chromatic", "harmonic", 2), st("major", "et12", -1));
        check(std::fabs(st("rast", "et12", 2) - 3.5) < 1e-3, "rast (24 steps, et12 selected): degree 2 = 3.5 semitones");
        check(std::fabs(st("chromatic", "bp", 13) - 19.0196) < 1e-3, "Bohlen-Pierce: 13 steps = a 3:1");
        check(std::fabs(st("partch_o1", "partch", 1) - 12 * std::log2(9.0 / 8)) < 1e-3, "partch_o1 in Partch's 43: 9/8");
        check(std::fabs(st("chromatic", "harmonic", 2) - 12 * std::log2(3.0)) < 1e-3, "harmonic series: key 2 = the 3rd harmonic");
        check(std::fabs(st("major", "et12", -1) + 1) < 1e-3, "below the root: major degree -1 = B");
    }
    static sy_state s;
    fresh(s);
    samples(s, 64);

    auto run = [&](const char* name, std::function<void()> f) {
        if (!only.empty() && only != name)
            return;
        std::printf("%s\n", name);
        fresh(s);
        samples(s, 256);
        f();
    };

    run("saw_a3", [&] {  // the saw table, filter open: pitch, level, release to silence
        set(s, "aTable", 1);
        const size_t a = out.size();
        sy_note_on(&s, 57, 100, 0);
        samples(s, 24000);
        sy_note_off(&s, 57, 0);
        samples(s, 9600);
        save("saw_a3", a);
        const double f = f0_of(out, a + 4000, 16384), r = rms(out, a + 4000, 16384), tail = rms(out, out.size() - 2000, 2000);
        std::printf("  f0 %.2f Hz (220), rms %.3f, tail rms %.2e, writes %u\n", f, r, tail, s.writes);
        check(std::fabs(f - 220) < 0.3, "pitch of MIDI 57 = 220 Hz");
        check(r > 0.05 && r < 0.5, "level");
        check(tail < 1e-4, "silent after the release");
    });

    run("filter_lp", [&] {  // a low cutoff takes the highs away; res up stays bounded
        set(s, "aTable", 1);
        const size_t a = out.size();
        sy_note_on(&s, 45, 127, 0);
        samples(s, 8000);
        const double open = hf_ratio(out, a + 2000, 4096, 2000);
        set(s, "cutoff", 400);
        samples(s, 8000);
        const double closed = hf_ratio(out, out.size() - 4096, 4096, 2000);
        set(s, "res", 8);
        samples(s, 8000);
        const double r = rms(out, out.size() - 4096, 4096);
        save("filter_lp", a);
        std::printf("  energy above 2 kHz: open %.3f, 400 Hz %.5f; resonant rms %.3f\n", open, closed, r);
        check(closed < open * 0.05, "400 Hz low-pass removes the highs");
        check(r > 0.01 && r < 1.0, "resonant SVF stays bounded");
    });

    run("ladders", [&] {  // Moog and TB-303 slots: sound, bounded, with resonance
        set(s, "aTable", 1);
        const size_t a = out.size();
        for (int m = 1; m <= 2; ++m) {
            set(s, "slot1", m);
            set(s, "cutoff", 800);
            set(s, "res", 5);
            sy_note_on(&s, 48, 110, 0);
            samples(s, 12000);
            const double r = rms(out, out.size() - 6000, 6000);
            std::printf("  %s rms %.3f\n", m == 1 ? "moog" : "tb303", r);
            check(r > 0.005 && r < 1.0 && std::isfinite(r), m == 1 ? "Moog slot sounds, bounded" : "TB-303 slot sounds, bounded");
            sy_note_off(&s, 48, 0);
            samples(s, 4800);
        }
        save("ladders", a);
    });

    run("scale_degree", [&] {  // keys through the major scale; the harmony generator's degrees
        set(s, "aTable", 4);  // sine
        set(s, "scaleMap", 1);
        set(s, "scale", 0);
        const size_t a = out.size();
        sy_note_on(&s, 62, 100, 0);  // key 62 = degree 2 = E4
        samples(s, 12000);
        const double f1 = f0_zc(out, out.size() - 8192, 8192);
        sy_note_off(&s, 62, 0);
        samples(s, 2400);
        set(s, "scaleMap", 0);
        sy_note_on(&s, 64 + 4, 100, 1);  // degree 4 = G4, whatever scaleMap says
        samples(s, 12000);
        const double f2 = f0_zc(out, out.size() - 8192, 8192);
        sy_note_off(&s, 68, 1);
        set(s, "tuning", 1);  // just: degree 4 = 3/2 over C4
        sy_note_on(&s, 64 + 4, 100, 1);
        samples(s, 12000);
        const double f3 = f0_zc(out, out.size() - 8192, 8192);
        save("scale_degree", a);
        std::printf("  key 62 -> %.2f Hz (329.63), degree 4 -> %.2f Hz (392.00), just -> %.2f Hz (392.44)\n", f1, f2, f3);
        check(std::fabs(f1 - 329.63) < 0.5, "scaleMap: key 62 = degree 2 = E4");
        check(std::fabs(f2 - 392.00) < 0.5, "degree note 4 = G4");
        check(std::fabs(f3 - 261.626 * 1.5) < 0.5, "just tuning: the fifth is 3/2");
    });

    run("harm_offset_diatonic", [&] {  // the harmony offset on MIDI notes without scaleMap: by scale degrees
        set(s, "aTable", 4);
        set(s, "scaleMap", 0);
        set(s, "scale", 0);
        set(s, "tuning", 0);
        const size_t a = out.size();
        auto freq = [&](int note, int ofs) {
            sy_set_harm_offset(&s, ofs);
            sy_note_on(&s, note, 100, 0);
            samples(s, 12000);
            const double f = f0_zc(out, out.size() - 8192, 8192);
            sy_note_off(&s, note, 0);
            samples(s, 2400);
            return f;
        };
        const double e2 = freq(64, 2), em1 = freq(64, -1), cs2 = freq(61, 2), b3 = freq(71, 3);
        sy_set_harm_offset(&s, 0);
        save("harm_offset", a);
        std::printf("  E4+2 -> %.2f Hz (G4 392.00), E4-1 -> %.2f (D4 293.66), C#4+2 -> %.2f (F4 349.23), "
                    "B4+3 -> %.2f (E5 659.26)\n", e2, em1, cs2, b3);
        check(std::fabs(e2 - 392.00) < 0.6 && std::fabs(em1 - 293.66) < 0.5, "E4 moves by degrees: +2 = G4, -1 = D4");
        check(std::fabs(cs2 - 349.23) < 0.5, "C#4 (between degrees) + 2 degrees = F4");
        check(std::fabs(b3 - 659.26) < 0.8, "B4 + 3 degrees = E5 (across the octave, in the key)");
    });

    run("arp_offset", [&] {  // the note-offset CC moves a held note (scale degrees with scaleMap)
        set(s, "aTable", 4);
        set(s, "scaleMap", 1);
        sy_note_on(&s, 60, 100, 0);
        samples(s, 6000);
        const double f0 = f0_zc(out, out.size() - 4096, 4096);
        set(s, "noteOffset", 4);  // 4 degrees up: G4
        samples(s, 6000);
        const double f1 = f0_zc(out, out.size() - 4096, 4096);
        std::printf("  held C4 %.2f Hz, offset +4 degrees %.2f Hz\n", f0, f1);
        check(std::fabs(f0 - 261.63) < 0.5 && std::fabs(f1 - 392.0) < 0.5, "noteOffset steps the held note in degrees");
    });

    run("harm_offset", [&] {  // harmony offset mode: the chord's root on the MIDI notes
        set(s, "aTable", 4);
        set(s, "scaleMap", 1);
        sy_note_on(&s, 60, 100, 0);
        samples(s, 6000);
        sy_set_harm_offset(&s, 4);  // degree 4: G4, the held note follows
        samples(s, 6000);
        const double f1 = f0_zc(out, out.size() - 4096, 4096);
        sy_note_off(&s, 60, 0);
        samples(s, 2400);
        set(s, "scaleMap", 0);
        set(s, "scale", 1);  // C minor
        sy_set_harm_offset(&s, 2);
        sy_note_on(&s, 55, 100, 0);  // G3 + 2 degrees of C minor = Bb3
        samples(s, 6000);
        const double f2 = f0_zc(out, out.size() - 4096, 4096);
        sy_note_off(&s, 55, 0);
        samples(s, 2400);
        sy_set_harm_offset(&s, 0);
        set(s, "porta", 0.5);  // a long glide: a note that came with the trig jumps anyway
        set(s, "portaAlways", 1);
        sy_note_on(&s, 55, 100, 0);
        samples(s, 64);           // one tick into the note: the trig's offset arrives
        sy_set_harm_offset(&s, 2);
        samples(s, 2400);
        const double f3 = f0_zc(out, out.size() - 2048, 2048);
        sy_set_harm_offset(&s, -2); // held a while: glides (an old note), G3 - 2 degrees = Eb3
        samples(s, 960);
        const double f4 = f0_zc(out, out.size() - 960, 960);
        std::printf("  C4 + 4 degrees %.2f Hz (392.00), G3 + 2 degrees of C minor %.2f Hz (233.08), "
                    "young note jumps %.2f Hz (233.08), old note glides %.2f Hz (between 155.6 and 233.1)\n",
                    f1, f2, f3, f4);
        check(std::fabs(f1 - 392.0) < 0.5, "offset 4 degrees moves the held note (scaleMap)");
        check(std::fabs(f2 - 233.08) < 0.5, "without scaleMap: moved by degrees of the scale");
        check(std::fabs(f3 - 233.08) < 0.8, "a note started with the trig takes the offset at once");
        check(f4 > 160 && f4 < 228, "a held note glides to the new chord");
        sy_note_off(&s, 55, 0);
        set(s, "porta", 0);
        set(s, "portaAlways", 0);
        sy_set_harm_offset(&s, 0);
    });

    run("glide_legato", [&] {  // mono legato: the second note glides, no new attack
        set(s, "aTable", 4);
        set(s, "mono", 1);
        set(s, "legato", 1);
        set(s, "porta", 0.2);
        const size_t a = out.size();
        sy_note_on(&s, 57, 100, 0);
        samples(s, 9600);
        sy_note_on(&s, 69, 100, 0);
        samples(s, 960);  // 20 ms into a 200 ms glide: in between
        const double mid = f0_zc(out, out.size() - 1024, 1024);
        samples(s, 19200);
        const double end = f0_zc(out, out.size() - 8192, 8192);
        save("glide_legato", a);
        std::printf("  20 ms in %.1f Hz, after %.2f Hz (440)\n", mid, end);
        check(mid > 230 && mid < 420, "gliding");
        check(std::fabs(end - 440) < 0.5, "arrives at 440 Hz");
    });

    run("poly_unison", [&] {  // three voices, unison 4 on both oscillators, warps; cycles stay in budget
        set(s, "aTable", 0);
        set(s, "bOn", 1);
        set(s, "bTable", 3);
        set(s, "aUnison", 4);
        set(s, "bUnison", 4);
        set(s, "aDetune", 0.3);
        set(s, "aWarp", 7);
        set(s, "aWarpAmt", 0.4);
        set(s, "bWarp", 14);  // FM from A
        set(s, "bWarpAmt", 0.2);
        set(s, "mod3Amt", 0.5);  // lfo2 -> aPos
        set(s, "aPos", 0.5);
        set(s, "filtOn", 1);
        set(s, "morphX", 0.5);
        set(s, "cutoff", 3000);
        const size_t a = out.size();
        const uint32_t w0 = s.writes;
        for (int n : {48, 55, 60})
            sy_note_on(&s, n, 100, 0);
        samples(s, 24000);
        const double r = rms(out, out.size() - 12000, 12000);
        save("poly_unison", a);
        const double wpt = double(s.writes - w0) / (24000 / SY_TICK);
        std::printf("  rms %.3f, osc cycles max %u, filter %u, %.1f register writes per tick\n", r, top->osc_cyc_max,
                    top->filt_cyc_max, wpt);
        check(r > 0.02 && r < 1.0, "three voices sound");
        check(top->osc_cyc_max < 1024 && top->filt_cyc_max < 1024, "within the cycle budget");
    });

    run("lab", [&] {  // exploring: LAB_SET="name=value,...", LAB_CHORD="40,47" (held together), LAB_N samples
        sy_patch_reese(&s);
        set(s, "aTable", 1);
        set(s, "bTable", 0);
        auto kv = [&](const char* env, std::function<void(const std::string&, const std::string&)> f) {
            const char* e = std::getenv(env);
            if (!e) return;
            std::string all = e;
            for (size_t p0 = 0; p0 < all.size();) {
                size_t c = all.find(',', p0);
                if (c == std::string::npos) c = all.size();
                const std::string it = all.substr(p0, c - p0);
                const size_t eq = it.find('=');
                f(eq == std::string::npos ? it : it.substr(0, eq), eq == std::string::npos ? "" : it.substr(eq + 1));
                p0 = c + 1;
            }
        };
        if (const char* f = std::getenv("LAB_PRESET")) {  // a preset file's patch first (as the board applies it)
            std::ifstream in(f);
            const std::string txt((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            static sy_preset pr;
            char err[64];
            if (spr_parse(&pr, txt.data(), int(txt.size()), err, sizeof err)) {
                for (int p = 0; p < SP_NUM; ++p)
                    if (spr_saved(p))
                        sy_set_knob(&s, p, pr.knob[p]);
                std::printf("  preset %s (tables %s / %s: the built-ins set by LAB_SET stand in)\n", pr.name, pr.table[0],
                            pr.table[1]);
            } else
                std::printf("  %s: %s\n", f, err);
        }
        kv("LAB_SET", [&](const std::string& k, const std::string& v) { set(s, k.c_str(), std::atof(v.c_str())); });
        std::vector<int> notes;
        kv("LAB_CHORD", [&](const std::string& k, const std::string&) { notes.push_back(std::atoi(k.c_str())); });
        if (notes.empty()) notes.push_back(40);
        const int n = std::getenv("LAB_N") ? std::atoi(std::getenv("LAB_N")) : 48000;
        const size_t a = out.size();
        for (int nt : notes) sy_note_on(&s, nt, 110, 0);
        samples(s, n);
        for (int nt : notes) sy_note_off(&s, nt, 0);
        samples(s, 4800);
        save("lab", a);
        const size_t b = a + 4800, e = a + n;  // the held part after the attack
        double peak = 0, mean = 0, d2s = 0;
        int clip = 0;
        std::vector<double> d2;
        for (size_t i = b; i < e; ++i) {
            peak = std::max(peak, double(std::fabs(out[i])));
            mean += out[i];
            clip += std::fabs(out[i]) > 0.999;
            const double d = out[i] - 2 * out[i - 1] + out[i - 2];
            d2.push_back(std::fabs(d));
            d2s += d * d;
        }
        mean /= double(e - b);
        const double d2r = std::sqrt(d2s / double(e - b));
        int spikes = 0;
        for (double d : d2) spikes += d > 8 * d2r;
        std::printf("  rms %.3f, peak %.3f, mean (DC) %+.4f, clipped %d, 2nd-difference spikes %d (> 8x its rms), lag %u\n",
                    rms(out, b, e - b), peak, mean, clip, spikes, (unsigned)top->lag);
    });

    run("sweep", [&] {  // exploring: every preset in LAB_DIR in turn (as presetA moves), a note on each, its level
        const char* dir = std::getenv("LAB_DIR");
        if (!dir) return;
        if (const char* e = std::getenv("LAB_SET")) {
            std::string all = e;
            for (size_t p0 = 0; p0 < all.size();) {
                size_t c = all.find(',', p0);
                if (c == std::string::npos) c = all.size();
                const std::string it = all.substr(p0, c - p0);
                const size_t eq = it.find('=');
                if (eq != std::string::npos) set(s, it.substr(0, eq).c_str(), std::atof(it.substr(eq + 1).c_str()));
                p0 = c + 1;
            }
        }
        std::vector<std::string> files;
        std::vector<int> nums;
        if (const char* l = std::getenv("LAB_LIST"))  // "41,62": these, in this order
            for (const char* q = l; *q; q += std::strcspn(q, ",") + (q[std::strcspn(q, ",")] ? 1 : 0))
                nums.push_back(std::atoi(q));
        else
            for (int n = 0; n < 128; ++n) nums.push_back(n);
        for (int n : nums) {
            char pat[512];
            std::snprintf(pat, sizeof pat, "ls %s/%03d_*.json 2>/dev/null", dir, n);
            if (FILE* f = popen(pat, "r")) {
                char line[512];
                if (std::fgets(line, sizeof line, f)) {
                    line[std::strcspn(line, "\n")] = 0;
                    files.push_back(line);
                }
                pclose(f);
            }
        }
        const int note = std::getenv("LAB_NOTE") ? std::atoi(std::getenv("LAB_NOTE")) : 60;
        const int len = std::getenv("LAB_N") ? std::atoi(std::getenv("LAB_N")) : 9600;
        const size_t sweep0 = out.size();
        static sy_preset pr;
        for (const std::string& f : files) {
            std::ifstream in(f);
            const std::string txt((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            char err[64];
            if (!spr_parse(&pr, txt.data(), int(txt.size()), err, sizeof err)) {
                std::printf("  %s: %s\n", f.c_str(), err);
                continue;
            }
            for (int p = 0; p < SP_NUM; ++p)  // as presets_apply: the changed ones
                if (spr_saved(p) && pr.knob[p] != s.knob[p])
                    sy_set_knob(&s, p, pr.knob[p]);
            const size_t a = out.size();
            sy_note_on(&s, note, 110, 0);
            samples(s, len);
            sy_note_off(&s, note, 0);
            samples(s, 480);
            double pk = 0;
            for (size_t i = a; i < out.size(); ++i) pk = std::max(pk, double(std::fabs(out[i])));
            std::printf("  %3d %-28s rms %.4f peak %.3f  vol %.3f mono %d osc %u filt %u\n", pr.num, pr.name,
                        rms(out, a + len / 4, len * 3 / 4), pk, sy_natural_of(SP_VOLUME, s.knob[SP_VOLUME]),
                        (int)sy_natural_of(SP_MONO, s.knob[SP_MONO]), top->osc_cyc_max, top->filt_cyc_max);
        }
        save("sweep", sweep0);
    });

    run("diff", [&] {  // exploring: LAB_LIST's last preset fresh vs after the others; the registers that differ
        const char* dir = std::getenv("LAB_DIR");
        const char* l = std::getenv("LAB_LIST");
        if (!dir || !l) return;
        std::vector<int> nums;
        for (const char* q = l; *q; q += std::strcspn(q, ",") + (q[std::strcspn(q, ",")] ? 1 : 0))
            nums.push_back(std::atoi(q));
        auto apply = [&](int n) {
            char pat[512];
            std::snprintf(pat, sizeof pat, "cat %s/%03d_*.json", dir, n);
            std::string txt;
            if (FILE* f = popen(pat, "r")) {
                char b[4096];
                size_t k;
                while ((k = std::fread(b, 1, sizeof b, f)) > 0) txt.append(b, k);
                pclose(f);
            }
            static sy_preset pr;
            char err[64];
            if (spr_parse(&pr, txt.data(), int(txt.size()), err, sizeof err)) {
                for (int p = 0; p < SP_NUM; ++p)
                    if (spr_saved(p) && pr.knob[p] != s.knob[p])
                        sy_set_knob(&s, p, pr.knob[p]);
            }
        };
        const int len = 9600;
        auto play = [&](int n) {
            apply(n);
            const size_t a = out.size();
            sy_note_on(&s, 72, 110, 0);
            samples(s, len);
            const double r = rms(out, a + len / 4, len * 3 / 4);
            return r;
        };
        static uint32_t sh0[8192];
        static uint8_t va0[1024];
        static sy_voice v0;
        const double r0 = play(nums.back());
        std::memcpy(sh0, s.shadow, sizeof sh0), std::memcpy(va0, s.valid, sizeof va0), v0 = s.v[0];
        fresh(s);
        samples(s, 256);
        for (size_t i = 0; i + 1 < nums.size(); ++i) {
            play(nums[i]);
            sy_note_off(&s, 72, 0);
            samples(s, 480);
        }
        if (std::getenv("LAB_FRESHVOICE"))  // the last note on an idle voice (its filter lane reset)
            for (auto& v : s.v) v.active = 0;
        const double r1 = play(nums.back());
        std::printf("  fresh rms %.4f, after the others %.4f\n", r0, r1);
        for (uint32_t a = 0; a < 8192; ++a) {
            const int k0 = (va0[a >> 3] >> (a & 7)) & 1, k1 = (s.valid[a >> 3] >> (a & 7)) & 1;
            if (!k0 && !k1) continue;
            if (k0 && k1 && sh0[a] == s.shadow[a]) continue;
            std::printf("  reg %04x: fresh %s%08x  after %s%08x\n", a, k0 ? "" : "(unwritten)", sh0[a], k1 ? "" : "(unwritten)",
                        s.shadow[a]);
        }
        const sy_voice& v1 = s.v[0];
        if (std::getenv("LAB_VOICEMAP"))  // fresh voice 0's oscillators and voice registers vs the after voice
            for (int i = 0; i < SY_VOICES; ++i)
                if (s.v[i].gate) {
                    for (uint32_t r = 0; r < 64; ++r)
                        if (sh0[r] != s.shadow[64 * i + r])
                            std::printf("  osc reg %2u.%2u: fresh v0 %08x  after v%d %08x\n", r >> 5, r & 31, sh0[r], i,
                                        s.shadow[64 * i + r]);
                    for (uint32_t r = 0; r < 16; ++r)
                        if (sh0[0x100 + r] != s.shadow[0x100 + 16 * i + r])
                            std::printf("  voice reg %2u: fresh v0 %08x  after v%d %08x\n", r, sh0[0x100 + r], i,
                                        s.shadow[0x100 + 16 * i + r]);
                    for (uint32_t r = 0; r < 4; ++r)
                        std::printf("  morph weight %u: fresh v0 %08x  after v%d %08x\n", r, sh0[(2 << 11) + r], i,
                                    s.shadow[(2 << 11) + 4 * i + r]);
                    std::printf("  amp: fresh v0 %08x  after v%d %08x\n", sh0[(2 << 11) | 16], i, s.shadow[(2 << 11) | 16 | i]);
                }
        for (int i = 0; i < SY_VOICES; ++i)
            std::printf("  after: voice %d active %d gate %d age %u env1 st %d v %d\n", i, s.v[i].active, s.v[i].gate,
                        s.v[i].age, s.v[i].env[0].st, s.v[i].env[0].v);
        std::printf("  voice 0 fresh: active %d gate %d age %u lev %d/%d pitch %d target %d; after: active %d gate %d age %u lev %d/%d pitch %d target %d\n",
                    v0.active, v0.gate, v0.age, v0.lev[0], v0.lev[1], v0.pitch, v0.target, v1.active, v1.gate, v1.age,
                    v1.lev[0], v1.lev[1], v1.pitch, v1.target);
    });

    run("presets", [&] {  // a patch through JSON and back; the morph between two presets
        set(s, "cutoff", 1234.5);
        set(s, "env1A", 0.0005);
        set(s, "env2R", 2.25);
        set(s, "mono", 1);
        set(s, "aWarp", 3);
        set(s, "lfo2Rate", 7.3);
        set(s, "mod3Amt", -0.4);
        set(s, "liveCutoff", 0.5);  // live: not saved
        static char buf[8192];
        const int len = spr_write(buf, sizeof(buf), s.knob, 7, "test patch", "saw", "reese_x");
        static sy_preset pr;
        char err[64] = "";
        const int ok = spr_parse(&pr, buf, len, err, sizeof(err));
        int worst = 0, wp = -1, unsaved_default = 1;
        for (int p = 0; p < SP_NUM; ++p) {
            if (!spr_saved(p)) {
                unsaved_default &= pr.knob[p] == sy_default_knob(p);
                continue;
            }
            const int d = std::abs(pr.knob[p] - s.knob[p]);
            if (d > worst) worst = d, wp = p;
        }
        std::printf("  %d bytes of JSON, parsed %d (%s), worst knob difference %d (%s), name '%s', tables '%s' '%s'\n",
                    len, ok, err, worst, wp >= 0 ? sy_param_name(wp) : "-", pr.name, pr.table[0], pr.table[1]);
        check(ok && pr.valid && pr.num == 7, "the JSON parses");
        check(worst <= 2, "every saved parameter comes back (within 2 / 65536 of the knob)");
        check(unsaved_default, "live, preset, harmony, table numbers: not in presets (their defaults)");
        check(!std::strcmp(pr.table[0], "saw") && !std::strcmp(pr.table[1], "reese_x") && !std::strcmp(pr.name, "test patch"),
              "names and tables by name");
        // the morph
        static sy_preset a, b;
        for (int p = 0; p < SP_NUM; ++p) a.knob[p] = b.knob[p] = sy_default_knob(p);
        a.valid = b.valid = 1;
        const int pc = sy_param_of("cutoff"), pm = sy_param_of("mono");
        a.knob[pc] = sy_knob_of(pc, 200), b.knob[pc] = sy_knob_of(pc, 3200);
        a.knob[pm] = sy_knob_of(pm, 0), b.knob[pm] = sy_knob_of(pm, 1);
        std::strcpy(a.table[0], "saw"), std::strcpy(b.table[0], "square");
        int32_t K[SP_NUM];
        spr_morph(&a, &b, 16384, K);
        const double c25 = sy_natural_of(pc, K[pc]);
        const int m25 = (int)sy_natural_of(pm, K[pm]);
        spr_morph(&a, &b, 49152, K);
        const double c75 = sy_natural_of(pc, K[pc]);
        const int m75 = (int)sy_natural_of(pm, K[pm]);
        std::printf("  morph 0.25: cutoff %.1f Hz mono %d table %s; 0.75: cutoff %.1f Hz mono %d table %s\n", c25, m25,
                    spr_table(&a, &b, 16384, 0), c75, m75, spr_table(&a, &b, 49152, 0));
        check(std::fabs(c25 - 400) < 2 && std::fabs(c75 - 1600) < 8, "continuous: along the knob (cutoff 200 -> 3200 Hz: 400, 1600)");
        check(m25 == 0 && m75 == 1, "switches: A below the middle, B from it");
        check(!std::strcmp(spr_table(&a, &b, 16384, 0), "saw") && !std::strcmp(spr_table(&a, &b, 49152, 0), "square"),
              "tables: A below the middle, B from it");
        b.valid = 0;
        spr_morph(&a, &b, 49152, K);
        check(std::fabs(sy_natural_of(pc, K[pc]) - 200) < 1, "only A there: A whatever the morph");
        char nm[16];
        spr_clean_name(nm, sizeof(nm), "Big Reese #2!");
        char num[24];
        spr_fmt_num(num, sizeof(num), 0.0005);
        std::printf("  clean name '%s', 0.0005 -> '%s'\n", nm, num);
        check(!std::strcmp(nm, "big_reese__2_") && !std::strcmp(num, "0.0005"), "file names and numbers");
    });

    run("live", [&] {  // the live controls: tune, cutoff, attack, length on the sound
        set(s, "aTable", 1);
        set(s, "mono", 1);
        set(s, "cutoff", 1500);
        auto take = [&](int n) {
            const size_t a = out.size();
            sy_note_on(&s, 45, 110, 0);
            samples(s, n);
            const size_t b = out.size();
            sy_note_off(&s, 45, 0);
            samples(s, 9600);
            return std::make_pair(a, b);
        };
        auto [a0, b0] = take(12000);
        const double f0 = f0_of(out, a0 + 3000, 8192), hf0 = hf_ratio(out, a0 + 2000, 8192, 3000);
        const double early0 = rms(out, a0, 960), tail0 = rms(out, b0 + 2400, 2400);
        set(s, "liveTune", 12);
        auto [a1, b1] = take(12000);
        const double f1 = f0_of(out, a1 + 3000, 8192);
        set(s, "liveTune", 0);
        set(s, "liveCutoff", -1);
        auto [a2, b2] = take(12000);
        const double hf2 = hf_ratio(out, a2 + 2000, 8192, 3000);
        set(s, "liveCutoff", 0);
        set(s, "liveAttack", 1);
        set(s, "liveLength", 1);
        auto [a3, b3] = take(12000);
        const double early3 = rms(out, a3, 960), tail3 = rms(out, b3 + 2400, 2400);
        set(s, "liveAttack", 0);
        set(s, "liveLength", 0);
        std::printf("  f0 %.1f -> tune +12: %.1f Hz; highs %.4f -> cutoff -1: %.5f; first 20 ms %.3f -> attack +1: %.3f;"
                    " 50 ms after the release %.4f -> length +1: %.4f\n", f0, f1, hf0, hf2, early0, early3, tail0, tail3);
        check(std::fabs(f1 / f0 - 2) < 0.01, "liveTune +12 = an octave up");
        check(hf2 < hf0 * 0.2, "liveCutoff -1 darkens it");
        check(early3 < early0 * 0.5, "liveAttack +1: a slower attack");
        check(tail3 > tail0 * 2, "liveLength +1: a longer release");
    });

    run("lpg", [&] {  // the low-pass gate struck by a short envelope: opens at once, closes slowly, darkens
        set(s, "aTable", 1);
        set(s, "mono", 1);
        set(s, "slot1", 3);
        set(s, "cutoff", 40);            // closed at rest
        set(s, "mod1Amt", 1);            // env 2 -> cutoff, all the way
        set(s, "env2A", 0.0005), set(s, "env2D", 0.04), set(s, "env2S", 0), set(s, "env2R", 0.04);
        auto strike = [&](int type, double res) {
            set(s, "slot1Type", type);
            set(s, "res", res);
            const size_t a = out.size();
            sy_note_on(&s, 45, 120, 0);
            samples(s, 72000);
            sy_note_off(&s, 45, 0);
            samples(s, 4800);
            return a;
        };
        const char* names[4] = {"both", "vca", "lowpass", "lowpass+"};
        double lv[4][4], hf[4][2], pk[4], t20[4];
        for (int type = 0; type < 4; ++type) {
            const size_t a = strike(type, type >= 2 ? 6 : 0.707);
            save((std::string("lpg_") + (type == 3 ? "lowpass_limiter" : names[type])).c_str(), a);
            const int at[4] = {480, 4800, 14400, 57600};  // 10, 100, 300, 1200 ms
            for (int k = 0; k < 4; ++k)
                lv[type][k] = rms(out, a + at[k], 960);
            t20[type] = 0;  // the pluck: when it has fallen 20 dB from 10 ms
            for (int w = 1; w < 120 && !t20[type]; ++w)
                if (rms(out, a + 480 + 480 * w, 480) < 0.1 * lv[type][0])
                    t20[type] = 10 + 10 * w;
            hf[type][0] = hf_ratio(out, a + 240, 512, 1000);   // 5..16 ms
            hf[type][1] = hf_ratio(out, a + 2880, 512, 1000);  // 60..71 ms
            pk[type] = 0;
            for (size_t i = a; i < out.size(); ++i)
                pk[type] = std::max(pk[type], double(std::fabs(out[i])));
            std::printf("  %-9s rms at 10 / 100 / 300 / 1200 ms %.4f %.4f %.4f %.5f, -20 dB at %.0f ms; above 1 kHz at 5 / 60 ms"
                        " %.3f %.3f; peak %.3f\n", names[type], lv[type][0], lv[type][1], lv[type][2], lv[type][3], t20[type],
                        hf[type][0], hf[type][1], pk[type]);
        }
        for (int type = 0; type < 4; ++type) {
            const std::string n = names[type];
            check(lv[type][0] > 0.02 && pk[type] < 0.98, (n + ": opens at once, no clipping").c_str());
            check(t20[type] >= 80 && t20[type] <= 600,
                  (n + ": a pluck of 80..600 ms from a 40 ms envelope (alone it closes in ~15 ms: the vactrol)").c_str());
            check(lv[type][1] > lv[type][2] && lv[type][3] < 0.05 * lv[type][0], (n + ": closes to near silence").c_str());
        }
        check(hf[0][1] < hf[0][0] * 0.5, "both: darker as it closes");
        check(lv[1][2] < lv[0][2], "VCA: quieter than both as it closes (its gate is the level)");
    });

    run("reese", [&] {  // the power-up patch: a bass line (legato, glide), level without clipping
        sy_patch_reese(&s);
        set(s, "aTable", 1);  // saw
        set(s, "bTable", 0);  // basic (the card's reese table isn't in the simulation)
        if (const char* e = std::getenv("REESE_SET")) {  // debugging: name=value,name=value
            std::string all = e;
            for (size_t p0 = 0; p0 < all.size();) {
                size_t c = all.find(',', p0);
                if (c == std::string::npos) c = all.size();
                const std::string kv = all.substr(p0, c - p0);
                const size_t eq = kv.find('=');
                if (eq != std::string::npos)
                    set(s, kv.substr(0, eq).c_str(), std::atof(kv.c_str() + eq + 1));
                p0 = c + 1;
            }
        }
        const size_t a = out.size();
        const int line[] = {40, 40, 43, 38, 40, 47, 45, 40};
        for (int i = 0; i < 8; ++i) {
            sy_note_on(&s, line[i], 110, 0);
            samples(s, 9000);
            if (i == 3 || i == 7) {  // a gap: a new attack
                sy_note_off(&s, line[i], 0);
                samples(s, 3000);
            } else
                sy_note_off(&s, line[i], 0), samples(s, 0);
        }
        samples(s, 12000);
        save("reese", a);
        double peak = 0;
        for (size_t i = a; i < out.size(); ++i)
            peak = std::max(peak, double(std::fabs(out[i])));
        const double r = rms(out, a, out.size() - a - 12000), hf = hf_ratio(out, a + 2000, 16384, 3000);
        std::printf("  rms %.3f, peak %.3f, energy above 3 kHz %.4f, voices active %d -> build/synth/fw_reese.wav\n",
                    r, peak, hf, sy_active_voices(&s));
        check(r > 0.05 && peak < 0.98, "reese: loud enough, no clipping");
        check(hf < 0.05, "reese: low-passed (a bass)");
    });

    std::printf(fails ? "%d FAILED\n" : "ALL PASS\n", fails);
    delete top;
    return fails ? 1 : 0;
}
