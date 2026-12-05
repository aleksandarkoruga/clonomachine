// rtl/reverb_unit.v against model/reverb_model.cpp, sample by sample, with fw/reverb_ctl.c
// driving the registers every block as the soft core will. Input: impulses, noise bursts and
// silence; the parameters change on the way (sizes glide, wander, decays).
//   make reverb && ./obj_rv/Vreverb_unit [seconds] [shimmer]
// shimmer: the shimmer on the way (octave, octave + fifth, up + down, feedback up to 0.7, off
// again); without it the shimmer stays off (feedback 0) and the output is the plain plate's.
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "Vreverb_unit.h"
#include "Vreverb_unit___024root.h"
#include "verilated.h"

#include "../model/reverb_model.h"

static Vreverb_unit* dut;
static uint64_t cycles;
static void tick() {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
    ++cycles;
}

static void write_reg(int addr, uint32_t v) {
    dut->we = 1;
    dut->waddr = addr;
    dut->wdata = v;
    tick();
    dut->we = 0;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const double seconds = argc > 1 ? atof(argv[1]) : 3.0;
    const bool shimmer = argc > 2 && std::string(argv[2]) == "shimmer";
    dut = new Vreverb_unit;
    dut->rst = 1;
    for (int i = 0; i < 4; ++i)
        tick();
    dut->rst = 0;
    static ReverbModel m;
    static rv_ctl ctl;
    rv_params p;
    rv_defaults(&p);
    p.rand1 = (int32_t)(0.25 * 65536);
    p.wander = (int32_t)(0.02 * 65536);
    rv_init(&ctl, 48000, 99, &p);
    const int n = (int)(seconds * 48000);
    uint32_t s = 12345;
    int bad = 0, max_busy = 0;
    /* golden files: GOLDEN_DUMP=dir writes the RTL's output, GOLDEN_CHECK=dir compares with it */
    std::vector<int32_t> gold, outs;
    const char* gDump = getenv("GOLDEN_DUMP");
    const char* gCheck = getenv("GOLDEN_CHECK");
    int goldBad = 0;
    if (gCheck) {
        if (FILE* f = fopen((std::string(gCheck) + "/reverb.bin").c_str(), "rb")) {
            int32_t v;
            while (fread(&v, 4, 1, f) == 1)
                gold.push_back(v);
            fclose(f);
        }
    }
    for (int i = 0; i < n; ++i) {
        /* the parameters move now and then: glides, decay changes */
        if (i == n / 4) { p.time = (int32_t)(0.05 * 65536); p.glide = (int32_t)(0.5 * 65536); rv_set(&ctl, &p); }
        if (i == n / 2) { p.decay = (int32_t)(1.5 * 65536); p.hf_decay = (int32_t)(0.3 * 65536); p.glide_mode = 1; rv_set(&ctl, &p); }
        if (i == 3 * n / 4) { p.time = (int32_t)(0.6 * 65536); p.wander = (int32_t)(0.1 * 65536); rv_set(&ctl, &p); }
        if (shimmer && i % (n / 8) == 0) { /* shimmer settings, written between samples */
            const int k = i / (n / 8);
            static const uint32_t fb[8] = {65536, 131071, 98304, 32768, 19661, 0, 16384, 0};
            static const double r0[8] = {2, 2, 2, 1.4983, 2, 2, 2, 2}, r1[8] = {1, 1, 1.4983, 1.4983, 0.5, 0.5, 0.5, 0.5};
            const bool dual = k == 2 || k == 4 || k == 6;
            m.sh_fb = fb[k & 7];
            m.sh_inc[0] = (int32_t)((r0[k & 7] - 1) * 2097152.0);
            m.sh_inc[1] = (int32_t)((r1[k & 7] - 1) * 2097152.0);
            m.sh_dual = dual;
            write_reg(48, m.sh_fb);
            write_reg(49, (uint32_t)m.sh_inc[0]);
            write_reg(50, (uint32_t)m.sh_inc[1]);
            write_reg(51, dual);
        }
        if (i % 256 == 0) { /* the next block's registers, as the soft core writes them */
            rv_block(&ctl, &m.next);
            for (int r = 0; r < 16; ++r) {
                write_reg(r, m.next.target[r]);
                write_reg(16 + r, (uint32_t)m.next.gain[r]);
                write_reg(32 + r, (uint32_t)m.next.pole[r]);
            }
        }
        /* input: impulses, noise bursts, silence */
        int32_t x = 0;
        const int ph = i % 24000;
        if (ph == 0)
            x = 6000000;
        else if (ph > 4000 && ph < 9000) {
            s ^= s << 13, s ^= s >> 17, s ^= s << 5;
            x = (int32_t)(s >> 8) - (1 << 23);
            x >>= 1;
        }
        const int32_t want = m.step(x);
        dut->in = (uint32_t)x & 0xFFFFFF;
        dut->start = 1;
        tick();
        dut->start = 0;
        int busy = 1;
        while (dut->busy) {
            tick();
            ++busy;
            if (busy > 1024) {
                printf("stuck at sample %d\n", i);
                return 1;
            }
        }
        if (busy > max_busy)
            max_busy = busy;
        if (getenv("SHDBG")) {
            auto* r = dut->rootp;
            const int32_t f = ((int32_t)(r->reverb_unit__DOT__sh_f << 14)) >> 14;
            static int shown = 0;
            if (f != m.sh_f && shown++ < 5)
                printf("sample %d: sh_f rtl %d model %d  y0 %d y1 %d  p0 %u/%u p1 %u/%u lp %d/%d\n", i, f, m.sh_f,
                       ((int32_t)(r->reverb_unit__DOT__y0 << 14)) >> 14, ((int32_t)(r->reverb_unit__DOT__y1 << 14)) >> 14,
                       r->reverb_unit__DOT__sh_p0, m.sh_p[0], r->reverb_unit__DOT__sh_p1, m.sh_p[1],
                       ((int32_t)(r->reverb_unit__DOT__sh_lp << 14)) >> 14, m.sh_lp);
        }
        const int32_t got = ((int32_t)(dut->out << 8)) >> 8;
        if (got != want && bad++ < 10)
            printf("sample %d: rtl %d model %d\n", i, got, want);
        outs.push_back(got);
        if (gCheck && ((size_t)i >= gold.size() || gold[i] != got) && goldBad++ < 3)
            printf("sample %d differs from the golden file\n", i);
    }
    if (gDump)
        if (FILE* f = fopen((std::string(gDump) + "/reverb.bin").c_str(), "wb")) {
            fwrite(outs.data(), 4, outs.size(), f);
            fclose(f);
        }
    if (gCheck) {
        printf("golden: %s\n", gold.empty() ? "no file" : goldBad ? "DIFFERS" : "identical");
        if (gold.empty() || goldBad)
            bad = bad ? bad : 1;
    }
    printf("%d samples, %d mismatches, %d cycles per sample at most (budget 1024)\n", n, bad, max_busy);
    delete dut;
    return bad != 0;
}
