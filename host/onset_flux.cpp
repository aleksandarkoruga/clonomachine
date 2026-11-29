// Onsets by spectral flux: see onset_flux.h. A line-for-line port of host/onset_lab.py's "flux"
// (host/onset_lab.py --check-port compares the two on a card's folder).
#include "onset_flux.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <map>
#include <vector>

namespace {

constexpr int kWin = 1024, kHop = 256, kFilter = 9;
constexpr double kThreshold = 0.12, kGapMs = 35;

/* in place, radix 2, forward */
void fft(std::vector<std::complex<double>>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1)
            j ^= bit;
        j ^= bit;
        if (i < j)
            std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = -2 * M_PI / double(len);
        const std::complex<double> wl(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1);
            for (size_t k = 0; k < len / 2; ++k) {
                const std::complex<double> u = a[i + k], v = a[i + k + len / 2] * w;
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

/* the attack's first sample near `around` (onset_lab.py attack_start) */
uint32_t attack_start(const std::vector<double>& x, const std::vector<double>& csum, long around, long span) {
    const long n = long(x.size()), b = 44;
    const long lo = std::max(b * 3, around - span), hi = std::min(n - b, around + span);
    if (hi <= lo)
        return uint32_t(std::max(0L, std::min(n - 1, around)));
    long s0 = lo;
    double best = 0;
    bool first = true;
    for (long s = lo; s < hi; s += b / 2) { /* the largest rise; the first of equals */
        const double e = csum[s + b] - csum[s] + 1.0, before = std::max((csum[s] - csum[s - 3 * b]) / 3, 1.0);
        const double r = std::log(e / before);
        if (first || r > best)
            best = r, s0 = s, first = false;
    }
    double pk = 0;
    for (long i = s0; i < std::min(n, s0 + 2 * b); ++i)
        pk = std::max(pk, std::fabs(x[i]));
    if (pk == 0)
        pk = 1;
    long i = std::max(0L, s0 - b);
    while (i < std::min(n - 1, s0 + 2 * b) && std::fabs(x[i]) < pk / 4)
        ++i;
    for (int k = 0; k < 2 * 64; ++k) {
        if (i <= 0 || x[i] == 0 || (x[i] < 0) != (x[i - 1] < 0))
            break;
        --i;
    }
    return uint32_t(i);
}

}  // namespace

extern "C" int onset_flux(const int16_t* x16, uint32_t n, uint32_t sr, uint32_t bins, uint32_t* pos, int max) {
    if (n < 2 || max <= 0)
        return 0;
    std::vector<double> x(n);
    for (uint32_t i = 0; i < n; ++i)
        x[i] = x16[i];
    /* frames: Hann (numpy's hanning(win + 2) without its zero ends), zero padded at the end */
    const size_t frames = 1 + (n - 1) / kHop, bins_f = kWin / 2 + 1;
    std::vector<double> w(kWin);
    for (int m = 0; m < kWin; ++m)
        w[m] = 0.5 - 0.5 * std::cos(2 * M_PI * (m + 1) / double(kWin + 1));
    std::vector<double> prev(bins_f), cur(bins_f), f(frames);
    std::vector<std::complex<double>> a(kWin);
    for (size_t k = 0; k < frames; ++k) {
        for (int m = 0; m < kWin; ++m) {
            const size_t i = k * kHop + size_t(m);
            a[m] = std::complex<double>(i < n ? x[i] / 32768.0 * w[m] : 0.0, 0.0);
        }
        fft(a);
        for (size_t b = 0; b < bins_f; ++b)
            cur[b] = std::abs(a[b]);
        if (k == 0)
            prev = cur;
        double s = 0;
        for (size_t b = 0; b < bins_f; ++b)
            s += std::max(cur[b] - prev[b], 0.0);
        f[k] = s / double(bins_f);
        prev = cur;
    }
    const double fmax = *std::max_element(f.begin(), f.end());
    if (fmax > 0)
        for (double& v : f)
            v /= fmax;
    /* minus the median of the last 9 (the start padded with the first value) */
    std::vector<double> g(frames), win9(kFilter);
    for (size_t k = 0; k < frames; ++k) {
        for (int j = 0; j < kFilter; ++j) {
            const long i = long(k) - (kFilter - 1) + j;
            win9[j] = i < 0 ? f[0] : f[size_t(i)];
        }
        std::nth_element(win9.begin(), win9.begin() + kFilter / 2, win9.end());
        g[k] = f[k] - win9[kFilter / 2];
    }
    /* upward crossings, 35 ms apart, each on its attack */
    std::vector<double> csum(n + 1, 0.0);
    for (uint32_t i = 0; i < n; ++i)
        csum[i + 1] = csum[i] + x[i] * x[i];
    const long gap = std::max(1L, long(kGapMs / 1000 * sr / kHop));
    std::vector<std::pair<uint32_t, double>> on;
    long last = -1000000000L;
    for (size_t k = 1; k < frames; ++k)
        if (g[k] > kThreshold && g[k - 1] <= kThreshold && long(k) - last >= gap) {
            const uint32_t p = attack_start(x, csum, long(k) * kHop + kWin / 2, kHop + kWin / 4);
            double st = g[k];
            for (size_t j = k + 1; j < std::min(frames, k + 3); ++j)
                st = std::max(st, g[j]);
            on.push_back({p, st});
            last = long(k);
        }
    /* the start counts when the sample begins loud */
    {
        const uint32_t blk = 64;
        double e0 = 0, allmax = 0;
        for (uint32_t i = 0; i < std::min(n, blk); ++i)
            e0 += x[i] * x[i];
        for (double v : x)
            allmax = std::max(allmax, std::fabs(v));
        bool early = false;
        for (auto& o : on)
            early |= o.first < uint32_t(0.03 * 44100);
        if (std::sqrt(e0 / blk) > allmax / 64 && !early)
            on.insert(on.begin(), {0u, 1e9});
    }
    /* the strongest per 1/bins of the sample */
    std::sort(on.begin(), on.end());
    std::map<uint64_t, std::pair<uint32_t, double>> best;
    for (auto& o : on) {
        const uint64_t k = bins ? uint64_t(o.first) * bins / std::max<uint32_t>(1, n) : best.size();
        auto it = best.find(k);
        if (it == best.end() || o.second > it->second.second)
            best[k] = o;
    }
    std::vector<uint32_t> out;
    for (auto& kv : best)
        out.push_back(kv.second.first);
    std::sort(out.begin(), out.end());
    const int cnt = std::min<int>(int(out.size()), max);
    for (int i = 0; i < cnt; ++i)
        pos[i] = out[size_t(i)];
    return cnt;
}
