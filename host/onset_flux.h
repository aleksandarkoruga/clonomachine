// Onsets by spectral flux, for the card's transient caches (host/prepare_sd.cpp): the detector
// host/onset_lab.py calls "flux", where it is compared with the board's own (fw/transients.c)
// and scored on the drums. After FluCoMa's OnsetSlice (flucoma-core, BSD-3): Hann-windowed
// FFT frames (1024, hop 256), the mean rise of the magnitudes (spectral flux) scaled to the
// file's largest, minus the median of its last 9 values, an upward crossing of 0.12, 35 ms apart;
// each onset placed on its attack's first sample (the largest 1 ms rise of level near the frame,
// then as fw/transients.c's refine: the first sample at a quarter of the peak, back to a zero
// crossing); the start counts when the sample begins loud; the strongest per 1/bins of the
// sample kept, at most `max`, ascending.
#ifndef ONSET_FLUX_H
#define ONSET_FLUX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int onset_flux(const int16_t* x, uint32_t n, uint32_t sr, uint32_t bins, uint32_t* pos, int max);

#ifdef __cplusplus
}
#endif

#endif
