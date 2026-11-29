/* Onsets by spectral flux: the samples' transients (where notes start, where the cutter jumps),
 * the same code the cards' caches are written with (host/prepare_sd.cpp); its prototype, float
 * reference and scores: host/onset_lab.py "flux". After FluCoMa's
 * OnsetSlice (flucoma-core, BSD-3): Hann-windowed frames of 1024 every 256 samples, the summed
 * rise of the spectrum's magnitudes (spectral flux), minus the median of its last 9 values, an
 * upward crossing of 0.12 of the sample's largest, 35 ms apart; each onset placed on its attack's
 * first sample (the largest 1 ms rise of level near the frame, then the first sample at a quarter
 * of the peak, back to a zero crossing); the start counts when the sample begins loud; the
 * strongest per 1/bins of the sample kept, at most TR_MAX, ascending.
 *
 * Plain C, integer arithmetic (the board's VexRiscv has no FPU; the attack placement compares a
 * few exact sums in doubles). Runs on the board for samples the card's cache doesn't know, and
 * on the PC (host/onset_lab.py --check-board compares it with the float reference). */
#ifndef ONSETS_H
#define ONSETS_H

#include <stdint.h>

#include "transients.h" /* tr_get_fn, TR_MAX, TR_BINS */

#ifdef __cplusplus
extern "C" {
#endif

/* words of scratch the analysis of `frames` samples needs */
uint32_t on_scratch_words(uint32_t frames);
/* onsets of a mono 16-bit sample read through get (0 <= i < frames) into pos (TR_MAX); bins: the
   strongest per 1/bins of the sample (TR_BINS). scratch: on_scratch_words(frames) words. idle
   (may be 0) is called every few frames. Returns the count. */
int on_flux(tr_get_fn get, void* ctx, uint32_t frames, uint32_t sr, uint32_t bins, uint32_t* pos, uint32_t* scratch,
            void (*idle)(void));

#ifdef __cplusplus
}
#endif

#endif
