/* The plate reverb (rtl/reverb_unit.v) from the soft core: its control (fw/reverb_ctl.c) every
 * 256 samples with the rails' registers written, and the knobs (the RK_* controls of
 * fw/midimap.h). A knob holds 16 bits (0..65536); MIDI CCs, the Twister and the console's "rev"
 * set it in 128 steps, the pitch bend in 14 bits, the 16-bit calls in full. */
#ifndef REVERB_H
#define REVERB_H

#include <stdint.h>

void reverb_init(void);
void reverb_service(void);              /* main loop: a control block every 256 samples */
void reverb_knob(int k, int v);         /* RK_*, 0..127 */
int reverb_knob_value(int k);           /* 0..127, the nearest */
void reverb_knob_q16(int k, int32_t q); /* RK_*, 0..65536 */
int32_t reverb_knob_q16_value(int k);
int32_t reverb_knob_q16_raw(int k);   /* what the plate plays now (a system route's value included) */
int32_t reverb_knob_default_q16(int k); /* its power-up value */
int reverb_knob_states(int k);          /* a choice's states (glideMode 2, shimInterval 3), 0 continuous;
                                           state = the nearest of 0 .. 65536 in n - 1 steps */
void reverb_view(uint32_t rails[16], uint32_t* t60_lo_ms, uint32_t* t60_hi_ms); /* the E16's plate view */
void reverb_status(void);               /* console "rev" */

#endif
