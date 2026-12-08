/* What fw/e16.c asks of the rest of the board beyond the controls (fw/ctl.h): the clock, the link
 * out, and the content of its views. fw/e16_board.c answers on the board; the PC's test bench
 * (host/e16_board_pc.c) answers with stand-ins, so the same fw/e16.c runs in host/e16_sim.py. */
#ifndef E16_BOARD_H
#define E16_BOARD_H

#include <stdint.h>

uint32_t e16b_ms(void);                       /* a millisecond clock                         */
int e16b_send(const uint8_t* m, int n);       /* a SysEx to the E16; 0 if it didn't fit       */
int e16b_room(void);                          /* bytes the link can take now                  */

/* a voice's sample now: its name (without the folder, up to nname-1 characters), its length in
   ms, the overview (128 columns, 0..63 each: the RMS level, the board's choice) and the transients
   (0..16383 of the sample, up to max); returns the transients' count, -1 while it isn't in SDRAM */
int e16b_sample(int voice, char* name, int nname, uint32_t* ms, uint8_t cols[128], uint16_t* tr, int max);
/* the names in a voice's bank for its list: the count, and name idx (NULL past the count) */
int e16b_sample_count(int voice);
int e16b_bank_count(int voice); /* the banks of the voice's library (0: none known yet) */
const char* e16b_sample_name(int voice, int idx);
/* a wavetable's name by index (bank * 128 + table), NULL none */
const char* e16b_table_name(int idx);
/* oscillator o's table now: its name, the frame the position plays, the frame's 128 samples as
   0..126 (63 the zero line); 0 if none */
int e16b_table(int o, char* name, int nname, int* frame, int* frames, uint8_t data[128]);
/* the plate's 16 rails' lengths (samples, Q20) and the lows' and highs' T60 (ms) */
void e16b_plate(uint32_t rails[16], uint32_t* t60_lo_ms, uint32_t* t60_hi_ms);
/* a mod source's value now, -65536..65536 (LFOs, macros; 0 where the board can't tell) */
int32_t e16b_source(int src);
/* LFO l's (0..3) generator's last steps, oldest first, 0..126: how many (0: a classic shape or
   none yet); *ver changes with them (fw/synth_ctl.c sy_gen_trace) */
int e16b_gen_trace(int l, uint8_t* v, int max, uint32_t* ver);

#endif
