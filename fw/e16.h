/* The OXI E16 running our firmware (e16/, e16/proto.h): a port of its own on the USB host, as the
 * Twister's. The board owns every value; this layer sends the E16 its pages, values, lists and views
 * and acts on what its hands do. See e16.c. */
#ifndef E16_H
#define E16_H

#include <stdint.h>

void e16_attach(int on);                            /* fw/usbh.c: it came / went               */
void e16_midi(uint8_t st, uint8_t d1, uint8_t d2);  /* a channel message from it               */
void e16_sysex(const uint8_t* m, int n);            /* a whole SysEx from it, F0 .. F7         */
void e16_poll(void);                                /* main loop                               */
void e16_console(int argc, char** argv);            /* console "e16 ..."                       */
int e16_attached(void);                             /* it answered HELLO                       */

/* what happens elsewhere on the board, for its views (cheap when no E16 is there) */
void e16_voice_trig(int voice, uint32_t pos_q30, int rate_neg); /* a voice started a note / a cut at pos */
void e16_synth_note(int note, int vel);             /* the synth played a note (vel 0: off)     */
void e16_tick32(uint32_t step, int playing);        /* the 32nd clock (fw/esplink.c)            */

#endif
