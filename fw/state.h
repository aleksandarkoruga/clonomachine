/* The playing state kept through power cycles, in the board's SPI flash: see fw/state.c. */
#ifndef STATE_H
#define STATE_H

void state_early(void);                    /* as early as possible, and often during the boot: UP held? */
void state_boot(void);                     /* after the card, the map, synth and reverb: restore */
int state_unsaved(void);                  /* 0 saved, 1 a change not yet saved, 2 changing all along */
void state_poll(void);                     /* main loop: autosave, the UP button */
void state_console(int argc, char** argv); /* console "state ..." */

#endif
