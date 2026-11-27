/* The Midi Fighter Twister on the USB host: a port of its own (fw/usbh.c routes its MIDI here,
 * never to the MIDI map) with MIDI out to it. See twister.c. */
#ifndef TWISTER_H
#define TWISTER_H

#include <stdint.h>

void twister_attach(int on);                              /* fw/usbh.c: it came / went */
void twister_midi(uint8_t st, uint8_t d1, uint8_t d2);    /* a message from it          */
void twister_poll(void);                                  /* main loop                  */
void twister_console(int argc, char** argv);              /* console "twister ..."      */
void twister_state(int* inst, int* bank);                 /* fw/state.c: save ...       */
void twister_state_set(int inst, int bank);               /* ... and restore            */

#endif
