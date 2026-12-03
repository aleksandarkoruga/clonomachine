/* The board's eight LEDs: boot stages, then status (fw/leds.c). */
#ifndef LEDS_H
#define LEDS_H

#include <stdint.h>

/* boot stages, one LED each */
enum { LB_CARD, LB_INDEX, LB_MIDIMAP, LB_TABLES, LB_PRESETS, LB_ESP, LB_USB, LB_READY };

void leds_init(void);          /* the LiteX chaser stops: all dark */
void leds_boot_done(int stage);
void leds_boot_loop(void);     /* the main loop starts: the ESP and USB stages are watched there */
void leds_service(void);       /* main loop and loader breaks */
void leds_midi(void);          /* a MIDI message came (not clock / active sensing) */
void leds_sd(void);            /* a card read or write */
void leds_transport(int playing);
void leds_report(void);       /* console leds: what they show */

#endif
