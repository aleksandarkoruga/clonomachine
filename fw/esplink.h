/* The on-board ESP32 (the break cutter's brain) on its own UART, 3 Mbaud: both ways the SLIP +
 * CRC-8 event frames of include/sampler_events.h. See fw/esplink.c. */
#ifndef ESPLINK_H
#define ESPLINK_H

#include <stdint.h>

struct smp_event;

void esplink_poll(void);                    /* main loop: receive, link timeout, engine ticks */
void esplink_drain(void);                   /* inside SD reads: buffer received bytes only    */
void esplink_midi_tick(uint32_t x);         /* MIDI clock index since start (lost ticks in)   */
void esplink_transport(int start);          /* start / stop, from any source                  */
void esplink_owner(int slot, int cutter);   /* who plays the slot: its cutter or MIDI         */
void esplink_base_buf(int slot, int buf);   /* a voice's sample knob: its cutter's base sample */
void esplink_forward_midi(uint8_t st, uint8_t d1, uint8_t d2); /* the cutter's MIDI channel */
int esplink_cutter_cc(int cc);              /* its CC as last forwarded, -1 none (sent again at link-up) */
int esplink_cutter_default(int cc);         /* what the ESP plays with before a CC came (rhythm, time pages at rest) */
int esplink_cutter_cc_def(int cc);          /* esplink_cutter_cc, else that default */
void esplink_cutter_mod(int cc, int v);     /* a system route's value: sent, not kept (the knob stays) */
void esplink_syn_param(int p, int32_t v);   /* a synth parameter the ESP needs (the harmony generator) */
void esplink_syn_trig(void);                /* a harmony chord step trig (harmTrig)            */
struct smp_event;
void esplink_event(const struct smp_event* e); /* any event to the ESP (the generator LFOs')      */
void esplink_status(void);                  /* console "esp"                                  */
void esplink_console(int argc, char** argv); /* console "esp [sim|crash|log]"                 */
int esplink_link_up(void);                  /* the ESP itself (not the PC stand-in) is linked    */
int esplink_sim(void);                      /* "esp sim 1": the PC stands in for the ESP         */
void esplink_set_sim(int on);
void esplink_sim_event(const struct smp_event* e); /* console frames while the PC stands in   */

#endif
