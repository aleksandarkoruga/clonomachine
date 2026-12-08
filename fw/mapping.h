#ifndef MAPPING_H
#define MAPPING_H

#include "../include/sampler_events.h"

void mapping_init(void);                       /* builds the CC/bend LUTs (boot) */
void mapping_event(const struct smp_event* e);
void mapping_cutter_event(const struct smp_event* e); /* from the cutter: its speeds relative to the voice's */

/* MIDI from the US2 USB host (fw/usbh.c): pages from /midimap.json (fw/midimap.h) drive the
   voices; other channels go through the Monomachine table of mapping_event(); MIDI clock
   sets the tempo (g_clock_follow). */
void mapping_midi(uint8_t status, uint8_t d1, uint8_t d2);
void mapping_midi_at(uint8_t status, uint8_t d1, uint8_t d2, uint32_t t); /* t: arrival (engine samples), for the clock */
void mapping_midi_status(void);
void mapping_midimap_load(void);     /* /midimap.json; written with the defaults if missing */
void mapping_midimap_print(void);
void mapping_midimap_defaults(void); /* /midimap.json -> .bak, the defaults written + used */
void mapping_midimap_json(void);     /* the active map between marker lines (host/midimap_web.py) */
void mapping_midimap_names(void);    /* the control names, same */
void mapping_midimap_put(const char* arg, const char* arg2); /* console "mmput" */
extern int g_clock_follow;           /* 1: MIDI clock sets the global bpm                 */
extern int g_cutter_on[];           /* per voice: its 'cutter' control on (on the drums' page the
                                        pitch bend below the centre): the voice is played by its
                                        cutter on the ESP32, its MIDI notes ignored (the velocity
                                        still sets the volume) */
void mapping_set_cutter(int s, int on); /* the same by hand (console "cutter") */
/* a voice's MIDI-page control t (MT_*) for fw/twister.c: continuous ones at a position Q16
   0..65536 over the knob's 0..127 (finer than the CCs), stepped ones a state 0..states-1 */
int mapping_slot_states(int t);      /* 0: continuous */
int32_t mapping_slot_detent(int t);  /* the position of 1 (rate, pitch, amp, volume) or 0 (randomPitch), -1 none */
int32_t mapping_slot_pos(int s, int t, int32_t natural_q16); /* a value's knob position (detents), -1 none */
double mapping_slot_natural(int s, int t, int32_t pos); /* a continuous control's value at pos, natural units */
int32_t mapping_slot_get(int s, int t);     /* the knob as set (under a system route too) */
int32_t mapping_slot_get_raw(int s, int t); /* what the voice plays now, a route's value included */
void mapping_slot_set(int s, int t, int32_t x);
void mapping_slot_mod(int s, int t, int32_t pos); /* fw/sysroute.c: a continuous control's sound only */
int mapping_cutter_channel(void);    /* the cutter's MIDI channel 1..16, 0 none */

#endif
