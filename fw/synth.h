/* The wavetable synth on the board (gateware with the synth: CSR sampler_synth_*): its tables in
 * the top 8 MB of the SDRAM (/wavetables/NN_name.wtl prepared on the PC by host/prepare_wt.sh, read
 * only; a few built-ins without them), the control (fw/synth_ctl.c) at its tick, MIDI, OSC, console.
 * Without the synth in the gateware these do nothing. */
#ifndef SYNTH_H
#define SYNTH_H

#include <stdint.h>

struct smp_event;
struct mm_synth;

void synth_init(void);              /* after the card is mounted: tables, registers */
void synth_service(void);           /* main loop: the control tick */
void synth_bpm(uint32_t bpm_milli);
/* MIDI on the synth's channel (the page from /midimap.json) */
void synth_midi(const struct mm_synth* pg, uint8_t status, uint8_t d1, uint8_t d2);
void synth_event(const struct smp_event* e); /* EV_SYN_NOTE, EV_SYN_PARAM, EV_SYN_HOFS, EV_GEN */
void synth_console(int argc, char** argv);   /* console "synth ..." */
int synth_present(void);
void synth_esp_state(void);                  /* the harmony generator's parameters, the generator LFOs to the ESP */
void synth_gen_tick(uint32_t step);          /* the ESP link's 32nd ticks: the synced generator LFOs step */
int synth_lfo_mode_states(int l);            /* lfoNMode's choices now (3, or the generator's modes) */
/* the harmony generator's steps (its note-ons step it in synth_midi with harmTrig 1): the ESP
   link's 32nd ticks (harmTrig 0: the pending offset's step), start / stop */
void synth_harm_tick(uint32_t step);
void synth_harm_transport(void);
/* a parameter's knob (Q16 0..65536, include/synth_params.h), as MIDI and OSC set it (fw/twister.c) */
int32_t synth_knob_get(int p);
void synth_knob_set(int p, int32_t knob);
/* fw/state.c after a power cycle: the presets and the morph first, then the other knobs */
void synth_state_restore(int n, const int* p, const int32_t* knob);
/* keep: the patch as it sounds over preset A or B (the morph's side; nothing in the middle), the
   morph then at that end; undo: the last keep's preset and morph back. 1 A / done, 2 B, 0 nothing,
   -1 failed (fw/twister.c's right side buttons, console "synth keep" / "synth undo") */
int synth_keep(void);
int synth_undo(void);
int32_t synth_source_value(int src);   /* a mod source now (the newest voice's own), -65536..65536 */
/* LFO l's generator's last steps for the E16 (fw/synth_ctl.c sy_gen_trace) */
int synth_gen_trace(int l, uint8_t* v, int max, uint32_t* ver);
const char* synth_table_name(int idx); /* a wavetable by index (bank * 128 + table), NULL none */
int synth_table_count(void);           /* the catalogue's length (its last number + 1; the built-ins'), 0 none */
/* oscillator o's table now, for the E16's view: name, the frame at its position, 128 samples; 0 none */
int synth_table_view(int o, char* name, int nname, int* frame, int* frames, int16_t* x128);

#endif
