/* Synth presets: the patch as JSON and the morph between two of them. No card, no hardware here
 * (fw/synth.c reads and writes /presets/NNN_name.json; host-testable):
 *
 *   {
 *     "preset": 5,
 *     "name": "reese techstep",
 *     "a_table": "saw",              the oscillators' wavetables by name (optional)
 *     "b_table": "reese_techstep",
 *     "params": { "volume": 0.35, "mono": 1, "cutoff": 750, ... }
 *   }
 *
 * "params": natural units (as OSC /synth/<name>), every patch parameter; a missing one is its
 * default, an unknown one is skipped. Not in presets: the live controls (live*, preset*), the
 * harmony generator (harmony, harm*), modwheel / aftertouch, and the table numbers (aTable,
 * bTable, aBank, bBank: the names stand for them, the catalogue's order may change).
 *
 * Morph m (Q16, 0 = A .. 1 = B): continuous parameters on the knob, integers (switches, modes,
 * models, counts) and the tables from A below the middle, from B from it. */
#ifndef SYNTH_PRESET_H
#define SYNTH_PRESET_H

#include <stdint.h>

#include "../include/synth_params.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SPR_NAME 40
#define SPR_TNAME 28

struct sy_preset {
    int valid, num;
    char name[SPR_NAME];
    char table[2][SPR_TNAME]; /* "" = not given */
    int32_t knob[SP_NUM];     /* the saved parameters; the others hold their defaults */
};

int spr_saved(int p); /* 1: the parameter belongs to presets */
/* txt[0..len) -> pr (pr->num from "preset", else unchanged); 1 ok, 0 with a message in err */
int spr_parse(struct sy_preset* pr, const char* txt, int len, char* err, int errn);
/* the patch knob[] as JSON into buf (n bytes); returns the length, 0 if it doesn't fit */
int spr_write(char* buf, int n, const int32_t* knob, int num, const char* name, const char* a_table, const char* b_table);
/* the morph of the valid ones of a, b into knob[] (saved parameters only; neither valid: nothing) */
void spr_morph(const struct sy_preset* a, const struct sy_preset* b, int32_t m, int32_t* knob);
/* the table name oscillator osc (0 A, 1 B) gets at morph m; "" none */
const char* spr_table(const struct sy_preset* a, const struct sy_preset* b, int32_t m, int osc);
/* a file-name-safe version of a preset name: lowercase a-z 0-9 _ -, others '_', at most n-1 */
void spr_clean_name(char* out, int n, const char* in);
/* a number for JSON: up to 6 decimals, trailing zeros dropped (no printf floats needed) */
int spr_fmt_num(char* out, int n, double x);

#ifdef __cplusplus
}
#endif

#endif
