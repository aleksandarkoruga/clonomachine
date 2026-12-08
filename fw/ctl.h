/* A controller's control: what an encoder of the Twister (fw/twister.c) or the E16 (fw/e16.c)
 * acts on, as fw/e16_layout.h lists them, and the board's values behind it. Both controllers turn
 * the same values the same way here; how they step, show and time things is theirs.
 *
 * A value is a state 0..states-1 (a stepped control) or a position Q16 0..65536 (a continuous
 * one): the synth's and the reverb's knobs, a voice's control on its MIDI page's curve (finer than
 * the CCs). The cutter's CCs are states: a stepped one's as the ESP reads it, a plain one's 0..127. */
#ifndef CTL_H
#define CTL_H

#include <stdint.h>

enum { TK_NONE, TK_SYN, TK_VOICE, TK_REV, TK_CUT, TK_SLOT };
struct ctl {
    uint8_t kind, id, voice; /* id: SP_*, MT_*, RK_*, the cutter's CC, an LFO; voice: VI = the instrument's,
                                a slot's index (+ SLOT_AMT: its amount) */
};
#define VI 0xFF
#define S(x) {TK_SYN, SP_##x, 0}
#define V(x) {TK_VOICE, MT_##x, VI}
#define VS(x, v) {TK_VOICE, MT_##x, v}
#define R(x) {TK_REV, RK_##x, 0}
#define C(n) {TK_CUT, n, 0}
#define __ {TK_NONE, 0, 0}
#define SLOT_AMT 16
#define MD(n, j) {TK_SLOT, n, j}            /* LFO n's j-th destination */
#define MA(n, j) {TK_SLOT, n, SLOT_AMT | j} /* and its amount */

/* parameter types (the Twister's brightness, the E16's ring style) */
enum { TY_NONE, TY_VOLUME, TY_PITCH, TY_TIME, TY_NUM };
int ctl_type(int kind, int id);

/* a layout's control for an instrument playing voice `voice`: the voice filled in, an LFO's slot
   with a route as that route's destination or amount (TK_SYN), an empty slot as it is; NULL when
   the control has nothing behind it now (no synth, no cutter channel, an empty slot's amount) */
const struct ctl* ctl_resolve(const struct ctl* lay, int voice, struct ctl* tmp);

int ctl_states(const struct ctl* c);              /* stepped: its states; 0 continuous */
/* the states a turn steps through: ctl_states, but no further than there is something to pick: a
   voice's banks and its bank's samples (the card's library), the synth's scales and tunings
   (fw/scales.c), its wavetable banks and a bank's tables (the card's catalogue); the raw count
   while the board knows none. A switch is still one by ctl_states (a bank of two isn't one). */
int ctl_steps(const struct ctl* c);
int32_t ctl_get(const struct ctl* c);             /* a state, or a position 0..65536 */
void ctl_set(const struct ctl* c, int32_t x);
#define CTL_MAXDET 16
int ctl_detents(const struct ctl* c, int32_t* out); /* a continuous control's detents as positions, ascending */
/* back to its default (the synth's and the reverb's power-up values, a voice's centre, the
   cutter's rhythm and time pages at rest, their switches on; a slot: its route's amount to 0, or
   the route removed); lay: the layout's control (a slot), c: ctl_resolve's. 0 if it has none */
int ctl_default(const struct ctl* lay, const struct ctl* c);

/* the synth's eight mod routes */
#define RT(r, k) (SP_MOD1SRC + 3 * (r) + (k)) /* route r's source (k 0), destination (1), amount (2) */
int ctl_syn_int(int p);                       /* an integer synth parameter's value */
void ctl_syn_int_set(int p, int v);
int ctl_syn_int_hi(int p);
int ctl_slot_route(int n, int j);             /* the j-th route from LFO n with a destination, -1 none */
int ctl_free_route(void);                     /* an empty route, else one at amount 0; -1 none */
void ctl_clear_route(int r);

/* the cutter's CCs as the ESP reads them (esp/cutter/cutter.c) */
int ctl_cut_states(int cc);                   /* 128: plain 0..127 */
int ctl_cut_reads(int cc, int v);             /* the state CC value v is read as */
int ctl_cut_value(int cc, int st);            /* the smallest CC value read as state st */
int ctl_cut_cc(int cc);                       /* its CC now (as forwarded, else the ESP's default) */

#endif
