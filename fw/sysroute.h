/* The system routes (include/sysroute_list.h): an LFO or a macro onto the voices, the reverb and
 * the cutter, on top of their knobs.
 *
 * Every destination a route reaches is tracked with its knob as set (the base): each update
 * writes base + the routes' sum to it, reads back what it holds, and when it finds something
 * else there next time, somebody turned the knob (a Twister, the Machinedrum, OSC, the console):
 * that is the new base. A destination no route reaches any more gets its base back. The getters
 * (mapping_slot_get, reverb_knob_q16_value) answer with the base while a route moves it, so the
 * rings, a turn from them and the saved state see the knob, not the modulation. The cutter's CCs
 * are kept by the link as they came (esplink_cutter_cc): a route only sends the modulated value. */
#ifndef SYSROUTE_H
#define SYSROUTE_H

#include <stdint.h>

#define SR_ROUTES 4
enum { SR_KIND_NONE, SR_KIND_VOICE, SR_KIND_REVERB, SR_KIND_CUTTER };

struct sr_route {
    int src, dst; /* include/sysroute_list.h's lists (0 none) */
    int32_t amt;  /* Q16, -65536 .. 65536: of the destination's whole range */
};

/* one update (fw/synth.c, every 4th control tick): the routes and every source's value now
   (src[0] = 0; the LFOs bipolar, the macros 0..1, Q16) */
void sysroute_apply(const struct sr_route r[SR_ROUTES], const int32_t* src);
/* the knob under a route (1: *pos its position, Q16), 0: no route moves it */
int sysroute_base(int kind, int a, int b, int32_t* pos);
int sysroute_dest(int d, int* kind, int* a, int* b); /* destination d (1..SR_NDST): 1 known */
const char* sysroute_dest_name(int d);
const char* sysroute_source_name(int s);
void sysroute_status(void); /* console "routes" */

#endif
