/* The E16's pages (e16/, e16/proto.h): each instrument's controls in pages of 16, as the E16's
 * encoders sit (1..16 row by row), related ones in a row.
 *
 * The Midi Fighter Twister (fw/twister.c) has the same pages as its four banks. Every parameter
 * is in one place only, and the ones the Machinedrum plays are left out: the synth's six live
 * controls (attack, length, tune, cutoff, mod depth, position) and its presets A / B with their
 * morph (fw/midimap.c). So:
 *   the four reverb sends are on the reverb page only (not on the voices or the synth's voice),
 *   scale, tuning, root and scale map on the harmony page only (not on the filter's),
 *   the cutter's switch for voice 0 on the cutter page only (not on the drums').
 *
 * The includer defines struct ctl and S() V() VS() R() C() __ as fw/twister.c does, and MD() MA()
 * (an LFO's destination slots, below).
 * host/e16_sim.py reads this file. */
#ifndef E16_LAYOUT_H
#define E16_LAYOUT_H

#define E16_PAGES_MAX 4
#define E16_NCTL (E16_PAGES_MAX * 16)

/* a sampler voice (drums, melody 1, 2) */
static const struct ctl E_VOICE[E16_NCTL] = {
    V(BUFNUM), V(BANK), V(RATE), V(PITCH),             /* page 1 */
    V(GATE), V(VOLUME), V(AMP), V(ALGO),               /* algo: granular or phase vocoder */
    V(REPEATS), V(INTERVAL), V(PROB), V(SEPARATION),   /* stutter */
    V(OVERLAP), V(GRAINDUR), V(RANDPOS), V(RANDOMPITCH),
    V(PVTRANSIENT), V(TEMPOLOCK), V(BGADVANCE), V(PAULSTRETCH), /* page 2 */
    V(ENVHOLD), V(NOTEMODE), V(MAXGRAINS), V(OUT),
    V(ATTACK), V(RELEASE), __, __,                     /* the gate's rise and fall */
};
/* the synth: oscillators and the voice */
static const struct ctl E_OSC[E16_NCTL] = {
    S(A_ON), S(A_TABLE), S(A_BANK), S(A_LEVEL),         /* page 1: oscillator A */
    S(A_OCT), S(A_SEMI), S(A_FINE), S(A_POS),
    S(A_WARP), S(A_WARPAMT), S(A_WARP2), S(A_WARP2AMT),
    S(A_UNISON), S(A_DETUNE), S(A_BLEND), S(A_SMOOTH),
    S(B_ON), S(B_TABLE), S(B_BANK), S(B_LEVEL),         /* page 2: B, in A's places */
    S(B_OCT), S(B_SEMI), S(B_FINE), S(B_POS),
    S(B_WARP), S(B_WARPAMT), S(B_WARP2), S(B_WARP2AMT),
    S(B_UNISON), S(B_DETUNE), S(B_BLEND), S(B_SMOOTH),
    S(A_PHASE), S(A_RAND), S(A_FILT), __,               /* page 3: phases, routing, sub, noise */
    S(B_PHASE), S(B_RAND), S(B_FILT), __,
    S(SUB_ON), S(SUB_LEVEL), S(SUB_OCT), S(SUB_SHAPE),
    S(NOISE_ON), S(NOISE_LEVEL), S(SUB_FILT), S(NOISE_FILT),
    S(VOLUME), S(PITCH), S(NOTEOFFSET), __,             /* page 4: the voice */
    S(MONO), S(LEGATO), S(PORTA), S(PORTAALWAYS),
    S(BENDRANGE), S(ARPRETRIG), __, __,
};
/* the synth: filter, envelopes */
static const struct ctl E_FILTER[E16_NCTL] = {
    S(CUTOFF), S(RES), S(DRIVE), S(FILTKEY),            /* page 1: the filter */
    S(MORPHX), S(MORPHY), S(FILT_ON), __,
    __, __, __, __,
    __, __, __, __,
    S(ENV1A), S(ENV1D), S(ENV1S), S(ENV1R),             /* page 2: the envelopes, one a row */
    S(ENV2A), S(ENV2D), S(ENV2S), S(ENV2R),
    S(ENV3A), S(ENV3D), S(ENV3S), S(ENV3R),
    S(ENV1H), S(ENV2H), S(ENV3H), __,
    S(SLOT3), S(SLOT3TYPE), S(SLOT3OCT), __,            /* page 3: the morph's four filter slots */
    S(SLOT4), S(SLOT4TYPE), S(SLOT4OCT), __,
    S(SLOT1), S(SLOT1TYPE), S(SLOT1OCT), __,
    S(SLOT2), S(SLOT2TYPE), S(SLOT2OCT), __,
};
/* the synth's LFOs: page n is LFO n, its controls in two rows, then its destinations: MD(n, j)
 * and MA(n, j) are the destination and the amount of the j-th route whose source is LFO n (of
 * the synth's eight, in their order); an empty slot makes a route when a destination is picked.
 * A long push on a slot assigns by turning the targets themselves (e16/README.md). */
#define E_LFO_PAGE(n) S(LFO##n##SHAPE), S(LFO##n##RATE), S(LFO##n##SYNC), S(LFO##n##MODE), \
                      S(LFO##n##RISE), S(LFO##n##DELAY), S(LFO##n##PHASE), S(LFO##n##BOUNCE), \
                      MD(n, 0), MA(n, 0), MD(n, 1), MA(n, 1), MD(n, 2), MA(n, 2), MD(n, 3), MA(n, 3)
static const struct ctl E_MOD[E16_NCTL] = {
    E_LFO_PAGE(1), E_LFO_PAGE(2), E_LFO_PAGE(3), E_LFO_PAGE(4),
};
/* the synth's eight mod routes, one a row: any source (envelopes, macros, wheel ... too); page 3
   the four macros, knobs that do nothing but be a route's source; page 4 the four system routes
   (an LFO or a macro onto the voices, the reverb, the cutter: include/sysroute_list.h), not in presets */
#define E_ROUTE(n) S(MOD##n##SRC), S(MOD##n##DST), S(MOD##n##AMT), __
#define E_SROUTE(n) S(SR##n##SRC), S(SR##n##DST), S(SR##n##AMT), __
static const struct ctl E_ROUTES[E16_NCTL] = {
    E_ROUTE(1), E_ROUTE(2), E_ROUTE(3), E_ROUTE(4), E_ROUTE(5), E_ROUTE(6), E_ROUTE(7), E_ROUTE(8),
    S(MACRO1), S(MACRO2), S(MACRO3), S(MACRO4),
    __, __, __, __, __, __, __, __, __, __, __, __,
    E_SROUTE(1), E_SROUTE(2), E_SROUTE(3), E_SROUTE(4),
};
/* the harmony generator and the scale the synth plays in */
static const struct ctl E_HARM[E16_NCTL] = {
    S(HARMONY), S(HARMTRIG), S(HARMBEATS), S(HARMPHRASE),
    S(HARMOCTAVE), S(HARMVOICES), S(HARMGATE), S(HARMVEL),
    S(HARMMELODY), S(HARMSEED), S(HARMLEAD), __,
    S(SCALE), S(TUNING), S(ROOT), S(SCALEMAP),
};
/* the cutters (on the ESP, one per voice, all set by the cutter channel's CCs), and the voices handed
   to them: page 1's bottom right the drums', page 2's bottom row melody 1's and 2's; page 2
   "rhythm" (metric time, esp/cutter/cutter.h): Messiaen's principles on the phrase's tala, its rows
   2-3 reserved (CC 35-42); page 3 "time" (heard time): the heard history, the forecast, ghosts,
   the eerie, the departed agent (CC 47-58; 53, 54 free, row 4 the Machinedrum's record later). The
   rhythm and time pages' bottom right is the page's switch: off, the page is at rest, its knobs
   kept (CC 46, 62) */
static const struct ctl E_CUT[E16_NCTL] = {
    C(16), C(17), C(18), C(19), /* energy density syncopation anchor */
    C(20), C(21), C(22), C(23), /* build character release memory */
    C(24), C(25), C(26), C(27), /* surprise, phrase bars, phrases per section, silences */
    C(28), C(29), C(30), VS(CUTTER, 0), /* samples, arrangement, preset; the cutter on voice 0 */
    C(31), C(32), C(33), C(34), /* page 2: complexity, principles, cycle, mirror */
    __, __, __, __, __, __, __, __,
    VS(CUTTER, 1), VS(CUTTER, 2), __, C(46), /* the cutters on melody 1 and 2; the rhythm page on */
    C(47), C(48), C(49), C(50), /* page 3: haunt, haunt distance, memory, forecast */
    C(51), C(52), __, __,       /* ghosts, pre-echo */
    C(55), C(56), C(57), C(58), /* eerie presence, eerie absence, weird, departed agent */
    __, __, __, C(62),          /* the time page on */
};
/* the plate reverb and the four sends into it */
static const struct ctl E_REV[E16_NCTL] = {
    R(SIZE), R(DECAY), R(DAMP), R(DIFFUSION),
    R(WANDER), R(RETURN), R(GLIDE), R(SPREAD),
    R(GLIDEMODE), R(SHIMMER), R(SHIMINTERVAL), __,
    VS(FXSEND, 0), VS(FXSEND, 1), VS(FXSEND, 2), S(FXSEND), /* drums, melody 1, 2, synth */
};

/* colours: R G B 0..127, the Twister's hues */
static const struct e16_inst {
    const char* name;
    uint8_t r, g, b, voice;
    const struct ctl* layout;
} g_e16_inst[] = { /* in the order of Shift's page: what plays notes, the synth, the rest */
    {"drums", 121, 18, 21, 0, E_VOICE},
    {"melody 1", 121, 79, 18, 1, E_VOICE},
    {"melody 2", 121, 108, 18, 2, E_VOICE},
    {"harmony", 30, 121, 18, 0, E_HARM},
    {"synth osc", 18, 121, 120, 0, E_OSC},
    {"synth filter+env", 18, 87, 121, 0, E_FILTER},
    {"synth mod", 107, 18, 121, 0, E_MOD},
    {"synth routes", 80, 40, 121, 0, E_ROUTES},
    {"cutter", 121, 18, 95, 0, E_CUT},
    {"reverb", 18, 121, 66, 0, E_REV},
};

#endif
