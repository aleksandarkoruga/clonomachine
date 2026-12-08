/* The system routes (fw/sysroute.c): an LFO or a macro of the synth onto the sampler voices, the
 * reverb and the cutter. Four of them, sr1..4 Src / Dst / Amt at the end of
 * include/synth_params.h, kept in the board's saved state and never in a synth preset (a preset
 * load, also the Machinedrum's, never rewires the reverb or the cutter).
 *
 * A route adds amount x source to its destination's knob position (0..1 of the knob, the amount
 * -1..1 of its whole range, as the synth's own routes), on top of the knob as it is set; the knob
 * itself stays where it was put (the rings, the saved state and the Machinedrum see it unmoved).
 * Sources: the synth's LFOs, read from one copy each that runs on its own (no note restarts it;
 * a synced one keeps to the clock's 32nds, its phase knob the offset), generators as they step;
 * the macros (0..1).
 *
 * SRD(kind, voice, target, "name"), one per destination in the order of srNDst's values (0 none):
 *   V a sampler voice's control (fw/midimap.h MT_*): voice 0 drums, 1 melody 1, 2 melody 2
 *   R the reverb's (RK_*)
 *   C a CC of the cutter's channel (the ESP32's cutter reads it, as from the Machinedrum)
 * host/e16_sim.py reads the names (@syssrc, @sysdst in include/param_info.txt). Append only, and
 * then: srNDst's top in synth_params.h is SR_NDST, and fw/state.c g_grown reads the saved routes
 * in the old range (the state keeps knob positions; 65 -> 73 with the cutter's time page). */
#ifndef SYSROUTE_LIST_H
#define SYSROUTE_LIST_H

#define SR_SOURCES(S) S(none) S(lfo1) S(lfo2) S(lfo3) S(lfo4) S(macro1) S(macro2) S(macro3) S(macro4)

#define SR_DESTS(SRD)                                                                              \
    SRD(V, 0, MT_RATE, "drums rate")                                                               \
    SRD(V, 0, MT_PITCH, "drums pitch")                                                             \
    SRD(V, 0, MT_GATE, "drums gate")                                                               \
    SRD(V, 0, MT_INTERVAL, "drums interval")                                                       \
    SRD(V, 0, MT_AMP, "drums amp")                                                                 \
    SRD(V, 0, MT_VOLUME, "drums volume")                                                           \
    SRD(V, 0, MT_OVERLAP, "drums overlap")                                                         \
    SRD(V, 0, MT_GRAINDUR, "drums grainDur")                                                       \
    SRD(V, 0, MT_RANDPOS, "drums randPos")                                                         \
    SRD(V, 0, MT_RANDOMPITCH, "drums randomPitch")                                                 \
    SRD(V, 0, MT_PROB, "drums prob")                                                               \
    SRD(V, 0, MT_SEPARATION, "drums separation")                                                   \
    SRD(V, 0, MT_FXSEND, "drums fxSend")                                                           \
    SRD(V, 0, MT_ATTACK, "drums attack")                                                           \
    SRD(V, 0, MT_RELEASE, "drums release")                                                         \
    SRD(V, 1, MT_RATE, "mel1 rate")                                                                \
    SRD(V, 1, MT_PITCH, "mel1 pitch")                                                              \
    SRD(V, 1, MT_GATE, "mel1 gate")                                                                \
    SRD(V, 1, MT_INTERVAL, "mel1 interval")                                                        \
    SRD(V, 1, MT_AMP, "mel1 amp")                                                                  \
    SRD(V, 1, MT_VOLUME, "mel1 volume")                                                            \
    SRD(V, 1, MT_OVERLAP, "mel1 overlap")                                                          \
    SRD(V, 1, MT_GRAINDUR, "mel1 grainDur")                                                        \
    SRD(V, 1, MT_RANDPOS, "mel1 randPos")                                                          \
    SRD(V, 1, MT_RANDOMPITCH, "mel1 randomPitch")                                                  \
    SRD(V, 1, MT_PROB, "mel1 prob")                                                                \
    SRD(V, 1, MT_SEPARATION, "mel1 separation")                                                    \
    SRD(V, 1, MT_FXSEND, "mel1 fxSend")                                                            \
    SRD(V, 1, MT_ATTACK, "mel1 attack")                                                            \
    SRD(V, 1, MT_RELEASE, "mel1 release")                                                          \
    SRD(V, 2, MT_RATE, "mel2 rate")                                                                \
    SRD(V, 2, MT_PITCH, "mel2 pitch")                                                              \
    SRD(V, 2, MT_GATE, "mel2 gate")                                                                \
    SRD(V, 2, MT_INTERVAL, "mel2 interval")                                                        \
    SRD(V, 2, MT_AMP, "mel2 amp")                                                                  \
    SRD(V, 2, MT_VOLUME, "mel2 volume")                                                            \
    SRD(V, 2, MT_OVERLAP, "mel2 overlap")                                                          \
    SRD(V, 2, MT_GRAINDUR, "mel2 grainDur")                                                        \
    SRD(V, 2, MT_RANDPOS, "mel2 randPos")                                                          \
    SRD(V, 2, MT_RANDOMPITCH, "mel2 randomPitch")                                                  \
    SRD(V, 2, MT_PROB, "mel2 prob")                                                                \
    SRD(V, 2, MT_SEPARATION, "mel2 separation")                                                    \
    SRD(V, 2, MT_FXSEND, "mel2 fxSend")                                                            \
    SRD(V, 2, MT_ATTACK, "mel2 attack")                                                            \
    SRD(V, 2, MT_RELEASE, "mel2 release")                                                          \
    SRD(R, 0, RK_SIZE, "reverb size")                                                              \
    SRD(R, 0, RK_DECAY, "reverb decay")                                                            \
    SRD(R, 0, RK_DAMP, "reverb damp")                                                              \
    SRD(R, 0, RK_DIFFUSION, "reverb diffusion")                                                    \
    SRD(R, 0, RK_WANDER, "reverb wander")                                                          \
    SRD(R, 0, RK_RETURN, "reverb return")                                                          \
    SRD(R, 0, RK_GLIDE, "reverb glide")                                                            \
    SRD(R, 0, RK_SPREAD, "reverb spread")                                                          \
    SRD(R, 0, RK_SHIMMER, "reverb shimmer")                                                        \
    SRD(C, 0, 16, "cut energy")                                                                    \
    SRD(C, 0, 17, "cut density")                                                                   \
    SRD(C, 0, 18, "cut syncopation")                                                               \
    SRD(C, 0, 19, "cut anchor")                                                                    \
    SRD(C, 0, 20, "cut build")                                                                     \
    SRD(C, 0, 21, "cut character")                                                                 \
    SRD(C, 0, 22, "cut release")                                                                   \
    SRD(C, 0, 23, "cut memory")                                                                    \
    SRD(C, 0, 24, "cut surprise")                                                                  \
    SRD(C, 0, 29, "cut arrangement")                                                               \
    SRD(C, 0, 34, "cut mirror")                                                                    \
    SRD(C, 0, 47, "cut haunt")                                                                     \
    SRD(C, 0, 50, "cut forecast")                                                                  \
    SRD(C, 0, 51, "cut ghosts")                                                                    \
    SRD(C, 0, 52, "cut pre-echo")                                                                  \
    SRD(C, 0, 55, "cut presence")                                                                  \
    SRD(C, 0, 56, "cut absence")                                                                   \
    SRD(C, 0, 57, "cut weird")                                                                     \
    SRD(C, 0, 58, "cut agent")

#define SR_NDST 73 /* the destinations above (srNDst 0 .. SR_NDST) */

#endif
