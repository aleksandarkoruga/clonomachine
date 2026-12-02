/* The link between the board and the E16 running our firmware (e16/), over USB MIDI.
 *
 * The board owns every value; the E16 draws what the board tells it and reports what the hands do.
 *
 * Board -> E16: SysEx  F0 7D 43 4C <cmd> <data> F7   (7D: the non-commercial ID; 43 4C: "CL").
 *   Data bytes are 7-bit. A string is a length byte and that many ASCII characters (32..126).
 *   A 14-bit value is two bytes, high 7 bits first; a 21-bit one three. Colours are R G B, 0..127.
 *   Messages stay under 160 bytes (the E16 drops SysEx over 256).
 *
 *   HELLO   01  ver                       -> the E16 answers HELLO 41 ver fw_major fw_minor
 *   PAGE    02  page r g b title          page 0: the normal one; 1: shown while Shift is held.
 *                                          Its 16 controls go dark until CTRL fills them.
 *   CTRL    03  page i flags steps style r g b view label name
 *               flags: E16_F_ON (the encoder has a parameter), E16_F_BIPOLAR (centre at 8192),
 *                      E16_F_LIST (turning it shows the board's LIST instead of the labels),
 *                      E16_F_SWITCH (off / on: the ring dark or full; other two-way choices
 *                      show halves)
 *               steps: 0 continuous; n = 2..127 states (rings show up to 16 in sections)
 *               style: E16_S_* (dim, blink, breathe; how the type of parameter shows)
 *               view: the view (VIEW, 0..E16_VIEWS-1) the lower half shows while the control is
 *                     the touched one; E16_NO_VIEW for none
 *               label: up to 6 characters (the grid); name: up to 20 (shown when the grid isn't)
 *   VALUE   04  page i v14 vflags text     the value (0..16383, the ring), E16_V_* flags and how it
 *                                          reads (up to 12 characters; length 0 keeps the last text)
 *   DESC    05  page i text                what the control does (up to 120 characters): the line
 *                                          under the title while it's the touched one, scrolling
 *   NOTE    06  tenths text                a status line for tenths/10 s (up to 25 characters)
 *   CONFIG  07  bright accel focus views   ring brightness 0..127, acceleration 0 (off)..3, how
 *                                          long a touched control stays lit (tenths of s), views
 *                                          1: a touched control's view replaces the labels
 *   BEAT    08  [n]                        a quarter note: blink, breathe and pulses follow the
 *                                          clock; n (optional) the beat in the bar, 0..15
 *   MARK    09  page i on v14              a second dot on the ring (the modulated value, a morph
 *                                          position); on 0 removes it
 *   TICK    0A  page i kind                a detent reached, an end hit (E16_T_*): the ring
 *                                          flashes, the haptic motor (if fitted) ticks
 *   LIST    0B  page i sel14 count14 first14 k item*k
 *                                          the choices around the selected one (items first ..
 *                                          first + k - 1, k <= E16_LIST_ROWS, up to 20 characters)
 *   TITLE   0C  page tflags text           the page's title for now (a mode: assign ...); length
 *                                          0 brings back the PAGE's own. tflags: E16_TT_*
 *   PULSE   0D  page i shape unit p21      the ring pulses with the parameter: unit E16_PU_MS
 *                                          (p21 ms) or E16_PU_BEAT (p21 / 96 beats, on the clock),
 *                                          E16_PU_OFF none; shape E16_W_* (an LFO's shape) or
 *                                          E16_W_PULSE. Too fast or too slow to see: folded by
 *                                          octaves into 0.25..4 s
 *   BAND    0E  page i on lo14 hi14        the modulation's reach on the ring (on 0: none)
 *   VIEW    0F  id kind caption data...    a view's content (E16_K_*, below), up to E16_VIEWS
 *   VMARK   10  id n pos14*n               marks on a WAVE view (transients), n <= 64
 *   VPLAY   11  id pos14 p21 pflags        a WAVE view's playhead from pos, crossing the whole
 *                                          view in p21 ms (0: still); E16_P_BACK backwards,
 *                                          E16_P_NOTE a note started there (a flash)
 *   FLASH   12  page i level               an event on a control (a note on an instrument): its
 *                                          ring flashes at level 1..127
 *   SHOW    13  view                       the lower half shows this view when nothing is touched
 *                                          (pinned); E16_NO_VIEW: the labels
 *
 *   VIEW kinds and their data:
 *     WAVE   n14 level*n                   a sample's overview, 0..63 per column (n <= 128): the
 *                                          board's choice, an RMS level shows a loud loop's hits
 *     TABLE  n14 s*n                       a wavetable frame, s 0..126 (63 the zero line)
 *     ENV    a14 h14 d14 s7 r14 seg        times in ms (up to 16383), sustain 0..127, the
 *                                          segment touched (0 a, 1 h, 2 d, 3 s, 4 r, 7F none)
 *     XY     x14 y14 label*4               a cursor in a square, labels at the corners: bottom
 *                                          left, bottom right, top left, top right
 *     STEPS  n per_beat cell*n             n <= 32 cells (0 empty, 1 hit, 2 accent, 3 held);
 *                                          the current one follows BEAT (per_beat cells a beat)
 *     TEXT   big small                     a large line (up to 10) and a small one (up to 21)
 *     LFO    shape14 unit p21 [bounce14]   a shape (0..16383 over E16_W_SINE..E16_W_SH, crossfaded
 *                                          between neighbours) drawn over one cycle, its phase
 *                                          running at p21 (unit as PULSE); bounce: the cycle as a
 *                                          dropped ball (8192 none, 0 / 16383 -1 / +1: slowing
 *                                          down / speeding up, fw/synth_ctl.c bounce_warp); left
 *                                          out: none
 *     DECAY  low14 high14                  a reverb's decay: the lows' and the highs' T60, ms/4
 *
 * E16 -> board:
 *   channel 1, like a plain controller:
 *     CC i (0..15), value 64 + steps (-63..+63, accelerated)   an encoder turned
 *     note i on (velocity 127) / note off                      an encoder pushed / let go
 *     note 16 on / off                                         Shift
 *   channel 2, what the pushes meant (the E16 times them):
 *     CC i (0..15), value E16_G_*                              tap, double tap, long push
 *     CC 16, value E16_G_TAP                                   Shift pressed and let go alone
 *   and the SysEx HELLO answer.
 *   A push that turned the encoder is neither a tap nor a long push: push + turn is its own gesture
 *   (the board reads it from the note being held).
 */
#ifndef E16_PROTO_H
#define E16_PROTO_H

#define E16_PROTO_VERSION 2

#define E16_SX_ID 0x7D
#define E16_SX_TAG0 0x43
#define E16_SX_TAG1 0x4C
#define E16_SX_HDR 5 /* F0 7D 43 4C cmd */

enum {
    E16_HELLO = 0x01,
    E16_PAGE = 0x02,
    E16_CTRL = 0x03,
    E16_VALUE = 0x04,
    E16_DESC = 0x05,
    E16_NOTE = 0x06,
    E16_CONFIG = 0x07,
    E16_BEAT = 0x08,
    E16_MARK = 0x09,
    E16_TICK = 0x0A,
    E16_LIST = 0x0B,
    E16_TITLE = 0x0C,
    E16_PULSE = 0x0D,
    E16_BAND = 0x0E,
    E16_VIEW = 0x0F,
    E16_VMARK = 0x10,
    E16_VPLAY = 0x11,
    E16_FLASH = 0x12,
    E16_SHOW = 0x13,
    E16_HELLO_REPLY = 0x41,
};

#define E16_F_ON 1
#define E16_F_BIPOLAR 2
#define E16_F_LIST 4
#define E16_F_SWITCH 8

#define E16_V_DETENT 1 /* the value sits on a detent */

enum { E16_S_PLAIN, E16_S_DIM, E16_S_BLINK, E16_S_BREATHE };
enum { E16_T_DETENT = 1, E16_T_END = 2 };
#define E16_TT_INVERT 1
#define E16_TT_BLINK 2
enum { E16_PU_OFF, E16_PU_MS, E16_PU_BEAT };
#define E16_PU_BEAT_DIV 96
enum { E16_W_PULSE, E16_W_SINE, E16_W_TRI, E16_W_SAWDN, E16_W_SAWUP, E16_W_SQUARE, E16_W_SH };
enum { E16_K_NONE, E16_K_WAVE, E16_K_TABLE, E16_K_ENV, E16_K_XY, E16_K_STEPS, E16_K_TEXT, E16_K_LFO, E16_K_DECAY };
#define E16_P_BACK 1
#define E16_P_NOTE 2
enum { E16_G_TAP = 1, E16_G_DOUBLE = 2, E16_G_LONG = 3 };

/* The board's plain step on a continuous control: 1/E16_COARSE_STEPS of its range; push + turn
   steps a tenth of that. While pushed and turned, the ring shows where the value sits inside one
   plain step (a vernier), so the fine steps show even where the arc doesn't move. */
#define E16_COARSE_STEPS 200

#define E16_LABEL_MAX 6
#define E16_NAME_MAX 20
#define E16_TEXT_MAX 12
#define E16_TITLE_MAX 25
#define E16_DESC_MAX 120
#define E16_NOTE_MAX 25
#define E16_LIST_ROWS 4
#define E16_ITEM_MAX 20
#define E16_CAPTION_MAX 21
#define E16_VIEWS 8
#define E16_NO_VIEW 0x7F
#define E16_VIEW_COLS 128
#define E16_VMARKS 64

#define E16_SHIFT_NOTE 16

#define E16_PAGES 2
#define E16_ENCODERS 16

#endif
