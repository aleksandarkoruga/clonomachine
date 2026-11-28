/* The link between the board and the E16 running our firmware (e16/), over USB MIDI.
 *
 * The board owns every value; the E16 draws what the board tells it and reports what the hands do.
 *
 * Board -> E16: SysEx  F0 7D 43 4C <cmd> <data> F7   (7D: the non-commercial ID; 43 4C: "CL").
 *   Data bytes are 7-bit. A string is a length byte and that many ASCII characters (32..126).
 *   A 14-bit value is two bytes, high 7 bits first. Colours are R G B, 0..127 each.
 *   Messages stay under 140 bytes (the E16 drops SysEx over 256).
 *
 *   HELLO   01  ver                       -> the E16 answers HELLO 41 ver fw_major fw_minor
 *   PAGE    02  page r g b title          page 0: the normal one; 1: shown while Shift is held.
 *                                          Its 16 controls go dark until CTRL fills them.
 *   CTRL    03  page i flags steps style r g b label name
 *               flags: E16_F_ON (the encoder has a parameter), E16_F_BIPOLAR (centre at 8192)
 *               steps: 0 continuous; n = 2..127 states (rings show up to 16 in sections)
 *               style: E16_S_* (dim, blink, breathe; how the type of parameter shows)
 *               label: up to 6 characters (the grid); name: up to 20 (kept for later)
 *   VALUE   04  page i v14 text            the value (0..16383, the ring) and how it reads
 *                                          (up to 12 characters; length 0 keeps the last text)
 *   DESC    05  page i text                what the control does (up to 120 characters): the line
 *                                          under the title while it's the touched one, scrolling
 *   NOTE    06  tenths text                a status line for tenths/10 s (up to 25 characters)
 *   CONFIG  07  bright accel focus         ring brightness 0..127, acceleration 0 (off)..3,
 *                                          how long a touched control stays lit (tenths of s)
 *   BEAT    08                             a quarter note: blink and breathe follow the clock
 *   MARK    09  page i on v14              a second dot on the ring (modulation, morph);
 *                                          on 0 removes it
 *
 * E16 -> board: channel 1 voice messages, like a plain controller:
 *   CC i (0..15), value 64 + steps (-63..+63, accelerated)   an encoder turned
 *   note i on (velocity 127) / note off                      an encoder pushed / let go
 *   note 16 on / off                                         Shift
 *   and the SysEx HELLO answer.
 */
#ifndef E16_PROTO_H
#define E16_PROTO_H

#define E16_PROTO_VERSION 1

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
    E16_HELLO_REPLY = 0x41,
};

#define E16_F_ON 1
#define E16_F_BIPOLAR 2

enum { E16_S_PLAIN, E16_S_DIM, E16_S_BLINK, E16_S_BREATHE };

#define E16_LABEL_MAX 6
#define E16_NAME_MAX 20
#define E16_TEXT_MAX 12
#define E16_TITLE_MAX 25
#define E16_DESC_MAX 120
#define E16_NOTE_MAX 25

#define E16_SHIFT_NOTE 16

#define E16_PAGES 2
#define E16_ENCODERS 16

#endif
