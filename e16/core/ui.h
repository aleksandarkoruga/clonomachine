/* The E16's side of the link (e16/proto.h): what the board said, what the hands did, and how
 * it is drawn. No hardware here: e16/main.c runs it on the E16, host/e16_sim.py on the PC. */
#ifndef E16_UI_H
#define E16_UI_H

#include <stdint.h>

#define UI_RINGS 16
#define UI_LEDS 16
#define UI_PAGES 8   /* display pages, 8 pixels high each */
#define UI_WIDTH 128

/* send: queue MIDI bytes for the board; 0 if there is no room (the core tries again later) */
typedef int (*ui_send_fn)(const uint8_t* bytes, int len);

void ui_init(ui_send_fn send);
void ui_usb(int connected, uint32_t ms);         /* a USB host has the E16 configured */
void ui_rx(const uint8_t* msg, int len, uint32_t ms); /* one complete message from the board */
void ui_turn(int enc, int steps, uint32_t ms);   /* raw steps since the last call, + clockwise */
void ui_push(int enc, int down, uint32_t ms);
void ui_shift(int down, uint32_t ms);
void ui_tick(uint32_t ms);                       /* send what waits, time the pushes; call often */

/* The screen: fb[page][column], bit 0 the top pixel (the SSD1306's layout). */
void ui_screen(uint8_t fb[UI_PAGES][UI_WIDTH], uint32_t ms);
/* The rings: rgb[ring][led] as the LEDs sit (see ARC_* in ui.c), 0..UI_LED_MAX per channel. */
#define UI_LED_MAX 85 /* the stock firmware's ceiling: 256 LEDs on the E16's supply */
void ui_leds(uint8_t rgb[UI_RINGS][UI_LEDS][3], uint32_t ms);
/* The haptic motor: 1 while it should run (a detent, an end, a long push). */
int ui_haptic(uint32_t ms);

#endif
