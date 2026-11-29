/* Our firmware for the OXI E16 (with OXI's SDK, deps/E16-SDK): the board's controller.
 * The work is in core/ui.c; here the E16's hardware: encoders, Shift, the screen, the rings and
 * USB MIDI to the board. See e16/README.md. */
#include <stdint.h>
#include <string.h>

#include "core/ui.h"
#include "display.h"
#include "enc.h"
#include "leds.h"
#include "midi.h"
#include "system.h"

#ifdef E16_HAPTIC
/* The haptic motor: the SDK's board.h names a pin for it (MOTOR_PORT / MOTOR_PIN), unused by
   OXI's firmware and unverified, so it may not be fitted. Off unless built with -DE16_HAPTIC,
   after the pin is checked on the unit. */
#include "board.h"
static void haptic_init(void) {
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = MOTOR_PIN, g.Mode = GPIO_MODE_OUTPUT_PP, g.Pull = GPIO_NOPULL, g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(MOTOR_PORT, MOTOR_PIN, GPIO_PIN_RESET);
    HAL_GPIO_Init(MOTOR_PORT, &g);
}
static void haptic_set(int on) { HAL_GPIO_WritePin(MOTOR_PORT, MOTOR_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET); }
#else
static void haptic_init(void) {}
static void haptic_set(int on) { (void)on; }
#endif

#define SCREEN_MS 20 /* 50 frames a second, only the display pages that changed */
#define LEDS_MS 16

static int send_usb(const uint8_t* b, int n) { return midi_write(MIDI_USB, b, (size_t)n); }

int main(void) {
    system_init();
    display_init();
    leds_init();
    enc_init();
    midi_init();
    haptic_init();
    ui_init(send_usb);

    static uint8_t fb[UI_PAGES][UI_WIDTH], shown_fb[UI_PAGES][UI_WIDTH];
    static uint8_t rgb[UI_RINGS][UI_LEDS][3];
    memset(shown_fb, 0x55, sizeof(shown_fb)); /* the first frame goes out whole */
    uint32_t pressed = 0, screen_at = 0, leds_at = 0;
    int shift = 0, buzzing = 0;

    for (;;) {
        const uint32_t t = system_millis();
        ui_usb(midi_usb_connected(), t);

        for (int i = 0; i < ENC_COUNT; ++i) {
            const int s = enc_read(i);
            if (s)
                ui_turn(i, s, t);
            const uint32_t bit = 1u << i;
            const int down = enc_pressed(i);
            if (down != !!(pressed & bit)) {
                pressed ^= bit;
                ui_push(i, down, t);
            }
        }
        const int sh = enc_shift_pressed();
        if (sh != shift)
            shift = sh, ui_shift(sh, t);

        midi_msg_t m;
        while (midi_read(&m))
            if (m.port == MIDI_USB)
                ui_rx(m.data, (int)m.len, t);

        ui_tick(t);

        const int bz = ui_haptic(t);
        if (bz != buzzing)
            buzzing = bz, haptic_set(bz);

        if (t - screen_at >= SCREEN_MS) {
            screen_at = t;
            ui_screen(fb, t);
            for (int p = 0; p < UI_PAGES; ++p)
                if (memcmp(fb[p], shown_fb[p], UI_WIDTH)) {
                    display_write(p, 0, fb[p], UI_WIDTH);
                    memcpy(shown_fb[p], fb[p], UI_WIDTH);
                }
        }
        if (t - leds_at >= LEDS_MS && !leds_busy()) {
            leds_at = t;
            ui_leds(rgb, t);
            for (int r = 0; r < UI_RINGS; ++r)
                for (int l = 0; l < UI_LEDS; ++l)
                    leds_set(r, l, rgb[r][l][0], rgb[r][l][1], rgb[r][l][2]);
            leds_show();
        }
    }
}
