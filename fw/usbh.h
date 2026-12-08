/* USB host on the ULX3S US2 port: USB-MIDI devices (any class-compliant USB-MIDI interface or
 * controller), directly or behind hubs, through the OHCI controller in the gateware. Polled from
 * the main loop; every MIDI message, all devices merged, goes to mapping_midi_at() (fw/mapping.c),
 * but the Twister's (fw/twister.c) and the E16's (fw/e16.c): ports of their own, with MIDI out. */
#ifndef USBH_H
#define USBH_H

#include <stdint.h>

void usbh_init(void);
void usbh_poll(void);            /* main loop / loader idle: attach, enumerate, MIDI in */
void usbh_service(void);         /* anywhere, also inside SD reads: collect + requeue    */
void usbh_status(void);          /* console: state, device, counters                   */
void usbh_descriptors(void);     /* console: dump the device's descriptors              */
void usbh_set_pull(int mode);    /* US2 resistors: 0 pull-downs (host), 1 released      */
void usbh_watch(int ms);         /* debug: time the device's connects / disconnects     */
void usbh_debug(void);           /* debug: controller registers, bulk-IN descriptors     */

int usbh_twister_send(uint8_t st, uint8_t d1, uint8_t d2); /* MIDI out to the Twister: 1 queued, 0 not */
int usbh_devices(void);          /* devices enumerated (0 none, or the port not running) */
int usbh_twister_ok(void);       /* a Twister is attached (with MIDI out)                */
int usbh_e16_sysex(const uint8_t* m, int n); /* a whole SysEx to the E16: 1 queued, 0 not (no room) */
int usbh_e16_room(void);         /* bytes of SysEx the E16's queue takes now             */
int usbh_e16_ok(void);           /* an E16 is attached (with MIDI out)                   */

extern int g_midi_monitor;       /* 1 print every MIDI message, 2/3 raw USB packets      */

#endif
