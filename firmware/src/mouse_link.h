/* Mouse reports from the 100 Hz tick (PendSV) to Bluetooth (main loop).
 *
 * cursor_update() runs in the 100 Hz interrupt, but Bluetooth may only be used from the main loop. So the tick
 * adds each report here (mouse_link_add), and the main loop sends what has built up (mouse_link_send): movement
 * and scroll are added together, buttons are the latest state plus any press since the last report. There is one
 * waiting report, not a queue ("latest wins"), so a busy spell can never leave a backlog of old reports to send:
 * normally each 100 Hz sample goes out as its own 4-byte report, one per notification, within a few ms.
 *
 * Where it goes:
 *   - a paired PC with mouse reports on: Bluetooth mouse (HID) report, the PC moves the cursor itself;
 *   - if a tool asked for them (Control characteristic, glove_mouse.py --ble): also a 20-byte mouse packet
 *     (tf_packet.h, type 0x04) on IMU Data with the sample time, for measuring latency, or to move the cursor
 *     from Python when the PC is not paired as a mouse.
 *
 * Test option (build with -DMOUSE_LINK_TEST_CIRCLE=1): ignore the cursor and, 2 s after a PC switches mouse
 * reports on, draw 3 small circles (about 130 px across, 1 s each) and then stop. No buttons. For checking the
 * Bluetooth mouse on a board without the glove. */
#ifndef MOUSE_LINK_H_
#define MOUSE_LINK_H_

#include <stdbool.h>
#include <stdint.h>
#include "cursor.h"

#ifndef MOUSE_LINK_TEST_CIRCLE
#define MOUSE_LINK_TEST_CIRCLE    (0)
#endif

/* Watch variables (VS Code Live Watch). */
extern volatile uint32_t g_mouse_link_sent;      /* reports sent over Bluetooth */
extern volatile bool     g_mouse_link_on;        /* a PC is using the glove as a mouse */
extern volatile uint32_t g_mouse_link_merged;    /* reports that carried more than one 100 Hz sample */
extern volatile uint32_t g_mouse_link_latched;   /* short presses held for one report */
extern volatile uint32_t g_mouse_link_age_max;   /* worst sample -> DA14531 time, ms */

/* 100 Hz tick: the report from cursor_update(), its return value and the sample time (board ms). */
void mouse_link_add(mouse_report_t const * p_rep, bool send, uint32_t t_ms);

/* Main loop, every pass. */
void mouse_link_send(void);

/* True when no mouse report is waiting (the main loop then lets raw samples use Bluetooth). */
bool mouse_link_idle(void);

#endif /* MOUSE_LINK_H_ */
