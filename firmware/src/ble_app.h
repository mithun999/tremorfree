/* Bluetooth LE for TremorFree: the RA6E2 drives the DA14531 Pmod (PMOD1, SCI9 UART) with the Renesas
 * GTL protocol, loads the DA14531 firmware at every power-up, advertises as "TremorFree", sends
 * MPU-6050 samples as notifications of the custom IMU Data characteristic, and works as a Bluetooth mouse
 * (HID over GATT, src/ble/profile/ble_mouse_profile.c).
 *
 * Bring-up and test steps: docs/ble-gtl-bringup.md. */
#ifndef BLE_APP_H_
#define BLE_APP_H_

#include <stdbool.h>
#include <stdint.h>
#include "hal_data.h"

#define BLE_APP_DEVICE_NAME "TremorFree"

typedef enum e_ble_app_state
{
    BLE_APP_STATE_OFF = 0,     /* not started, or start failed (see g_ble_start_err) */
    BLE_APP_STATE_ADVERTISING, /* waiting for a phone or PC to connect */
    BLE_APP_STATE_CONNECTED,   /* connected, notifications not switched on yet */
    BLE_APP_STATE_STREAMING,   /* connected and notifications on: data is being sent */
} ble_app_state_t;

/* Watch variables (VS Code Live Watch). */
extern volatile ble_app_state_t g_ble_state;
extern volatile int32_t         g_ble_start_err;     /* 0 = started OK, else the fsp_err_t / ble_status_t */
extern volatile uint32_t        g_ble_packets_sent;
extern volatile uint32_t        g_ble_send_errors;
extern volatile uint32_t        g_ble_inflight_resets;   /* times the DA14531 stopped confirming (should stay 0) */
extern volatile uint32_t        g_ble_restarts;          /* connections that fell back to the slow mode */
extern volatile uint32_t        g_ble_mouse_reports; /* mouse reports sent */
extern volatile uint16_t        g_ble_conn_intv;     /* connection interval, 1.25 ms units (6 = 7.5 ms), 0 = none */
extern volatile bool            g_ble_raw_on;        /* 42-byte samples go out on IMU Data (default on) */
extern volatile bool            g_ble_mouse_pkts_on; /* 20-byte mouse packets go out on IMU Data (default off) */
extern volatile uint8_t         g_ble_finger_hz;     /* finger packets (type 0x07) per second, 0 = off (default) */
extern volatile uint32_t        g_ble_pings;         /* pings answered */
extern volatile uint32_t        g_ble_gtl_rx_nobuf;  /* GTL messages lost: no free receive buffer (r_ble_gtl.c) */
extern volatile uint32_t        g_ble_gtl_pend_drops; /* GTL messages dropped: pending queue full */

/* Control characteristic 6e7f0004-a5c4-4b8e-9c41-3f2d7a1b5c90 (service 6e7f0003-...): the PC -> board direction.
 * Write (with response = acknowledged and never lost) or write without response, one command per write, at most
 * 20 bytes, little-endian. Answers and mouse packets go out on IMU Data (its notifications must be on).
 * The raw / mouse-packet settings go back to the defaults (raw on, mouse packets off) at every new connection.
 * PC side: tools/ble_control.py. Commands are only recorded in the Bluetooth callback; nothing here waits, and the
 * 100 Hz tick and the mouse reports are never held up by them.
 *   01 id(u16)            ping: the board answers with a pong packet (tf_packet.h, type 0x05)
 *   02 raw mouse [finger] raw = 0 stop / 1 send the 42-byte sample stream; mouse = 0 / 1 mouse packets (type 0x04)
 *                         for every mouse report; finger (optional) = finger packets (flex + FSR, type 0x07) per
 *                         second, 0 = off, 1..50 (sent with priority over raw samples); FF = leave as it is
 *   03                    ask the PC again for a 7.5 ms connection interval
 *   04 method             tremor filter: 0 none, 1 moving average, 2 Butterworth, 3 Kalman, 4 WFLC (same as RTT keys 0-4)
 *   05                    recalibrate the gyro (as holding S1 for 2 s; keep the hand still for 2 s)
 *   06                    recentre the cursor: the current hand angle becomes "no movement"
 *   07 dz(u16) ft(u16) sp(u16)  cursor settings: dead zone and full-speed tilt in 0.01 deg, max speed in counts/s;
 *                         FFFF = leave as it is
 *   08 left right up down (u16 each)  per-direction cursor gain in 0.01 (100 = 1.0), FFFF = leave as it is
 *   09 src                left/right from 0 roll / 1 yaw (gyro only, drifts slowly) / 2 blend (yaw + roll), then recentre
 *   12 held               clutch: 1 = hold the cursor still, 0 = let go; the pose then becomes the new rest
 *   13 on                 rest follow: 1 = rest pose eases to the current pose at rest inside the dead zone
 *   11 on                 yaw recentre at rest: 1 on, 0 off (start-up default)
 *   0F curve              speed curve: 0 linear, 1 power 1.5 (default), 2 squared, 3 mix (0.5 linear + 0.5 squared)
 *   0E fade weight        blend settings: yaw fade time in 0.1 s (0 = no fade), roll share a in 0.01 (85 = 0.85, 0..100); FF = keep
 *   0A secs               range calibration (3..60 s, default 10): tilt to the limits each way; sets dead zones
 *   0B left right up down (u16 each)  per-direction dead zone in 0.01 deg, FFFF = leave as it is
 *   10 ver type flags seq(u16) game_t_ms(u32) a0 a1 a2 a3 (i16 each)    game event, 18 bytes, ver = 1.
 *                         Logged on RTT channel 0 as a "G," line with the board's sample seq and time (hal_entry.c),
 *                         so recordings can line game events up with the IMU samples. Types: BLE_GAME_EVT_*.
 *                         Rounds (start .. end) are also saved in the session history (src/session_log.h).
 *   15 sub ...            session history (src/session_log.c): 00 send it (history packets, tf_packet.h type 0x08),
 *                         01 A5 erase it, 02 id(u16) patient id, 03 t(u32) PC clock in unix s, 04 level start a
 *                         round without the game, 05 end it */
#define BLE_CTRL_CMD_PING     (0x01U)
#define BLE_CTRL_CMD_SET      (0x02U)
#define BLE_CTRL_CMD_FAST     (0x03U)
#define BLE_CTRL_CMD_METHOD   (0x04U)
#define BLE_CTRL_CMD_RECAL    (0x05U)
#define BLE_CTRL_CMD_RECENTER (0x06U)
#define BLE_CTRL_CMD_CURSOR   (0x07U)
#define BLE_CTRL_CMD_GAINS    (0x08U)
#define BLE_CTRL_CMD_XSRC     (0x09U)
#define BLE_CTRL_CMD_RANGE    (0x0AU)
#define BLE_CTRL_CMD_ZONES    (0x0BU)
#define BLE_CTRL_CMD_INVERTY  (0x0DU)   /* 0D inv: 1 = hand up moves the cursor up on the glove (default), 0 = opposite */
#define BLE_CTRL_CMD_ANALOG   (0x0CU)   /* 0C on: 1 = clicks/scroll/back from FSR + flex, 0 = off (start-up default) */
#define BLE_CTRL_CMD_BLEND    (0x0EU)   /* 0E fade weight: blend left/right settings (fade 0.1 s units, weight 0.01) */
#define BLE_CTRL_CMD_CURVE    (0x0FU)   /* 0F c: speed curve 0 linear, 1 power 1.5 (default), 2 squared, 3 mix */
#define BLE_CTRL_CMD_GAME     (0x10U)
#define BLE_CTRL_CMD_CLUTCH   (0x12U)   /* 12 held: 1 = clutch held (cursor still), 0 = released (this pose = new rest) */
#define BLE_CTRL_CMD_RESTFOLLOW (0x13U) /* 13 on: rest pose follows slowly at rest inside the dead zone (default 0) */
#define BLE_CTRL_CMD_RECENTRE (0x11U)   /* 11 on: 1 = yaw eases back to 0 at rest inside the dead zone, 0 = off (default) */
#define BLE_CTRL_CMD_FLEXCAL  (0x14U)
#define BLE_CTRL_CMD_NOTCH    (0x16U)   /* 16 m: auto notch 0 off, 1 auto (default), 2 always on (Kalman method only) */
#define BLE_CTRL_CMD_SESSION  (0x15U)   /* 15 sub ...: session history, see above */   /* 14: flex calibration (3 s straight, 3 s bent), result on RTT */
#define BLE_CTRL_CMD_PRESSMODE (0x17U)  /* 17 m: 1 = pinch keys (thumb FSR + bent finger, default), 0 = two FSR clicks */
#define BLE_CTRL_CMD_FLEXKF   (0x18U)   /* 18 on: 1 = flex Kalman after the median (default), 0 = median only */
#define BLE_CTRL_KEEP         (0xFFU)

#define BLE_GAME_VERSION      (1U)
#define BLE_GAME_LEN          (18U)
#define BLE_GAME_EVT_CLICK    (1U)    /* a0 button (1 left, 2 right), a1 x, a2 y (game pixels) */
#define BLE_GAME_EVT_POP      (2U)    /* target popped: a0 target id, a1 reaction time ms, a2 score */
#define BLE_GAME_EVT_MISS     (3U)    /* click that hit nothing / target expired: a0 target id */
#define BLE_GAME_EVT_SPAWN    (4U)    /* target appeared: a0 target id, a1 x, a2 y */
#define BLE_GAME_EVT_START    (5U)    /* game / level started: a0 level */
#define BLE_GAME_EVT_END      (6U)    /* game / level ended: a0 score */
#define BLE_GAME_EVT_MARK     (7U)    /* free marker */

/* Commands 04 and up are handed to the application (hal_entry.c) from inside the Bluetooth callback (main loop,
 * never the tick). It must only record them and return. */
void ble_app_control_hook(uint8_t const * p, uint16_t len);

/* Load the DA14531, start the GATT server and advertising. Takes about 1-2 s. Returns true on success. */
bool ble_app_start(void);

/* Call as often as possible from the main loop: handles everything the DA14531 sends. */
void ble_app_process(void);

/* True when a receiver is connected and has switched IMU notifications on. */
bool ble_app_can_send(void);

/* Largest notification the current connection can carry, in bytes (MTU - 3, capped at the characteristic size). */
uint32_t ble_app_max_payload(void);

/* How many 12-byte samples fit in one notification with the current connection (1 to 4). */
uint32_t ble_app_max_samples_per_packet(void);

/* Send one IMU Data packet (layout in src/ble/profile/ble_imu_packet.h). Returns true if it was queued. */
bool ble_app_send(const uint8_t * p_data, uint16_t len);

/* The same for a 20-byte mouse packet: may use the mouse reports' extra slot and never waits (main loop only). */
bool ble_app_send_mouse_pkt(const uint8_t * p_data, uint16_t len);

/* Finger packet (flex + FSR, type 0x07): second priority after mouse reports. While the glove is a mouse it may
 * use up to BLE_APP_MAX_INFLIGHT_FINGER notifications in flight (mouse reports 3, raw samples 1), so it waits
 * behind at most one mouse report but always leaves a slot for the next one. */
bool ble_app_send_finger(const uint8_t * p_data, uint16_t len);

/* Mouse (HID over GATT). ble_app_mouse_ready() is true once a paired PC has switched mouse reports on and the
 * link is encrypted.
 * ble_app_mouse_send() sends one report (buttons: MOUSE_BTN_* in cursor.h; dy positive = down; wheel positive =
 * up). Returns false without sending if the DA14531 is busy (try again next pass). Main loop only. */
bool ble_app_mouse_ready(void);
bool ble_app_mouse_send(uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel);

/* Main loop, after the mouse reports: answers a waiting ping. */
void ble_app_process_late(void);

/* Raw 42-byte sample stream wanted on Bluetooth (Control SET; on by default). */
bool ble_app_raw_enabled(void);

/* Mouse packets (tf_packet.h type 0x04) wanted, and IMU Data notifications are on. */
bool ble_app_mouse_pkts_enabled(void);

/* Battery level shown by the PC, 0-100 %. Skipped if the DA14531 is busy; call again later. */
void ble_app_set_battery(uint8_t percent);

/* Must be called from the SCI9 (g_uart0) callback for every event while BLE is running. */
void ble_app_uart_callback(uart_callback_args_t * p_args);

#endif /* BLE_APP_H_ */
