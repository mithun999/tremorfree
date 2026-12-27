/* Session history on the glove (proposal: "on-chip session logging"): one 64-byte record per game round in the
 * RA6E2's 4 KB data flash, the last 64 rounds kept (a ring: round n goes to block n % 64).
 *
 * Two-way: the game's events come IN over Bluetooth (Control, CMD_GAME: start / pop with reaction time / miss /
 * hold-still result / end); the board adds what it measured itself during the round (rehab score, tremor, tilt
 * range, smoothness) and saves the record when the round ends. The PC reads the history back OUT
 * (CMD_SESSION 00 -> history packets, tf_packet.h type 0x08) to show the progress trend.
 *
 * Contexts: session_log_tick_*() run in the 100 Hz tick, everything else in the main loop. The two only meet through
 * a request flag (main -> tick) and a finished snapshot (tick -> main), so no data is shared half-written.
 *
 * Record layout (little endian, version 1):
 *   0  u16 magic 0x4C53        2 u8 version 1          3 u8 flags (SLOG_F_*)
 *   4  u16 round number (counts up for ever, 0 = first)   6 u16 patient id (set by the PC, 0 = not set)
 *   8  u32 start, unix seconds (0 = PC clock not sent)    12 u32 start, board ms
 *  16  u16 duration s        18 u8 level             19 u8 round in the game
 *  20  u16 balloons popped   22 u16 misses           24 u16 mean reaction ms (FFFF = none)
 *  26  u16 hold-still jitter, 0.01 px RMS (FFFF = none)
 *  28  u8  rehab index 0..100 (FF = no window)       29 u8 reserved
 *  30  u16 rehab windows (2 s windows scored in the round)
 *  32  u16 pitch range 0.1 deg 34 u16 roll range 0.1 deg
 *  36  u16 tremor band RMS 0.01 deg/s (3.5-7.5 Hz, mean over windows)
 *  38  u16 tremor frequency 0.01 Hz (mean over windows, weighted by tremor power)
 *  40  u16 angular acceleration RMS deg/s^2 (smoothness: lower = smoother)
 *  42  u16 rotation speed RMS 0.01 deg/s             44 u16 game duration s (from the game's end event)
 *  46..61 reserved (0)       62 u16 CRC-16 (tf_crc16) of bytes 0..61
 */
#ifndef SESSION_LOG_H
#define SESSION_LOG_H

#include <stdbool.h>
#include <stdint.h>

#include "ml_score.h"

#define SLOG_REC_LEN     (64U)
#define SLOG_SLOTS       (64U)              /* 4 KB data flash / 64 B */
#define SLOG_MAGIC       (0x4C53U)
#define SLOG_VERSION     (1U)

#define SLOG_F_COMPLETE  (0x01U)            /* the game's end event arrived (else: cut short by a new start / end cmd) */
#define SLOG_F_ML        (0x02U)            /* at least one rehab window in the round */
#define SLOG_F_CLOCK     (0x04U)            /* start time in unix seconds is valid */
#define SLOG_F_PIANO     (0x08U)            /* piano level of Balloon Reach */
#define SLOG_F_MANUAL    (0x10U)            /* started / ended by command, not by the game */

/* Storage, implemented by session_log_flash.c on the board and by a RAM fake in the PC test. */
bool slog_flash_open(void);
void slog_flash_read(uint32_t slot, uint8_t out[SLOG_REC_LEN]);
bool slog_flash_write(uint32_t slot, uint8_t const rec[SLOG_REC_LEN]);   /* erases the block first */
bool slog_flash_erase_all(void);

/* Main loop. */
void session_log_init(void);                                  /* opens the flash, finds the newest round */
void session_log_game(uint8_t type, int16_t a0, int16_t a1, int16_t a2, int16_t a3, uint32_t now_ms);
void session_log_command(uint8_t const * p, uint16_t len, uint32_t now_ms);   /* CMD_SESSION payload after 0x15 */
int  session_log_service(uint32_t now_ms);                    /* saves a finished round: 1 saved, -1 flash error */
bool session_log_last(uint8_t out[SLOG_REC_LEN]);              /* the record session_log_service() saved last */
bool session_log_next_history(uint8_t out[SLOG_REC_LEN], uint8_t * p_left);  /* next record to send, oldest first */
void session_log_history_sent(void);                          /* the record from next_history went out */
uint16_t session_log_count(void);
uint16_t session_log_next_round(void);
bool session_log_active(void);

/* 100 Hz tick. */
void session_log_tick(uint32_t now_ms, bool calibrated, float pitch_deg, float roll_deg);
void session_log_tick_window(ml_window_stats_t const * p_w);

/* Record helpers (also used by the PC test). */
void     slog_pack_u16(uint8_t * p, uint16_t v);
uint16_t slog_get_u16(uint8_t const * p);
bool     slog_record_valid(uint8_t const rec[SLOG_REC_LEN]);

#endif
