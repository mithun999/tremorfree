/* TremorFree on BGK-RA6E2: MPU-6050 at a steady 100 Hz, gyro calibration, pitch/roll complementary filter,
 * 4 flex sensors + 2 FSRs + battery on the ADC, a labelled recording mode for the ML data set, and
 * Bluetooth LE through the DA14531 Pmod on PMOD1 (feat/ble-gtl merged with feat/dec9-packets).
 *
 * Outputs
 *   SEGGER RTT channel 0 (J-Link RTT Viewer / JLinkRTTLogger):
 *     "# ..."   info lines, ignored by tools/rtt_to_csv.py except the markers below
 *     "# CAL gyro_bias_raw=x,y,z"
 *     "# SEG START idx=I label=L rep=R dur_s=S t_ms=T"   /   "# SEG END ..."   /   "# SEG ABORT ..."
 *     "D,seq,t_ms,ax,ay,az,gx,gy,gz,pitch_cdeg,roll_cdeg,seg*HH"   (100 Hz while recording)
 *        ax..gz raw counts (4096 LSB/g at +-8 g, the default since dec15-rehab-v1; 8192 at +-4 g; 65.5 LSB/dps, gyro bias NOT removed), pitch/roll in 0.01 deg,
 *        HH = XOR of every character before '*'
 *   SEGGER RTT channel 1 "IMU": binary 42-byte tf_packet at 100 Hz (IMU + flex + FSR + battery), format in
 *     src/tf_packet.h. Read by tools/imu_live.py (live plot). Sent in every state (without a sensor the IMU
 *     fields are 0 and flag NO_IMU is set), and simply dropped (g_pkt_dropped) when no PC program reads channel 1.
 *   Bluetooth LE (APP_USE_BLE = 1, default): the same 42-byte tf_packet, one per notification of the IMU Data
 *     characteristic (needs ATT MTU >= 45; phones and PCs ask for more). Read by tools/ble_receiver.py.
 *   SCI9 UART 115200 (only with APP_USE_BLE = 0, P109 TX): "# ..." info lines plus FlexPlay "M,..." lines.
 *   SEGGER RTT channel 2 "OUT" (fw dec13-v1): 38-byte tf_out packet at 100 Hz with the tremor filter's input and
 *     output angles, the cursor's mouse report and the CPU cycles of both (format in src/tf_packet.h).
 *     Saved by tools/imu_live.py --out-csv; checked against Python by tools/check_tremor_board.py.
 *   "# proc ..." line once a second on channel 0: filter method, worst cycles, mouse report, I2C error counters.
 *   "# wflc f_hz=p,r on=p,r" after it while the WFLC filter runs: tracked tremor frequency, canceller on/off.
 *
 * Keys typed into J-Link RTT Viewer's terminal (RTT down channel 0), or sent by tools/imu_live.py --method:
 *   0 = no tremor filter, 1 = moving average, 2 = Butterworth, 3 = Kalman (default), 4 = WFLC + Kalman 8 Hz,
 *   N = auto notch mode off -> auto (default) -> always on (Kalman only; docs/auto-notch.md). The "# ml" line once a
 *       second shows trem= (tremor-band gyro RMS, frequency) and notch= mode, ON/off, centre frequency.
 *   m = reset the max cycle counters.
 *   Tremor attenuation test (docs/tremor-attenuation-test.md): a synthetic tremor sine (2 deg) is added to pitch
 *   and roll before the tremor filter, so raw vs filtered can be compared at a known frequency:
 *     j = 6 Hz on MA, BW, KF and WFLC in turn, 10 s each (~40 s), then back to the previous filter
 *     J = sweep 3..12 Hz (1 Hz steps, 8 s each) on the same 4 filters (~5.5 min)
 *     n = 6 Hz on the current filter until n again
 *     (the test sine is added to the angles only, not the gyro, so the auto notch does not switch on: use N twice
 *      for "always on" to measure Kalman + notch)
 *     any of j / J / n / 0-4 while a test runs stops it. Keep the hand still on the table during the test.
 *   q = press mode: pinch keys (thumb FSR + bent finger, start-up default) <-> two
 *       FSR clicks (left / right). Bluetooth Control 17. Each pinch prints a "# PINCH" line.
 *   K = flex Kalman filter on (default) / off (median of 5 only). Bluetooth Control 18.
 *   # SWING index BENT / back (pinch mode): a finger rose past its gate / fell back; printed also in the quiet view.
 *   s = quiet: stop the periodic # live / # proc / # wflc / # mouse / # ml lines so only events show; s again = back.
 *       (imu_live's BLE rate, board yaw dots and notch mode come from those lines, so they pause too.)
 *   x = print peak stack / heap / Bluetooth message pool use ("# MEM" line).
 *   p<n> + Enter (while READY) = person n for the rehab recording: sets the condition order, back to segment 1.
 *
 * Button S1 (P304)
 *   short press while ready      -> 3 s countdown, then record one segment (30 s) of the rehab protocol
 *                                   (docs/rehab-recording.md)
 *   short press while recording  -> abort the segment (it is repeated on the next press)
 *   hold 2 s while ready         -> re-calibrate the gyro (keep the sensor still)
 *
 * LEDs (LED1 = P104, LED2 = P112), with Bluetooth on (APP_USE_BLE = 1)
 *   LED1 fast blink            : sensor not found (retry every 2 s); LED2 shows Bluetooth
 *   both on                    : calibrating, keep still
 *   LED1 slow blink            : ready; LED2 shows Bluetooth: off = not started, slow blink = advertising
 *                                (alternating with LED1),
 *                                on = connected, fast blink = streaming
 *   both blink fast            : countdown, get ready
 *   LED1 on, LED2 off          : recording
 * With APP_USE_BLE = 0: sensor not found = both blink together, ready = alternating (as in fw dec9-v2).
 */
#include "hal_data.h"
#include <math.h>
#include <stdio.h>
#include <stddef.h>
#include <string.h>
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "mpu6050.h"
#include "imu.h"
#include "tf_packet.h"
#include "analog.h"
#include "battery.h"
#include "mouse_link.h"
#include "board_time.h"
#include "ble_app.h"
#include "ble_imu_packet.h"
#include "tremor_filter.h"
#include "cursor.h"
#include "ml_score.h"
#include "session_log.h"

/* 1 = Bluetooth through the DA14531 Pmod on PMOD1 (SCI9 then belongs to the Pmod).
 * 0 = no Bluetooth; SCI9 prints the info and M lines at 115200 instead (needs a USB-serial adapter). */
#ifndef APP_USE_BLE
#define APP_USE_BLE              (1)
#endif

#if APP_USE_BLE
/* Up to this many whole tf_packets per notification. Each notification makes the main loop wait for the
 * DA14531 (UART transfer + next connection event); fewer, bigger notifications keep up more easily.
 * The 100 Hz sampling runs in the PendSV interrupt, so these waits never delay it. */
#define BLE_PKTS_PER_NOTIFY      (5U)
#define BLE_BATCH_MAX_AGE_MS     (40U)    /* send a part-full batch once its oldest packet is this old */
/* While the glove is a mouse, at most this many per notification: a 5-packet batch keeps the 115200-baud UART to
 * the DA14531 busy for about 19 ms, and a mouse report would have to wait behind it. 2 packets = about 8 ms.
 * For the lowest mouse latency switch the raw stream off over Bluetooth (glove_mouse.py --ble does). */
#define BLE_PKTS_PER_NOTIFY_MOUSE (2U)
_Static_assert((TF_PKT_LEN * BLE_PKTS_PER_NOTIFY) <= BLE_IMU_PACKET_MAX_LEN, "batch must fit the IMU Data characteristic");
#endif

/* ---------------------------------------------------------------- recording plan */
/* Rehab-score protocol (fw dec15-rehab-v1), replaces the Dec 8 rest/tilt/press labels.
 * Per person, 18 segments of 30 s:
 *   rest_table (condition normal) rep 1, rep 2
 *   then for each of the 4 conditions, in the person's order:
 *     rest_hold rep 1, voluntary rep 1, rest_hold rep 2, voluntary rep 2
 * The condition order comes from the person number (type "p3" + Enter in RTT Viewer while READY):
 * person n uses row (n-1) % 4 of a balanced 4x4 Latin square (Williams design), so across 4 people every
 * condition is in every position once and follows every other condition once. */
typedef enum e_rec_task
{
    TASK_REST_TABLE,
    TASK_REST_HOLD,
    TASK_VOLUNTARY,
} rec_task_t;

static const char * const g_task_names[] = {"rest_table", "rest_hold", "voluntary"};
static const char * const g_task_hints[] =
{
    "hand flat on the table, relaxed",
    "arm stretched out, palm down, hand as still as possible",
    "slow purposeful tilts and pointing as if aiming at targets, short pause on each, keep moving",
};
static const char * const g_cond_names[] = {"normal", "light", "heavy", "shake"};
static const char * const g_cond_hints[] =
{
    "nothing in the hand",
    "hold the filled 500 ml bottle in the gloved hand",
    "hold the filled 1 L bottle in the gloved hand",
    "no bottle, fake a small fast shake (about 5 per second) the whole time",
};
#define COND_COUNT         (4U)
static const uint8_t g_cond_order[COND_COUNT][COND_COUNT] =
{
    {0U, 1U, 3U, 2U},    /* p1, p5, ...: normal light shake heavy */
    {1U, 2U, 0U, 3U},    /* p2, p6, ...: light heavy normal shake */
    {2U, 3U, 1U, 0U},    /* p3, p7, ...: heavy shake light normal */
    {3U, 0U, 2U, 1U},    /* p4, p8, ...: shake normal heavy light */
};
#define SEG_TABLE_REPS     (2U)          /* rest_table segments at the start */
#define SEG_PER_COND       (4U)          /* rest_hold, voluntary, rest_hold, voluntary */
#define SEG_SECONDS        (30U)
#define SEG_TOTAL          (SEG_TABLE_REPS + (COND_COUNT * SEG_PER_COND))   /* 18 */
#define PERSON_MAX         (99U)
#define COUNTDOWN_MS       (3000U)

/* ---------------------------------------------------------------- pins and timing */
#define BUTTON_S1          (BSP_IO_PORT_03_PIN_04)
#define LONG_PRESS_MS      (2000U)
#define DOUBLE_PRESS_MS    (600U)
#define DEBOUNCE_TICKS     (3U)        /* 30 ms at 100 Hz */
#define RETRY_MS           (2000U)
#define LIVE_PRINT_MS      (250U)
#define PROC_PRINT_MS      (1000U)
#define I2C_HOLD_MAX       (5U)        /* failed ticks in a row bridged with the last sample (50 ms) */

typedef enum e_app_state
{
    ST_NO_SENSOR,
    ST_CAL,
    ST_READY,
    ST_COUNTDOWN,
    ST_REC,
} app_state_t;

/* Debug aids for the VS Code Watch / Live Watch panel. */
volatile uint32_t      g_hello_count   = 0U;                 /* printed info lines */
volatile fsp_err_t     g_uart_open_err = FSP_ERR_NOT_OPEN;   /* 0 if SCI9 opened OK */
volatile mpu6050_err_t g_mpu_err       = MPU6050_ERR_NO_ACK; /* 0 when the sensor works */
volatile uint8_t       g_mpu_who_am_i  = 0U;                 /* 0x68 (104) for an MPU-6050 */
volatile uint32_t      g_mpu_samples   = 0U;                 /* +100 per second */
volatile uint32_t      g_overruns      = 0U;                 /* 10 ms periods missed */
volatile uint32_t      g_loop_max_us   = 0U;                 /* longest 100 Hz pass since calibration, us */
volatile uint32_t      g_loop_win_us   = 0U;                 /* longest pass since the last live line, us */
volatile uint32_t      g_i2c_max_us    = 0U;                 /* longest sensor read since calibration, us */
volatile uint32_t      g_i2c_win_us    = 0U;                 /* longest sensor read since the last live line, us */
static uint32_t        g_cycles_per_us = 200U;

/* Finger packets (flex + FSR for games, type 0x07): the tick keeps the newest due one, the main loop sends it. */
static volatile bool     g_finger_due    = false;
static tf_finger_pkt_t   g_finger_pkt;
static uint16_t          g_finger_seq    = 0U;
static volatile uint32_t g_finger_sent   = 0U;
static volatile uint32_t g_finger_replaced = 0U;   /* a newer one replaced one that wasn't sent yet */

/* Rehab score (src/ml_score.c): written by the 100 Hz tick, sent over Bluetooth by the main loop. */
static volatile bool     g_ml_due        = false;
static volatile uint32_t g_ml_t_ms       = 0U;
static volatile uint16_t g_ml_p_milli    = 0U;
static volatile uint32_t g_ml_cyc_max    = 0U;
volatile uint32_t      g_rtt_dropped   = 0U;                 /* RTT lines lost because the PC read too slowly */
volatile uint32_t      g_uart_skipped  = 0U;                 /* M lines not sent because the UART was busy */
volatile uint32_t      g_pkt_sent      = 0U;                 /* binary packets put into RTT channel 1 */
volatile uint32_t      g_pkt_dropped   = 0U;                 /* binary packets skipped: channel 1 full (no PC reader) */
volatile uint32_t      g_ble_dropped   = 0U;                 /* packets thrown away: Bluetooth could not keep up */
volatile uint32_t      g_ble_pkts_sent = 0U;                 /* tf_packets sent over Bluetooth (several per notification) */
volatile analog_t      g_analog;                             /* latest flex / FSR / battery values */
volatile app_state_t   g_state         = ST_NO_SENSOR;
volatile float         g_pitch_deg     = 0.0F;
volatile float         g_roll_deg      = 0.0F;
/* Tremor filter + cursor (fw dec13-v1). */
volatile uint32_t      g_tremor_method_req = (uint32_t) TREMOR_DEFAULT_METHOD; /* write 0..3 in Live Watch to switch */
volatile uint32_t      g_notch_mode_req = 0xFFU;   /* auto notch mode request 0 off / 1 auto / 2 on (key N, Control 16) */
/* Requests from the PC over Bluetooth (ble_app_control_hook), carried out by the 100 Hz tick. */
static volatile bool g_cal_req      = false;
static volatile bool g_recenter_req = false;
static imu_yaw_t     g_yaw;                   /* yaw drift correction (tilt compensation + still-hand bias) */
static float         g_yaw_rate_dps = 0.0F;   /* gyro Z of the current sample, for yaw cursor mode */
static volatile bool    g_cursor_print_req = false;   /* Bluetooth asked: print the cursor settings */
static volatile bool    g_mouse_paused     = false;   /* double press S1: no mouse output */
static volatile bool    g_rtt_quiet        = false;   /* key s: no periodic lines (# live/# proc/# wflc/# mouse/# ml) */
static volatile bool    g_rtt_mouse_view   = false;   /* key o: "# mouse" lines instead of "# live"/"# proc"/... */
static int32_t          g_mview_dx         = 0;       /* mouse counts sent since the last "# mouse" line */
static int32_t          g_mview_dy         = 0;
static volatile uint8_t g_range_req_s      = 0U;      /* Bluetooth asked: range calibration, seconds */
static volatile bool    g_flexcal_req      = false;   /* Bluetooth asked: flex calibration */
volatile uint32_t    g_game_events  = 0U;     /* game events received over Bluetooth */

volatile float         g_pitch_filt_deg = 0.0F;              /* tremor-filtered angles */
volatile float         g_roll_filt_deg  = 0.0F;
volatile uint32_t      g_filt_cyc_max  = 0U;                 /* worst tremor_step() for pitch+roll, CPU cycles */
volatile uint32_t      g_cursor_cyc_max = 0U;                /* worst cursor_update(), CPU cycles */
volatile uint32_t      g_out_sent      = 0U;                 /* output packets put into RTT channel 2 */
volatile uint32_t      g_out_dropped   = 0U;                 /* skipped: channel 2 full (no PC reader) */
volatile mouse_report_t g_mouse;                             /* latest cursor report */
/* I2C robustness (Dec 12): one failed read is retried at once; up to I2C_HOLD_MAX failed ticks in a row reuse
 * the last good sample; only then is the sensor restarted (keeping the gyro bias, no re-calibration). */
volatile uint32_t      g_i2c_errors    = 0U;                 /* failed sensor reads (each attempt) */
volatile uint32_t      g_i2c_retry_ok  = 0U;                 /* a failed read that worked on the immediate retry */
volatile uint32_t      g_i2c_held      = 0U;                 /* ticks that reused the previous sample */
volatile uint32_t      g_sensor_restarts = 0U;               /* sensor re-initialised after a run of failures */

/* 1 ms SysTick time base and the 100 Hz tick: src/board_time.c. */

/* ---------------------------------------------------------------- UART (SCI9) */
/* Transmit queue: lines are copied in here and sent by the UART interrupt one chunk after another,
 * so printing never waits for the UART (115200 baud is ~11.5 bytes per ms). */
#if APP_USE_BLE
#define UART_Q_SIZE (16U)      /* SCI9 belongs to the DA14531: the text queue is never used, keep it tiny (saves 2 KB RAM) */
#else
#define UART_Q_SIZE (2048U)
#endif
static char              g_uart_q[UART_Q_SIZE];
static volatile uint32_t g_uart_q_head     = 0U;   /* next free byte (written by the main loop) */
static volatile uint32_t g_uart_q_tail     = 0U;   /* first unsent byte (moved by the interrupt) */
static volatile uint32_t g_uart_q_inflight = 0U;   /* bytes the driver is sending right now, 0 = idle */

/* Start sending the next contiguous chunk. Call with interrupts disabled or from the UART interrupt. */
static void uart_q_kick (void)
{
    uint32_t head = g_uart_q_head;
    uint32_t tail = g_uart_q_tail;
    if ((0U != g_uart_q_inflight) || (head == tail))
    {
        return;
    }

    uint32_t len = (head > tail) ? (head - tail) : (UART_Q_SIZE - tail);
    if (FSP_SUCCESS == R_SCI_UART_Write(&g_uart0_ctrl, (uint8_t const *) &g_uart_q[tail], len))
    {
        g_uart_q_inflight = len;
    }
    else
    {
        g_uart_q_tail = head;          /* driver refused: drop what is queued rather than stall */
    }
}

/* SCI9 UART callback (name set in configuration.xml, Stacks > g_uart0 > Callback). Runs in the interrupt.
 * With Bluetooth on, every SCI9 event belongs to the DA14531 driver (and g_uart_open_err stays "not open",
 * so uart0_send() never queues anything). */
void uart0_callback (uart_callback_args_t * p_args)
{
#if APP_USE_BLE
    ble_app_uart_callback(p_args);
#else
    if (UART_EVENT_TX_COMPLETE == p_args->event)
    {
        g_uart_q_tail     = (g_uart_q_tail + g_uart_q_inflight) % UART_Q_SIZE;
        g_uart_q_inflight = 0U;
        uart_q_kick();
    }
#endif
}

/* Queue a whole line for the UART. Returns false (nothing queued) if it doesn't fit. Never waits. */
static bool uart0_send (const char * p_str)
{
    if (FSP_SUCCESS != g_uart_open_err)
    {
        return false;
    }

    uint32_t len = (uint32_t) strlen(p_str);

    __disable_irq();
    uint32_t head = g_uart_q_head;
    uint32_t used = (head + UART_Q_SIZE - g_uart_q_tail) % UART_Q_SIZE;
    bool     fits = (len < (UART_Q_SIZE - 1U - used));
    __enable_irq();

    if (!fits)
    {
        return false;
    }

    for (uint32_t i = 0U; i < len; i++)
    {
        g_uart_q[(head + i) % UART_Q_SIZE] = p_str[i];
    }

    __disable_irq();
    g_uart_q_head = (head + len) % UART_Q_SIZE;
    uart_q_kick();
    __enable_irq();

    return true;
}

/* ---------------------------------------------------------------- printing helpers */
/* The one text buffer of the 100 Hz tick (PendSV) and of start-up before the tick runs: every user formats a
 * line into it and writes it out at once (rtt_write / log_print copy it), so they can share it (Dec 17 RAM trim:
 * replaced 6 separate static buffers, ~800 B). Never use it from the main loop or the Bluetooth callback, which the
 * tick can interrupt. 440 = the longest line, "# live". */
static char g_cur_line[440];

static void mem_print(void);           /* key x, defined near hal_entry() */

static void rtt_write (const char * p_str)
{
    if (0U == SEGGER_RTT_WriteString(0, p_str))
    {
        g_rtt_dropped++;               /* buffer full: whole line skipped, never half a line */
    }
}

/* RTT channel 1: binary IMU packets. 4 KB = 1.4 s of packets, so a PC that polls a bit late loses nothing. */
#define RTT_PKT_CHANNEL   (1U)
static uint8_t g_rtt_pkt_buf[4096];

/* RTT channel 2: processed output (tremor filter + cursor report), one tf_out packet per sample.
 * 1.5 KB = 0.4 s of packets; enough for a PC that polls every few ms (imu_live.py polls every 5 ms). */
#define RTT_OUT_CHANNEL   (2U)
static uint8_t g_rtt_out_buf[1536];

static void rtt_pkt_init (void)
{
    (void) SEGGER_RTT_ConfigUpBuffer(RTT_PKT_CHANNEL, "IMU", g_rtt_pkt_buf, sizeof(g_rtt_pkt_buf),
                                     SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    (void) SEGGER_RTT_ConfigUpBuffer(RTT_OUT_CHANNEL, "OUT", g_rtt_out_buf, sizeof(g_rtt_out_buf),
                                     SEGGER_RTT_MODE_NO_BLOCK_SKIP);
}

#if APP_USE_BLE
/* ---- Packets waiting to go out over Bluetooth (one tf_packet per notification) */
#define BLE_Q_LEN    (16U)
/* Written by the 100 Hz tick (PendSV interrupt), read by the main loop. The tick owns head, the main loop
 * owns tail; count is changed by the main loop only with interrupts off. */
static uint8_t           g_ble_q[BLE_Q_LEN][TF_PKT_LEN];
static uint32_t          g_ble_q_head  = 0U;   /* next slot to write */
static uint32_t          g_ble_q_tail  = 0U;   /* oldest packet */
static volatile uint32_t g_ble_q_count = 0U;

/* Main loop: forget the first n queued packets (n = all: empty the queue). */
static void ble_queue_pop (uint32_t n)
{
    __disable_irq();
    if (n > g_ble_q_count)
    {
        n = g_ble_q_count;
    }

    g_ble_q_tail   = (g_ble_q_tail + n) % BLE_Q_LEN;
    g_ble_q_count -= n;
    __enable_irq();
}

static void ble_queue_push (uint8_t const * p_bytes)
{
    if (!ble_app_can_send() || !ble_app_raw_enabled())
    {
        return;                          /* nobody listening (the main loop empties the queue) */
    }

    if (BLE_Q_LEN == g_ble_q_count)
    {
        g_ble_dropped++;                 /* full: forget this new packet (the receiver sees a gap in seq) */

        return;
    }

    memcpy(g_ble_q[g_ble_q_head], p_bytes, TF_PKT_LEN);
    g_ble_q_head = (g_ble_q_head + 1U) % BLE_Q_LEN;
    g_ble_q_count++;                     /* runs in the tick interrupt: the main loop can't interrupt it */
}

static uint32_t pkt_t_ms (uint8_t const * p)
{
    return (uint32_t) p[6] | ((uint32_t) p[7] << 8) | ((uint32_t) p[8] << 16) | ((uint32_t) p[9] << 24);
}

/* Send queued packets when Bluetooth can take them. Called all the time from the main loop.
 * Normal case (MTU >= 45): up to BLE_PKTS_PER_NOTIFY whole packets per notification, sent when the batch is
 * full or its oldest packet is BLE_BATCH_MAX_AGE_MS old. The receiver (tfpacket.StreamParser) splits them.
 * Small MTU (default 23 = 20-byte notifications): each packet goes in pieces (20 + 20 + 2 bytes), which the
 * receiver joins again by sync + CRC. That needs 3x the notifications, so expect drops at 100 Hz. */
static void ble_send_queued (void)
{
    static uint32_t chunk_off  = 0U;     /* small MTU: bytes of the oldest packet already sent */
    static bool     mtu_warned = false;
    static uint8_t  batch[TF_PKT_LEN * BLE_PKTS_PER_NOTIFY];

    if (0U == g_ble_q_count)
    {
        chunk_off = 0U;

        return;
    }

    if (!ble_app_can_send() || !ble_app_raw_enabled())
    {
        ble_queue_pop(BLE_Q_LEN);
        chunk_off  = 0U;
        mtu_warned = false;

        return;
    }

    uint32_t payload = ble_app_max_payload();
    uint32_t oldest  = g_ble_q_tail;
    uint32_t count   = g_ble_q_count;   /* may grow meanwhile, never shrinks here */
    if (0U == payload)
    {
        return;
    }

    if (payload >= TF_PKT_LEN)
    {
        chunk_off = 0U;                  /* MTU grew mid-packet: resend it whole (receiver resyncs) */

        uint32_t n_max = payload / TF_PKT_LEN;
        if (n_max > BLE_PKTS_PER_NOTIFY)
        {
            n_max = BLE_PKTS_PER_NOTIFY;
        }

        if (g_mouse_link_on && (n_max > BLE_PKTS_PER_NOTIFY_MOUSE))
        {
            n_max = BLE_PKTS_PER_NOTIFY_MOUSE;
        }

        if ((count < n_max) && ((board_millis() - pkt_t_ms(g_ble_q[oldest])) < BLE_BATCH_MAX_AGE_MS))
        {
            return;                      /* wait for a fuller batch */
        }

        uint32_t n = (count < n_max) ? count : n_max;
        for (uint32_t k = 0U; k < n; k++)
        {
            memcpy(&batch[k * TF_PKT_LEN], g_ble_q[(oldest + k) % BLE_Q_LEN], TF_PKT_LEN);
        }

        if (ble_app_send(batch, (uint16_t) (n * TF_PKT_LEN)))
        {
            ble_queue_pop(n);
            g_ble_pkts_sent += n;
        }

        return;
    }

    if (!mtu_warned)
    {
        static char line[140];
        snprintf(line, sizeof(line), "# BLE: receiver MTU is small (%lu-byte notifications); sending each %u-byte packet in pieces.\r\n",
                 (unsigned long) payload, (unsigned) TF_PKT_LEN);
        rtt_write(line);
        mtu_warned = true;
    }

    uint32_t len = TF_PKT_LEN - chunk_off;
    if (len > payload)
    {
        len = payload;
    }

    if (ble_app_send(&g_ble_q[oldest][chunk_off], (uint16_t) len))
    {
        chunk_off += len;
        if (chunk_off >= TF_PKT_LEN)
        {
            chunk_off = 0U;
            ble_queue_pop(1U);
            g_ble_pkts_sent++;
        }
    }
}
#endif /* APP_USE_BLE */

/* One binary packet on RTT channel 1 and (with Bluetooth on) into the BLE queue. Never waits;
 * a full RTT buffer skips the whole packet. p_raw NULL = no sensor (IMU fields 0, flag NO_IMU). */
/* Called from the tick for every sample with flex / FSR values: every 100 / g_ble_finger_hz samples the newest
 * values become the finger packet waiting to be sent (an unsent older one is replaced). */
static void finger_tick (uint32_t t_ms, uint8_t flags, analog_t const * p_an)
{
    static uint8_t count = 0U;
    uint8_t const  hz    = g_ble_finger_hz;

    if (0U == hz)
    {
        count = 0U;

        return;
    }

    uint8_t const every = (uint8_t) ((hz >= 100U) ? 1U : (100U / hz));
    if (++count < every)
    {
        return;
    }
    count = 0U;

    if (g_finger_due)
    {
        g_finger_replaced++;
    }
    g_finger_due = false;              /* the main loop must not read a half-written packet */
    __DMB();
    g_finger_pkt.flags = flags;
    g_finger_pkt.seq   = g_finger_seq++;
    g_finger_pkt.t_ms  = t_ms;
    memcpy(g_finger_pkt.flex, p_an->flex, sizeof(g_finger_pkt.flex));
    memcpy(g_finger_pkt.fsr, p_an->fsr, sizeof(g_finger_pkt.fsr));
    __DMB();
    g_finger_due = true;
}

static void send_packet (uint32_t seq, uint32_t t_ms, mpu6050_raw_t const * p_raw, uint8_t flags,
                         float pitch_deg, float roll_deg, analog_t const * p_analog)
{
    static const mpu6050_raw_t zero = {0};
    tf_imu_pkt_t pkt;
    uint8_t      bytes[TF_PKT_LEN];

    if (NULL == p_raw)
    {
        p_raw  = &zero;
        flags |= TF_PKT_FLAG_NO_IMU;
    }
    if (8 == IMU_ACCEL_RANGE_G)
    {
        flags |= TF_PKT_FLAG_ACCEL_8G;
    }

    if (NULL != p_analog)
    {
        flags |= TF_PKT_FLAG_ANALOG;
        finger_tick(t_ms, flags, p_analog);
        memcpy(pkt.flex, p_analog->flex, sizeof(pkt.flex));
        memcpy(pkt.fsr, p_analog->fsr, sizeof(pkt.fsr));
        pkt.batt_mv = p_analog->batt_mv;
    }
    else
    {
        memset(pkt.flex, 0, sizeof(pkt.flex));
        memset(pkt.fsr, 0, sizeof(pkt.fsr));
        pkt.batt_mv = 0U;
    }

    pkt.flags      = flags;
    pkt.seq        = (uint16_t) seq;
    pkt.t_ms       = t_ms;
    pkt.raw[0]     = p_raw->ax;
    pkt.raw[1]     = p_raw->ay;
    pkt.raw[2]     = p_raw->az;
    pkt.raw[3]     = p_raw->gx;
    pkt.raw[4]     = p_raw->gy;
    pkt.raw[5]     = p_raw->gz;
    pkt.pitch_cdeg = tf_cdeg(pitch_deg);
    pkt.roll_cdeg  = tf_cdeg(roll_deg);
    (void) tf_pkt_pack(&pkt, bytes);

    if (TF_PKT_LEN == SEGGER_RTT_Write(RTT_PKT_CHANNEL, bytes, TF_PKT_LEN))
    {
        g_pkt_sent++;
    }
    else
    {
        g_pkt_dropped++;
    }

#if APP_USE_BLE
    ble_queue_push(bytes);
#endif
}

/* Info line: RTT and UART. */
static void log_print (const char * p_str)
{
    g_hello_count++;
    rtt_write(p_str);
    (void) uart0_send(p_str);
}

/* Fixed-point text for a float with 2 decimals (printf %f is not used to keep the build small). */
static const char * f2s (char * p_buf, size_t size, float v)
{
    int32_t c   = (int32_t) ((v >= 0.0F) ? ((v * 100.0F) + 0.5F) : ((v * 100.0F) - 0.5F));
    const char * sign = (c < 0) ? "-" : "";
    uint32_t     a    = (uint32_t) ((c < 0) ? -c : c);
    snprintf(p_buf, size, "%s%lu.%02lu", sign, (unsigned long) (a / 100U), (unsigned long) (a % 100U));

    return p_buf;
}

static int32_t to_centi (float v)
{
    return (int32_t) ((v >= 0.0F) ? ((v * 100.0F) + 0.5F) : ((v * 100.0F) - 0.5F));
}

/* Append "*HH\r\n" where HH is the XOR of every character so far. */
static void add_checksum (char * p_line, size_t size)
{
    size_t  n  = strlen(p_line);
    uint8_t cs = 0U;
    for (size_t i = 0U; i < n; i++)
    {
        cs ^= (uint8_t) p_line[i];
    }

    snprintf(p_line + n, size - n, "*%02X\r\n", (unsigned) cs);
}

/* ---------------------------------------------------------------- LEDs and button */
static uint8_t g_pinch_led_ticks = 0U;   /* > 0: both LEDs on (a pinch was just seen), counted down per tick */

static void leds (bool led1, bool led2)
{
    R_IOPORT_PinWrite(&g_ioport_ctrl, LED1, led1 ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
    R_IOPORT_PinWrite(&g_ioport_ctrl, LED2, led2 ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

#if APP_USE_BLE
/* LED2 while no sensor / ready: Bluetooth state (off = not started, slow blink = advertising,
 * on = connected, fast blink = streaming). */
static bool led2_ble (bool slow, bool fast)
{
    switch (g_ble_state)
    {
        case BLE_APP_STATE_ADVERTISING:
        {
            return slow;
        }

        case BLE_APP_STATE_CONNECTED:
        {
            return true;
        }

        case BLE_APP_STATE_STREAMING:
        {
            return fast;
        }

        default:
        {
            return false;
        }
    }
}
#endif

static void leds_update (app_state_t st, uint32_t ms)
{
    bool slow = (0U == ((ms / 500U) % 2U));
    bool fast = (0U == ((ms / 100U) % 2U));
    switch (st)
    {
        case ST_NO_SENSOR:
        {
#if APP_USE_BLE
            leds(fast, led2_ble(slow, fast));
#else
            leds(slow, slow);
#endif
            break;
        }

        case ST_CAL:
        {
            leds(true, true);
            break;
        }

        case ST_READY:
        {
#if APP_USE_BLE
            leds(slow, led2_ble(!slow, fast));   /* advertising blinks opposite to LED1 */
#else
            leds(slow, !slow);
#endif
            break;
        }

        case ST_COUNTDOWN:
        {
            leds(fast, fast);
            break;
        }

        case ST_REC:
        default:
        {
            leds(true, false);
            break;
        }
    }
}

static bsp_io_level_t g_btn_idle_level = BSP_IO_LEVEL_HIGH;

/* S1 on P304: input with the internal pull-up. The level at start-up is taken as "not pressed",
 * so it works whether the board wires the switch to GND or to 3.3 V. */
static void button_init (void)
{
    (void) R_IOPORT_PinCfg(&g_ioport_ctrl, BUTTON_S1,
                           (uint32_t) IOPORT_CFG_PORT_DIRECTION_INPUT | (uint32_t) IOPORT_CFG_PULLUP_ENABLE);
    R_BSP_SoftwareDelay(1, BSP_DELAY_UNITS_MILLISECONDS);
    (void) R_IOPORT_PinRead(&g_ioport_ctrl, BUTTON_S1, &g_btn_idle_level);
}

typedef enum e_btn_event
{
    BTN_NONE,
    BTN_SHORT,                         /* released before LONG_PRESS_MS */
    BTN_LONG,                          /* held for LONG_PRESS_MS (fires once while still held) */
} btn_event_t;

/* Call once per 10 ms tick. */
static bool g_btn_down = false;       /* S1 held (debounced) */

static btn_event_t button_poll (void)
{
    static uint32_t same_count     = 0U;
    static uint32_t held_ticks     = 0U;
    static bool     long_sent      = false;

    bsp_io_level_t level = g_btn_idle_level;
    (void) R_IOPORT_PinRead(&g_ioport_ctrl, BUTTON_S1, &level);
    bool raw_pressed = (level != g_btn_idle_level);

    if (raw_pressed != g_btn_down)
    {
        same_count++;
        if (same_count >= DEBOUNCE_TICKS)
        {
            g_btn_down = raw_pressed;
            same_count     = 0U;
            if (g_btn_down)
            {
                held_ticks = 0U;
                long_sent  = false;
            }
            else if (!long_sent)
            {
                return BTN_SHORT;
            }
            else
            {
                /* Release after a long press: already reported. */
            }
        }
    }
    else
    {
        same_count = 0U;
    }

    if (g_btn_down && !long_sent)
    {
        held_ticks++;
        if ((held_ticks * 10U) >= LONG_PRESS_MS)
        {
            long_sent = true;

            return BTN_LONG;
        }
    }

    return BTN_NONE;
}

/* ---------------------------------------------------------------- application */
static imu_cal_t    g_cal;
static imu_filter_t g_filter;
static int16_t      g_bias[3] = {0, 0, 0};
static uint32_t     g_seg_idx = 0U;          /* 0 .. SEG_TOTAL-1, see the recording plan */
static uint32_t     g_person  = 1U;          /* 1..99, set with "p<n>" + Enter in RTT Viewer */

typedef struct st_seg_info
{
    rec_task_t task;
    uint32_t   cond;      /* index into g_cond_names */
    uint32_t   rep;       /* 1 or 2 */
    uint32_t   block;     /* 0 = rest_table, 1..4 = position of the condition in this person's order */
} seg_info_t;

static seg_info_t seg_info (uint32_t idx)
{
    seg_info_t info;
    if (idx < SEG_TABLE_REPS)
    {
        info.task  = TASK_REST_TABLE;
        info.cond  = 0U;
        info.rep   = idx + 1U;
        info.block = 0U;
    }
    else
    {
        uint32_t k = idx - SEG_TABLE_REPS;
        uint32_t pos = k / SEG_PER_COND;
        uint32_t in  = k % SEG_PER_COND;
        info.task  = ((in % 2U) == 0U) ? TASK_REST_HOLD : TASK_VOLUNTARY;
        info.cond  = g_cond_order[(g_person - 1U) % COND_COUNT][pos];
        info.rep   = (in / 2U) + 1U;
        info.block = pos + 1U;
    }

    return info;
}

/* "voluntary_heavy" etc.: the label written in the SEG lines (task and condition joined by '_'). */
static const char * seg_label (uint32_t idx)
{
    static char label[32];
    seg_info_t info = seg_info(idx);
    snprintf(label, sizeof(label), "%s_%s", g_task_names[info.task], g_cond_names[info.cond]);

    return label;
}

static uint32_t seg_rep (uint32_t idx)
{
    return seg_info(idx).rep;
}

/* Extra fields for "# SEG START": task, condition, person, block. */
static void seg_fields (uint32_t idx, char * p_buf, size_t len)
{
    seg_info_t info = seg_info(idx);
    snprintf(p_buf, len, "task=%s cond=%s person=p%lu block=%lu accel_lsb_per_g=%lu", g_task_names[info.task],
             g_cond_names[info.cond], (unsigned long) g_person, (unsigned long) info.block,
             (unsigned long) IMU_ACCEL_LSB_PER_G_INT);
}

static void print_order (void)
{
    char * const line = g_cur_line;   /* the tick's one shared text buffer */
    uint8_t const * o = g_cond_order[(g_person - 1U) % COND_COUNT];
    snprintf(line, sizeof(g_cur_line), "# PERSON p%lu: condition order %s, %s, %s, %s (after 2x rest_table)\r\n",
             (unsigned long) g_person, g_cond_names[o[0]], g_cond_names[o[1]], g_cond_names[o[2]],
             g_cond_names[o[3]]);
    log_print(line);
}

static void print_ready (void)
{
    char * const line = g_cur_line;   /* the tick's one shared text buffer */
    seg_info_t info = seg_info(g_seg_idx);
    bool new_block  = (g_seg_idx > 0U) && (seg_info(g_seg_idx - 1U).block != info.block);
    snprintf(line, sizeof(g_cur_line),
             "# READY p%lu. Next: %s %s rep %lu (segment %lu of %lu, %lu s). %s%s. Press S1 to start, hold S1 2 s "
             "to re-calibrate, type p<n>+Enter to change person.\r\n",
             (unsigned long) g_person, g_task_names[info.task], g_cond_names[info.cond], (unsigned long) info.rep,
             (unsigned long) (g_seg_idx + 1U), (unsigned long) SEG_TOTAL, (unsigned long) SEG_SECONDS,
             new_block ? "NEW CONDITION: rest about 1 minute first, then " : "",
             g_cond_hints[info.cond]);
    log_print(line);
}

/* ---------------------------------------------------------------- tremor filter + cursor */
static tremor_t g_tremor;
static bool     g_tremor_restart = true;     /* next output packet carries TF_OUT_FLAG_RESTART */
static bool     g_bias_valid     = false;    /* a calibration finished since power-up */

static void proc_restart (void)
{
    tremor_reset(&g_tremor);
    cursor_reset();
    g_tremor_restart = true;
}

/* Cursor settings and neutral pose, two RTT lines. */
static void cursor_print_gains (void)
{
    char * line = g_cur_line;
    static char b[6][16];
    float       g[CURSOR_DIR_COUNT];
    float       dz[CURSOR_DIR_COUNT];
    float       fl[CURSOR_DIR_COUNT];
    float       np = 0.0F;
    float       nr = 0.0F;
    bool        have = cursor_get_neutral(&np, &nr);
    cursor_get_gains(g);
    cursor_get_zones(dz, fl);
    static char const * const src_name[3] = {"ROLL (key y: yaw)", "YAW (key y: blend)", "BLEND yaw+roll (key y: roll)"};
    uint32_t src = cursor_x_source();
    snprintf(line, sizeof(g_cur_line), "# CURSOR left/right from %s, up/down %s (key i) | neutral pitch=%s roll=%s deg%s\r\n",
             src_name[(src > 2U) ? 0U : src], cursor_invert_y() ? "inverted" : "normal", f2s(b[4], 16, np),
             f2s(b[5], 16, nr), have ? "" : " (being taken)");
    rtt_write(line);
    static char const * const curve_name[4] = {"linear", "power 1.5", "squared", "mix (half linear, half squared)"};
    uint32_t cv = cursor_curve();
    snprintf(line, sizeof(g_cur_line), "# CURSOR speed curve: %s (key v) | yaw recentre at rest: %s (key e) | rest follow: %s (key f) | clutch: %s (key h)\r\n",
             curve_name[(cv > 3U) ? 1U : cv], cursor_yaw_recentre() ? "ON" : "OFF", cursor_rest_follow() ? "ON" : "OFF",
             cursor_clutch() ? "HELD" : "free");
    rtt_write(line);
    if (CURSOR_X_BLEND == src)
    {
        float fade = 0.0F;
        float rw   = 0.0F;
        cursor_get_blend(&fade, &rw);
        snprintf(line, sizeof(g_cur_line), "# CURSOR blend: held turn fades in %s s (keys t/T, 0 = never), roll share a=%s, yaw 1-a (keys w/W)\r\n",
                 f2s(b[0], 16, fade), f2s(b[1], 16, rw));
        rtt_write(line);
    }

    snprintf(line, sizeof(g_cur_line), "# CURSOR L/R/U/D dead zone %ld/%ld/%ld/%ld deg, full speed +%ld/%ld/%ld/%ld deg, gain %s/%s/%s/%s\r\n",
             (long) lroundf(dz[0]), (long) lroundf(dz[1]), (long) lroundf(dz[2]), (long) lroundf(dz[3]),
             (long) lroundf(fl[0]), (long) lroundf(fl[1]), (long) lroundf(fl[2]), (long) lroundf(fl[3]),
             f2s(b[0], 16, g[0]), f2s(b[1], 16, g[1]), f2s(b[2], 16, g[2]), f2s(b[3], 16, g[3]));
    rtt_write(line);
    uint32_t fl_mask = cursor_analog_floating();
    bool const pinch = (CURSOR_PRESS_PINCH == cursor_press_mode());
    snprintf(line, sizeof(g_cur_line), "# CURSOR clicks/scroll from FSR+flex: %s (key a) | ignored as unconnected:%s%s%s%s%s%s%s\r\n",
             cursor_analog_on() ? "ON" : "OFF", (fl_mask & 1U) ? (pinch ? " FSR-thumb" : " FSR-L") : "",
             ((fl_mask & 2U) && !pinch) ? " FSR-R" : "",
             (fl_mask & 4U) ? " flex-index" : "", (fl_mask & 8U) ? " flex-middle" : "", (fl_mask & 16U) ? " flex-ring" : "",
             ((fl_mask & 32U) && pinch) ? " flex-little" : "", (0U == (fl_mask & (pinch ? 61U : 31U))) ? " none" : "");
    rtt_write(line);
    rtt_write(cursor_flex_kalman() ? "# CURSOR flex filter: median of 5 + Kalman (key K: median only)\r\n"
                                   : "# CURSOR flex filter: median of 5 only (key K: + Kalman)\r\n");
    rtt_write(pinch ? "# CURSOR presses: PINCH keys (key q: two FSRs) | thumb FSR (A4) + index = left, middle = right, "
                      "ring = middle click, little = double click, no finger bent = left\r\n"
                    : "# CURSOR presses: TWO FSRs (key q: pinch keys) | FSR A4 = left click (no right click: A5 is the battery now)\r\n");
}

/* Range calibration (key k / Bluetooth), guided: 2 s at rest, then LEFT, RIGHT, UP, DOWN in turn with a countdown
 * and the angle reached so far once a second. The cursor holds still meanwhile. */
#define RANGE_READY_TICKS (200U)
static uint32_t g_range_ticks       = 0U;     /* ticks since the start, counted while it runs */
static uint32_t g_range_phase_ticks = 300U;   /* ticks per direction */

static void cursor_range_begin (uint32_t seconds)
{
    char * line = g_cur_line;
    uint32_t total = seconds * 100U;
    g_range_phase_ticks = (total > (RANGE_READY_TICKS + 400U)) ? ((total - RANGE_READY_TICKS) / 4U) : 100U;
    g_range_ticks       = 0U;
    cursor_range_start((RANGE_READY_TICKS + (4U * g_range_phase_ticks)) / 100U);
    snprintf(line, sizeof(g_cur_line), "# RANGE calibration, %lu s: move to each direction when asked, only as far as is comfortable, hold 1 s, then back to rest. The cursor stays still.\r\n",
             (unsigned long) ((RANGE_READY_TICKS + (4U * g_range_phase_ticks)) / 100U));
    rtt_write(line);
}

/* Once a second while the range calibration runs: what to do now, seconds left, best angle so far. */
static void cursor_range_prompt (float const rg[CURSOR_DIR_COUNT])
{
    static char const * const dir_name[CURSOR_DIR_COUNT] = {"LEFT", "RIGHT", "UP", "DOWN"};
    char * line = g_cur_line;
    uint32_t t = g_range_ticks++;
    if (0U != (t % 100U))
    {
        return;
    }

    if (t < RANGE_READY_TICKS)
    {
        snprintf(line, sizeof(g_cur_line), "# RANGE get ready: hand at rest, LEFT starts in %lu s\r\n",
                 (unsigned long) ((RANGE_READY_TICKS - t) / 100U));
    }
    else
    {
        uint32_t k   = t - RANGE_READY_TICKS;
        uint32_t d   = k / g_range_phase_ticks;
        d            = (d > 3U) ? 3U : d;
        uint32_t lft = ((g_range_phase_ticks * (d + 1U)) - k + 99U) / 100U;
        char const * how = (d >= CURSOR_DIR_UP) ? "tilt" : ((CURSOR_X_YAW == cursor_x_source()) ? "turn (yaw)"
                         : ((CURSOR_X_BLEND == cursor_x_source()) ? "turn and/or roll" : "roll"));
        snprintf(line, sizeof(g_cur_line), "# RANGE %lu/4 %s: %s the hand %s ... %lu s left | reached %ld deg\r\n",
                 (unsigned long) (d + 1U), dir_name[d], how, dir_name[d], (unsigned long) lft, (long) lroundf(rg[d]));
    }

    rtt_write(line);
}

/* Flex calibration (key b / Bluetooth 14), guided: 3 s fingers straight, 3 s bent, a line a second with the live
 * readings, then each finger's thresholds (cursor.h, cursor_flex_cal_start). */
static void flex_cal_begin (void)
{
    cursor_flex_cal_start();
    rtt_write("# FLEX calibration, 6 s: 3 s fingers STRAIGHT, then 3 s BENT (a loose fist, don't press the FSRs). "
              "The cursor stays still and nothing clicks meanwhile.\r\n");
}

static void flex_cal_print_result (void)
{
    static char const * const name[CURSOR_FLEX_USED] = {"index (scroll up)", "middle (scroll down)", "ring (back)",
                                                         "little (pinch only)"};
    char * line = g_cur_line;
    for (uint32_t f = 0U; f < CURSOR_FLEX_USED; f++)
    {
        cursor_flex_t fx;
        (void) cursor_flex_get(f, &fx);
        if (fx.enabled)
        {
            /* Thresholds back in raw ADC counts for the message. */
            uint16_t on  = fx.invert ? (uint16_t) (4095U - fx.on_above) : fx.on_above;
            uint16_t off = fx.invert ? (uint16_t) (4095U - fx.off_below) : fx.off_below;
            uint16_t sw  = fx.invert ? (uint16_t) (fx.straight - fx.bent) : (uint16_t) (fx.bent - fx.straight);
            snprintf(line, sizeof(g_cur_line), "# FLEX %s: straight %u, bent %u -> bent when %s %u, straight again %s %u (%u %% steady)%s\r\n",
                     name[f], fx.straight, fx.bent, fx.invert ? "below" : "above", on, fx.invert ? "above" : "below",
                     off, fx.ok_pct, (sw < 200U) ? " | small swing: a bigger divider resistor (~0.7 x straight R) helps" : "");
        }
        else
        {
            snprintf(line, sizeof(g_cur_line), "# FLEX %s: straight %u, bent %u, %u %% steady -> OFF (%s). Check the wiring, press b to try again.\r\n",
                     name[f], fx.straight, fx.bent, fx.ok_pct,
                     (fx.ok_pct < 70U) ? "while bent the reading kept falling back to straight or 0: loose contact?" : "straight and bent too close");
        }

        rtt_write(line);
    }

    rtt_write(cursor_analog_on() ? "# FLEX done. Scroll/back use these thresholds now (until reset).\r\n"
                                 : "# FLEX done. Clicks/scroll are OFF: press a to turn them on.\r\n");
}

static void flex_cal_prompt (uint32_t phase, uint32_t left_ms, analog_t const * p_an)
{
    char * line = g_cur_line;
    if (0U != ((left_ms / 10U) % 100U))
    {
        return;                            /* once a second */
    }

    snprintf(line, sizeof(g_cur_line), "# FLEX %lu/2 %s ... %lu s left | now index/middle/ring/little = %u/%u/%u/%u\r\n",
             (unsigned long) phase, (1U == phase) ? "fingers STRAIGHT" : "fingers BENT (loose fist)",
             (unsigned long) (left_ms / 1000U), (NULL != p_an) ? p_an->flex[0] : 0U, (NULL != p_an) ? p_an->flex[1] : 0U,
             (NULL != p_an) ? p_an->flex[2] : 0U, (NULL != p_an) ? p_an->flex[3] : 0U);
    rtt_write(line);
}

/* ---------------------------------------------------------------- tremor attenuation test (keys j / J / n)
 * Adds TREMOR_TEST_AMP_DEG * sin(2 pi f t) to pitch and roll before the tremor filter. The OUT packet carries the
 * frequency (byte 5, 0.1 Hz) and the angles with the sine already in, so tools/tremor_attenuation.py can measure
 * the filter's gain and delay at f from raw vs filtered. RAM: ~20 bytes. */
#define TREMOR_TEST_AMP_DEG    (2.0F)
#define TREMOR_TEST_6HZ_TICKS  (1000U)    /* 10 s per filter for j */
#define TREMOR_TEST_STEP_TICKS (800U)     /* 8 s per frequency for J (WFLC locks in ~2 s) */

static const uint8_t g_tt_methods[] = {(uint8_t) TREMOR_MA, (uint8_t) TREMOR_BW, (uint8_t) TREMOR_KF,
                                       (uint8_t) TREMOR_WFLC};
static const uint8_t g_tt_sweep_dhz[] = {30U, 40U, 50U, 60U, 70U, 80U, 90U, 100U, 110U, 120U};

typedef enum e_tt_mode
{
    TT_OFF = 0,
    TT_MANUAL,                         /* n: 6 Hz on the current filter */
    TT_AUTO_6HZ,                       /* j */
    TT_AUTO_SWEEP                      /* J */
} tt_mode_t;

static tt_mode_t g_tt_mode = TT_OFF;
static uint8_t   g_tt_m_idx;           /* index in g_tt_methods */
static uint8_t   g_tt_f_idx;           /* index in g_tt_sweep_dhz */
static uint8_t   g_tt_dhz;             /* current frequency, 0.1 Hz; 0 = off */
static uint8_t   g_tt_prev_method;
static uint16_t  g_tt_ticks;           /* ticks left in this step */
static float     g_tt_phase;           /* rad */

static void tt_announce (void)
{
    char * line = g_cur_line;          /* shared tick buffer (no extra RAM) */
    snprintf(line, sizeof(g_cur_line), "# TEST %lu.%lu Hz sine %s deg on filter %s\r\n", (unsigned long) (g_tt_dhz / 10U),
             (unsigned long) (g_tt_dhz % 10U), "2", tremor_method_name((tremor_method_t) g_tremor_method_req));
    rtt_write(line);
}

static void tt_stop (bool restore)
{
    if (TT_OFF == g_tt_mode)
    {
        return;
    }

    if (restore && (TT_MANUAL != g_tt_mode))
    {
        g_tremor_method_req = g_tt_prev_method;
    }

    g_tt_mode = TT_OFF;
    g_tt_dhz  = 0U;
    rtt_write("# TEST done (test sine off)\r\n");
}

static void tt_start (tt_mode_t mode)
{
    g_tt_mode        = mode;
    g_tt_m_idx       = 0U;
    g_tt_f_idx       = 0U;
    g_tt_phase       = 0.0F;
    g_tt_prev_method = (uint8_t) g_tremor.method;
    if (TT_MANUAL == mode)
    {
        g_tt_dhz   = 60U;
        g_tt_ticks = 0U;
    }
    else
    {
        g_tremor_method_req = g_tt_methods[0];
        g_tt_dhz            = (TT_AUTO_SWEEP == mode) ? g_tt_sweep_dhz[0] : 60U;
        g_tt_ticks          = (TT_AUTO_SWEEP == mode) ? (uint16_t) TREMOR_TEST_STEP_TICKS
                                                      : (uint16_t) TREMOR_TEST_6HZ_TICKS;
        rtt_write((TT_AUTO_SWEEP == mode) ? "# TEST sweep 3..12 Hz on ma, bw, kf, wflc: ~5.5 min, keep the hand still\r\n"
                                          : "# TEST 6 Hz on ma, bw, kf, wflc: 40 s, keep the hand still\r\n");
    }

    tt_announce();
}

/* Once per sample, before the tremor filter: returns the sine to add (deg) and moves the test on. */
static float tt_step (void)
{
    if (TT_OFF == g_tt_mode)
    {
        return 0.0F;
    }

    float const w = (2.0F * 3.14159265F * 0.1F * (float) g_tt_dhz) * TREMOR_DT_S;
    float const v = TREMOR_TEST_AMP_DEG * sinf(g_tt_phase);
    g_tt_phase += w;
    if (g_tt_phase > 3.14159265F)
    {
        g_tt_phase -= 2.0F * 3.14159265F;
    }

    if ((TT_MANUAL != g_tt_mode) && (g_tt_ticks > 0U) && (0U == --g_tt_ticks))
    {
        /* Next frequency, else next filter, else done. */
        bool next_method = true;
        if (TT_AUTO_SWEEP == g_tt_mode)
        {
            g_tt_f_idx++;
            next_method = (g_tt_f_idx >= (uint8_t) sizeof(g_tt_sweep_dhz));
            if (next_method)
            {
                g_tt_f_idx = 0U;
            }
        }

        if (next_method)
        {
            g_tt_m_idx++;
        }

        if (g_tt_m_idx >= (uint8_t) sizeof(g_tt_methods))
        {
            tt_stop(true);
        }
        else
        {
            g_tremor_method_req = g_tt_methods[g_tt_m_idx];
            g_tt_dhz            = (TT_AUTO_SWEEP == g_tt_mode) ? g_tt_sweep_dhz[g_tt_f_idx] : 60U;
            g_tt_ticks          = (TT_AUTO_SWEEP == g_tt_mode) ? (uint16_t) TREMOR_TEST_STEP_TICKS
                                                               : (uint16_t) TREMOR_TEST_6HZ_TICKS;
            tt_announce();
        }
    }

    return v;
}

/* Keys typed in J-Link RTT Viewer (or sent by tools/imu_live.py --method): 0 none, 1 moving average,
 * 2 Butterworth, 3 Kalman, 4 WFLC + Kalman 8 Hz, m = max cycle counters back to 0. */
static void proc_keys (void)
{
    static bool     person_entry = false;   /* after 'p': digits form the person number until Enter */
    static uint32_t person_num   = 0U;
    static uint32_t person_idle  = 0U;      /* ticks since the last key of the number */
    int key = SEGGER_RTT_GetKey();
    if (person_entry)
    {
        if ((key >= '0') && (key <= '9'))
        {
            person_num  = (person_num * 10U) + (uint32_t) (key - '0');
            person_idle = 0U;
            if (person_num > PERSON_MAX)
            {
                person_num = PERSON_MAX + 1U;   /* reported as invalid below */
            }

            return;
        }

        /* Enter, any other key, or 1.5 s without a key ends the number (RTT Viewer may send no line end). */
        person_idle++;
        if ((key < 0) && (person_idle < 150U))
        {
            return;
        }

        person_entry = false;
        if ((person_num < 1U) || (person_num > PERSON_MAX))
        {
            log_print("# PERSON not changed: type p1 .. p99 then Enter.\r\n");
        }
        else if (ST_READY != g_state)
        {
            /* Only while READY, so a running segment keeps its labels. */
            log_print("# PERSON not changed: only while READY (not during countdown or recording).\r\n");
        }
        else
        {
            g_person  = person_num;
            g_seg_idx = 0U;
            print_order();
            print_ready();
        }

        return;
    }

    if (('p' == key) || ('P' == key))
    {
        person_entry = true;
        person_num   = 0U;
        person_idle  = 0U;
    }
    else if ((key >= '0') && (key < ('0' + (int) TREMOR_METHOD_COUNT)))
    {
        tt_stop(false);                      /* a method chosen by hand ends any test */
        g_tremor_method_req = (uint32_t) (key - '0');
    }
    else if ('N' == key)
    {
        g_notch_mode_req = (g_tremor.notch_mode + 1U) % (uint32_t) TREMOR_NOTCH_MODE_COUNT;   /* off -> auto -> on */
    }
    else if (('j' == key) || ('J' == key) || ('n' == key))
    {
        if (TT_OFF != g_tt_mode)
        {
            tt_stop(true);
        }
        else
        {
            tt_start(('j' == key) ? TT_AUTO_6HZ : (('J' == key) ? TT_AUTO_SWEEP : TT_MANUAL));
        }
    }
    else if ((NULL != strchr("lLrRuUdD", key)) && (0 != key))
    {
        /* Per-direction cursor gain: lower case -0.1, upper case +0.1 (l left, r right, u up, d down). */
        float    g[CURSOR_DIR_COUNT];
        uint32_t dir = (('l' == key) || ('L' == key)) ? CURSOR_DIR_LEFT
                     : ((('r' == key) || ('R' == key)) ? CURSOR_DIR_RIGHT
                     : ((('u' == key) || ('U' == key)) ? CURSOR_DIR_UP : CURSOR_DIR_DOWN));
        cursor_get_gains(g);
        g[dir] += ((key >= 'A') && (key <= 'Z')) ? 0.1F : -0.1F;
        cursor_set_gains(g[0], g[1], g[2], g[3]);
        cursor_print_gains();
    }
    else if ('c' == key)
    {
        g_recenter_req = true;               /* recentre: the next 0.3 s become the neutral pose */
        rtt_write("# CURSOR recentre: hold the hand at rest for 0.3 s\r\n");
    }
    else if ('g' == key)
    {
        cursor_print_gains();
    }
    else if ('i' == key)
    {
        cursor_set_invert_y(!cursor_invert_y());
        cursor_print_gains();
    }
    else if ('a' == key)
    {
        cursor_set_analog(!cursor_analog_on());
        cursor_print_gains();
    }
    else if (('t' == key) || ('T' == key) || ('w' == key) || ('W' == key))
    {
        /* Blend settings: t/T fade time -/+0.5 s (below 0.5 = 0, no fade), w/W roll share a -/+0.05. */
        float fade = 0.0F;
        float rw   = 0.0F;
        cursor_get_blend(&fade, &rw);
        if (('t' == key) || ('T' == key))
        {
            fade += ('T' == key) ? 0.5F : -0.5F;
            fade  = (fade < 0.49F) ? 0.0F : fade;
        }
        else
        {
            rw = fminf(fmaxf(rw + (('W' == key) ? 0.05F : -0.05F), 0.0F), 1.0F);
        }

        cursor_set_blend(fade, rw);
        cursor_print_gains();
    }
    else if ('s' == key)
    {
        g_rtt_quiet = !g_rtt_quiet;
        rtt_write(g_rtt_quiet ? "# VIEW quiet: no live lines, only events (key s: live lines back)\r\n"
                              : "# VIEW live lines back (key s: quiet)\r\n");
    }
    else if ('o' == key)
    {
        /* RTT view: "# mouse" lines (direction, counts, still) instead of the usual "# live" set, and back. */
        g_rtt_mouse_view = !g_rtt_mouse_view;
        rtt_write(g_rtt_mouse_view ? "# VIEW mouse: one '# mouse' line per 0.25 s (key o: back to '# live')\r\n"
                                   : "# VIEW live: '# live' / '# proc' lines (key o: mouse view)\r\n");
    }
    else if ('h' == key)
    {
        /* Clutch (until there is a glove gesture): first h holds the cursor still, the next h lets go and the pose
         * the hand is in becomes the new rest. */
        cursor_set_clutch(!cursor_clutch());
        rtt_write(cursor_clutch() ? "# CLUTCH held: move the hand to a comfortable rest, then h again\r\n"
                                  : "# CLUTCH released: this pose is the new rest (hold it 0.3 s)\r\n");
    }
    else if ('f' == key)
    {
        cursor_set_rest_follow(!cursor_rest_follow());
        cursor_print_gains();
    }
    else if ('e' == key)
    {
        cursor_set_yaw_recentre(!cursor_yaw_recentre());
        cursor_print_gains();
    }
    else if ('v' == key)
    {
        /* Speed curve: linear -> power 1.5 -> squared -> mix -> linear. */
        cursor_set_curve((cursor_curve() + 1U) % 4U);
        cursor_print_gains();
    }
    else if ('y' == key)
    {
        /* Cycle left/right source: roll -> yaw -> blend -> roll. */
        cursor_set_x_source((cursor_x_source() + 1U) % 3U);
        g_recenter_req = true;
        cursor_print_gains();
    }
    else if ('k' == key)
    {
        cursor_range_begin(14U);
    }
    else if ('b' == key)
    {
        flex_cal_begin();
    }
    else if ('q' == key)
    {
        cursor_set_press_mode((CURSOR_PRESS_PINCH == cursor_press_mode()) ? CURSOR_PRESS_TWO_FSR : CURSOR_PRESS_PINCH);
        cursor_print_gains();
    }
    else if ('K' == key)
    {
        cursor_set_flex_kalman(!cursor_flex_kalman());
        cursor_print_gains();
    }
    else if ('x' == key)
    {
        mem_print();
    }
    else if ('m' == key)
    {
        g_filt_cyc_max   = 0U;
        g_cursor_cyc_max = 0U;
    }
    else
    {
        /* No key or not ours. */
    }

    if ((g_tremor_method_req < (uint32_t) TREMOR_METHOD_COUNT) && (g_tremor_method_req != (uint32_t) g_tremor.method))
    {
        char * const line = g_cur_line;
        tremor_set_method(&g_tremor, (tremor_method_t) g_tremor_method_req);
        g_tremor_restart = true;
        snprintf(line, sizeof(g_cur_line), "# FILTER method=%s (%lu)\r\n", tremor_method_name(g_tremor.method),
                 (unsigned long) g_tremor.method);
        rtt_write(line);
    }

    if (g_notch_mode_req < (uint32_t) TREMOR_NOTCH_MODE_COUNT)
    {
        char line[80];                 /* on the stack: rtt_write copies it at once */
        tremor_set_notch_mode(&g_tremor, (tremor_notch_mode_t) g_notch_mode_req);
        g_notch_mode_req = 0xFFU;
        snprintf(line, sizeof(line), "# NOTCH mode=%s (%lu)%s\r\n",
                 tremor_notch_mode_name((tremor_notch_mode_t) g_tremor.notch_mode), (unsigned long) g_tremor.notch_mode,
                 (TREMOR_KF == g_tremor.method) ? "" : " (Kalman only: key 3)");
        rtt_write(line);
    }
}

static uint16_t sat16 (uint32_t v)
{
    return (v > 0xFFFFU) ? (uint16_t) 0xFFFFU : (uint16_t) v;
}

/* Tremor filter + cursor mapping for one sample, then the output packet on RTT channel 2.
 * imu_valid false (no sensor / calibrating): angles are not filtered, the cursor only sees the analog side. */
static void proc_sample (uint32_t seq, uint32_t t_ms, bool imu_valid, float pitch_deg, float roll_deg,
                         analog_t const * p_an)
{
    float const inj = imu_valid ? tt_step() : 0.0F;   /* tremor test sine (keys j / J / n), else 0 */
    pitch_deg += inj;
    roll_deg  += inj;
    float in[2]  = {pitch_deg, roll_deg};
    float out[2] = {0.0F, 0.0F};
    uint32_t filt_cyc = 0U;

    if (imu_valid)
    {
        uint32_t c0 = DWT->CYCCNT;
        tremor_step(&g_tremor, in, out);
        filt_cyc = DWT->CYCCNT - c0;
        if (filt_cyc > g_filt_cyc_max)
        {
            g_filt_cyc_max = filt_cyc;
        }
    }
    else
    {
        tremor_reset(&g_tremor);       /* start settled again when the angles come back */
        g_tremor_restart = true;
    }

    g_pitch_filt_deg = out[0];
    g_roll_filt_deg  = out[1];

    cursor_in_t ci;
    memset(&ci, 0, sizeof(ci));
    ci.t_ms          = t_ms;
    ci.imu_valid     = imu_valid;
    ci.pitch_deg     = out[0];
    ci.roll_deg      = out[1];
    ci.pitch_raw_deg = imu_valid ? pitch_deg : 0.0F;
    ci.roll_raw_deg  = imu_valid ? roll_deg : 0.0F;
    ci.yaw_rate_dps  = imu_valid ? g_yaw_rate_dps : 0.0F;
    ci.yaw_still     = imu_valid && g_yaw.still;
    ci.analog_valid  = (NULL != p_an);
    if (NULL != p_an)
    {
        memcpy(ci.flex, p_an->flex, sizeof(ci.flex));
        memcpy(ci.fsr, p_an->fsr, sizeof(ci.fsr));
    }

    mouse_report_t rep = {0U, 0, 0, 0};
    uint32_t       c1  = DWT->CYCCNT;
    if (g_recenter_req)
    {
        g_recenter_req = false;
        cursor_reset();                       /* this sample's angle becomes the new neutral */
    }

    if (0U != g_range_req_s)
    {
        cursor_range_begin(g_range_req_s);
        g_range_req_s = 0U;
    }

    if (g_flexcal_req)
    {
        g_flexcal_req = false;
        flex_cal_begin();
    }

    if (g_cursor_print_req)
    {
        g_cursor_print_req = false;
        cursor_print_gains();
    }

    c1 = DWT->CYCCNT;                         /* time cursor_update() alone, not the RTT prints above */
    bool           send = cursor_update(&ci, &rep);
    uint32_t const c2   = DWT->CYCCNT;
    {
        uint32_t fph = 0U;
        uint32_t fms = 0U;
        int      fst = cursor_flex_cal_state(&fph, &fms);
        if (1 == fst)
        {
            flex_cal_prompt(fph, fms, p_an);
        }
        else if (2 == fst)
        {
            flex_cal_print_result();
            g_recenter_req = true;            /* b also takes the new rest pose (Dec 17): hand relaxed, 0.3 s */
            rtt_write("# CURSOR recentre after flex calibration: relax the hand at rest for 0.3 s\r\n");
        }
        else
        {
            /* Not running. */
        }
    }
    {
        float rg[CURSOR_DIR_COUNT];
        int   st = cursor_range_state(rg);
        if (1 == st)
        {
            cursor_range_prompt(rg);
        }
        else if (2 == st)
        {
            char * line = g_cur_line;
            bool   any  = (rg[0] >= 12.0F) || (rg[1] >= 12.0F) || (rg[2] >= 12.0F) || (rg[3] >= 12.0F);
            snprintf(line, sizeof(g_cur_line), "# RANGE done: L/R/U/D %ld/%ld/%ld/%ld deg %s\r\n",
                     (long) lroundf(rg[0]), (long) lroundf(rg[1]), (long) lroundf(rg[2]), (long) lroundf(rg[3]),
                     any ? "(a direction under 12 deg keeps its old setting)"
                         : "- no movement seen, settings unchanged. Press k to try again.");
            rtt_write(line);
            cursor_print_gains();
        }
        else
        {
            /* Not running. */
        }
    }
    {
        /* Pinch mode: "# SWING" event line whenever a finger rises past its gate or falls back (also in the quiet
         * view, key s), so a bend can be seen without the live lines. */
        static uint32_t swing_seen = 0U;
        float           sn[CURSOR_FLEX_USED];
        float           sg[CURSOR_FLEX_USED];
        uint32_t const  sm = cursor_swing(sn, sg);
        if ((sm != swing_seen) && (CURSOR_PRESS_PINCH == cursor_press_mode()))
        {
            static char const * const sname[CURSOR_FLEX_USED] = {"index", "middle", "ring", "little"};
            static char               sb[2][16];
            for (uint32_t f = 0U; f < CURSOR_FLEX_USED; f++)
            {
                uint32_t const bit = 1UL << f;
                if ((sm ^ swing_seen) & bit)
                {
                    snprintf(g_cur_line, sizeof(g_cur_line), "# SWING %s %s (rise %s of swing, gate %s)\r\n",
                             sname[f], (0U != (sm & bit)) ? "BENT" : "back", f2s(sb[0], 16, sn[f]),
                             f2s(sb[1], 16, sg[f]));
                    rtt_write(g_cur_line);
                }
            }
        }

        swing_seen = sm;
    }
    {
        /* Pinch mode: one line per pinch, so the glove test shows which finger the board saw. */
        static uint32_t pinch_seen = 0U;
        uint32_t        pf         = 0U;
        float           ps         = 0.0F;
        uint32_t        pn         = cursor_pinch_last(&pf, &ps);
        if (pn != pinch_seen)
        {
            static char const * const fname[CURSOR_PINCH_NO_FINGER + 1U] = {"index", "middle", "ring", "little",
                                                                            "no finger moved"};
            uint8_t const k     = cursor_pinch_key(pf);
            char const *  kname = (CURSOR_PINCH_DOUBLE == k) ? "double click" : ((MOUSE_BTN_RIGHT == k) ? "right click"
                                : ((MOUSE_BTN_MIDDLE == k) ? "middle click" : ((MOUSE_BTN_BACK == k) ? "back" : "left click")));
            static char b1[4][16];
            float       rr[CURSOR_FLEX_USED];
            cursor_pinch_rises(rr);
            (void) ps;
            snprintf(g_cur_line, sizeof(g_cur_line),
                     "# PINCH %lu: thumb + %s -> %s | rise (share of swing) index %s middle %s ring %s little %s\r\n",
                     (unsigned long) pn, fname[(pf > CURSOR_PINCH_NO_FINGER) ? CURSOR_PINCH_NO_FINGER : pf], kname,
                     f2s(b1[0], 16, rr[0]), f2s(b1[1], 16, rr[1]), f2s(b1[2], 16, rr[2]), f2s(b1[3], 16, rr[3]));
            rtt_write(g_cur_line);
            pinch_seen        = pn;
            g_pinch_led_ticks = 30U;           /* 0.3 s: both LEDs on */
        }
    }
    {
        /* Log the neutral pose once it has been taken (start-up, calibration, recentre). */
        static bool had_neutral = false;
        float       np, nr;
        bool        have = cursor_get_neutral(&np, &nr);
        if (have && !had_neutral)
        {
            cursor_print_gains();
        }

        had_neutral = have;
    }
    uint32_t       cursor_cyc = c2 - c1;
    if (cursor_cyc > g_cursor_cyc_max)
    {
        g_cursor_cyc_max = cursor_cyc;
    }

    {
        /* Mouse stopped (double press S1) or safety stop: report nothing, after one report that releases all. */
        static bool was_quiet = false;
        static bool was_safety = false;
        bool        safety     = cursor_safety_stopped();
        bool        quiet      = g_mouse_paused;
        if (safety && !was_safety)
        {
            log_print("# CURSOR SAFETY STOP: yaw past 90 deg or full speed too long. Rest the hand 2 s (or key c / double press S1) to recentre and resume.\r\n");
        }
        else if (!safety && was_safety)
        {
            log_print("# CURSOR resumed: new centre taken\r\n");
        }
        else
        {
            /* No change. */
        }

        was_safety = safety;
        if (quiet)
        {
            send = !was_quiet;
            memset(&rep, 0, sizeof(rep));
        }

        was_quiet = quiet;
    }

    g_mouse = rep;
#if APP_USE_BLE
    mouse_link_add(&rep, send, t_ms);        /* sent as a Bluetooth mouse report by the main loop (mouse_link.c) */
#endif

    /* The report also goes out on RTT channel 2 (tf_out packet) for logging. */
    tf_out_pkt_t pkt;
    uint8_t      bytes[TF_OUT_LEN];
    pkt.flags = (uint8_t) ((g_tremor_restart && imu_valid) ? TF_OUT_FLAG_RESTART : 0U);
    pkt.flags |= (uint8_t) (imu_valid ? TF_OUT_FLAG_IMU : 0U);
    pkt.flags |= (uint8_t) (send ? TF_OUT_FLAG_SEND : 0U);
    pkt.flags |= (uint8_t) ((NULL != p_an) ? TF_OUT_FLAG_ANALOG : 0U);
    pkt.flags |= (uint8_t) ((imu_valid && g_yaw.still) ? TF_OUT_FLAG_STILL : 0U);
    pkt.flags |= (uint8_t) (cursor_clutch() ? TF_OUT_FLAG_CLUTCH : 0U);
    pkt.flags |= (uint8_t) ((g_mouse_paused || cursor_safety_stopped()) ? TF_OUT_FLAG_STOPPED : 0U);
    pkt.method     = (uint8_t) g_tremor.method;
    pkt.inject     = (imu_valid && (TT_OFF != g_tt_mode)) ? g_tt_dhz : 0U;
    pkt.seq        = (uint16_t) seq;
    pkt.t_ms       = t_ms;
    pkt.in[0]      = ci.pitch_raw_deg;
    pkt.in[1]      = ci.roll_raw_deg;
    pkt.out[0]     = out[0];
    pkt.out[1]     = out[1];
    pkt.buttons    = rep.buttons;
    pkt.dx         = rep.dx;
    g_mview_dx    += rep.dx;
    g_mview_dy    += rep.dy;
    pkt.dy         = rep.dy;
    pkt.wheel      = rep.wheel;
    pkt.filt_cyc   = sat16(filt_cyc);
    pkt.cursor_cyc = sat16(cursor_cyc);
    (void) tf_out_pack(&pkt, bytes);
    if (imu_valid)
    {
        g_tremor_restart = false;
    }

    if (TF_OUT_LEN == SEGGER_RTT_Write(RTT_OUT_CHANNEL, bytes, TF_OUT_LEN))
    {
        g_out_sent++;
    }
    else
    {
        g_out_dropped++;
    }
}

static void start_cal (void)
{
    imu_cal_reset(&g_cal);
    imu_yaw_reset(&g_yaw);
    log_print("# CALIBRATING gyro: let go of S1 and rest the hand for 4 s (roughly still is enough)\r\n");
    g_state = ST_CAL;
}

/* Try to start the sensor. On success goes to calibration. */
static void sensor_start (void)
{
    char * const line = g_cur_line;   /* the tick's one shared text buffer */
    uint8_t id = 0U;

    g_mpu_err      = mpu6050_init(&id);
    g_mpu_who_am_i = id;
    if (MPU6050_OK == g_mpu_err)
    {
        snprintf(line, sizeof(g_cur_line), "# MPU6050 ready: WHO_AM_I=0x%02X, +-%d g, +-500 dps, DLPF 44 Hz, 100 Hz\r\n", id,
                 (int) IMU_ACCEL_RANGE_G);
        log_print(line);
        log_print("# imu columns: M,seq,t_ms,ax,ay,az,gx,gy,gz,temp,flags*XORHEX (raw counts; " IMU_ACCEL_LSB_STR " LSB/g, 65.5 LSB/dps)\r\n");
        if (g_bias_valid)
        {
            /* Restart after I2C failures: the gyro bias from the last calibration still holds, and the hand
             * is probably moving, so don't calibrate again (hold S1 2 s for that). */
            g_sensor_restarts++;
            snprintf(line, sizeof(g_cur_line), "# SENSOR RESTARTED (keeping gyro_bias_raw=%d,%d,%d)\r\n",
                     g_bias[0], g_bias[1], g_bias[2]);
            log_print(line);
            imu_filter_reset(&g_filter);
            proc_restart();
            g_state = ST_READY;
            print_ready();
        }
        else
        {
            start_cal();
        }
    }
    else
    {
        snprintf(line, sizeof(g_cur_line), "# ERROR MPU6050: %s (code %d, WHO_AM_I=0x%02X). Retrying every 2 s.\r\n",
                 mpu6050_err_str(g_mpu_err), (int) g_mpu_err, id);
        log_print(line);
        g_state = ST_NO_SENSOR;
    }
}

/* FlexPlay "M" line on the UART, only if the UART is free (never waits). */
static void uart_send_m_line (uint32_t seq, uint32_t t_ms, mpu6050_raw_t const * p_raw)
{
#if APP_USE_BLE
    FSP_PARAMETER_NOT_USED(seq);       /* SCI9 talks to the DA14531, not to a terminal */
    FSP_PARAMETER_NOT_USED(t_ms);
    FSP_PARAMETER_NOT_USED(p_raw);

    return;
#endif
    static char line[120];
    snprintf(line, sizeof(line), "M,%lu,%lu.000,%d,%d,%d,%d,%d,%d,%d,0", (unsigned long) seq, (unsigned long) t_ms,
             p_raw->ax, p_raw->ay, p_raw->az, p_raw->gx, p_raw->gy, p_raw->gz, p_raw->temp);
    add_checksum(line, sizeof(line));
    if (!uart0_send(line))
    {
        g_uart_skipped++;
    }
}

/* Sample number. Advances by one per 100 Hz tick, also for ticks that were missed (a pass that took longer
 * than 10 ms, e.g. a sensor restart), so a receiver sees those as lost packets (gap in seq). */
static uint32_t g_seq = 0U;

#if APP_USE_BLE
static int16_t get_i16 (uint8_t const * p)
{
    return (int16_t) (uint16_t) ((uint16_t) p[0] | ((uint16_t) p[1] << 8));
}

static const char * game_evt_name (uint8_t type)
{
    static const char * const names[] = {"?", "click", "pop", "miss", "spawn", "start", "end", "mark"};

    return (type < (sizeof(names) / sizeof(names[0]))) ? names[type] : "?";
}

/* Commands from the PC over Bluetooth (Control characteristic, ble_app.h). Runs in the main loop inside the
 * Bluetooth callback: only records requests (the 100 Hz tick carries them out) and writes RTT lines. */
void ble_app_control_hook (uint8_t const * p, uint16_t len)
{
    static char line[160];

    switch (p[0])
    {
        case BLE_CTRL_CMD_METHOD:
        {
            if ((len >= 2U) && (p[1] < (uint8_t) TREMOR_METHOD_COUNT))
            {
                g_tremor_method_req = p[1];          /* applied by proc_keys() in the tick */
            }

            break;
        }

        case BLE_CTRL_CMD_NOTCH:
        {
            if ((len >= 2U) && (p[1] < (uint8_t) TREMOR_NOTCH_MODE_COUNT))
            {
                g_notch_mode_req = p[1];             /* applied by proc_keys() in the tick */
            }

            break;
        }

        case BLE_CTRL_CMD_RECAL:
        {
            g_cal_req = true;
            rtt_write("# BLE control: recalibrate requested (keep the hand still)\r\n");
            break;
        }

        case BLE_CTRL_CMD_RECENTER:
        {
            g_recenter_req = true;
            rtt_write("# BLE control: cursor recentred\r\n");
            break;
        }

        case BLE_CTRL_CMD_GAINS:
        {
            if (len >= 9U)
            {
                float g[CURSOR_DIR_COUNT];
                for (uint32_t i = 0U; i < CURSOR_DIR_COUNT; i++)
                {
                    uint16_t v = (uint16_t) ((uint16_t) p[1U + (2U * i)] | ((uint16_t) p[2U + (2U * i)] << 8));
                    g[i] = (0xFFFFU == v) ? -1.0F : ((float) v / 100.0F);
                }

                cursor_set_gains(g[0], g[1], g[2], g[3]);
                g_cursor_print_req = true;   /* printed by the tick (shared buffer) */
            }

            break;
        }

        case BLE_CTRL_CMD_XSRC:
        {
            if (len >= 2U)
            {
                cursor_set_x_source(p[1]);   /* 0 roll, 1 yaw, 2 blend; others ignored */
                g_recenter_req = true;
                g_cursor_print_req = true;   /* printed by the tick (shared buffer) */
            }

            break;
        }

        case BLE_CTRL_CMD_INVERTY:
        {
            if (len >= 2U)
            {
                cursor_set_invert_y(0U != p[1]);
                g_cursor_print_req = true;
            }

            break;
        }

        case BLE_CTRL_CMD_ANALOG:
        {
            if (len >= 2U)
            {
                cursor_set_analog(0U != p[1]);
                g_cursor_print_req = true;
            }

            break;
        }

        case BLE_CTRL_CMD_CLUTCH:
        {
            if (len >= 2U)
            {
                cursor_set_clutch(0U != p[1]);
                g_cursor_print_req = true;
            }

            break;
        }

        case BLE_CTRL_CMD_RESTFOLLOW:
        {
            if (len >= 2U)
            {
                cursor_set_rest_follow(0U != p[1]);
                g_cursor_print_req = true;
            }

            break;
        }

        case BLE_CTRL_CMD_RECENTRE:
        {
            if (len >= 2U)
            {
                cursor_set_yaw_recentre(0U != p[1]);
                g_cursor_print_req = true;
            }

            break;
        }

        case BLE_CTRL_CMD_CURVE:
        {
            if (len >= 2U)
            {
                cursor_set_curve(p[1]);      /* 0..3, others ignored */
                g_cursor_print_req = true;
            }

            break;
        }

        case BLE_CTRL_CMD_BLEND:
        {
            /* 0E fade(0.1 s units, 0 = no fade) weight(0.01 units); 0xFF keeps that one. */
            if (len >= 3U)
            {
                float fade = 0.0F;
                float rw   = 0.0F;
                cursor_get_blend(&fade, &rw);
                cursor_set_blend((0xFFU == p[1]) ? fade : ((float) p[1] / 10.0F),
                                 (0xFFU == p[2]) ? rw : ((float) p[2] / 100.0F));
                g_cursor_print_req = true;
            }

            break;
        }

        case BLE_CTRL_CMD_FLEXKF:
        {
            if (len >= 2U)
            {
                cursor_set_flex_kalman(0U != p[1]);
                g_cursor_print_req = true;
            }

            break;
        }

        case BLE_CTRL_CMD_PRESSMODE:
        {
            if (len >= 2U)
            {
                cursor_set_press_mode(p[1]);   /* 0 two FSRs, 1 pinch keys; others ignored */
                g_cursor_print_req = true;
            }

            break;
        }

        case BLE_CTRL_CMD_FLEXCAL:
        {
            g_flexcal_req = true;              /* started by the tick */
            break;
        }

        case BLE_CTRL_CMD_SESSION:
        {
            session_log_command(p, len, board_millis());
            if ((len >= 2U) && (0x00U == p[1]))
            {
                snprintf(line, sizeof(line), "# session history: sending %u rounds%s\r\n",
                         (unsigned) session_log_count(),
                         (ble_app_max_payload() < TF_HIST_LEN) ? " (MTU too small: needs 73)" : "");
                rtt_write(line);
            }
            else if ((len >= 3U) && (0x01U == p[1]))
            {
                rtt_write((0U == session_log_count()) ? "# session history erased\r\n" : "# session history NOT erased\r\n");
            }
            else
            {
                /* patient / clock / manual start, end: shown when the round is saved */
            }

            break;
        }

        case BLE_CTRL_CMD_RANGE:
        {
            g_range_req_s = ((len >= 2U) && (p[1] >= 3U) && (p[1] <= 60U)) ? p[1] : 14U;   /* started by the tick */
            break;
        }

        case BLE_CTRL_CMD_ZONES:
        {
            if (len >= 9U)
            {
                for (uint32_t i = 0U; i < CURSOR_DIR_COUNT; i++)
                {
                    uint16_t v = (uint16_t) ((uint16_t) p[1U + (2U * i)] | ((uint16_t) p[2U + (2U * i)] << 8));
                    cursor_set_zone(i, (0xFFFFU == v) ? -1.0F : ((float) v / 100.0F), -1.0F);
                }

                g_cursor_print_req = true;   /* printed by the tick (shared buffer) */
            }

            break;
        }

        case BLE_CTRL_CMD_CURSOR:
        {
            if (len >= 7U)
            {
                uint16_t dz = (uint16_t) ((uint16_t) p[1] | ((uint16_t) p[2] << 8));
                uint16_t ft = (uint16_t) ((uint16_t) p[3] | ((uint16_t) p[4] << 8));
                uint16_t sp = (uint16_t) ((uint16_t) p[5] | ((uint16_t) p[6] << 8));
                cursor_set_tuning((0xFFFFU == dz) ? -1.0F : ((float) dz / 100.0F),
                                  (0xFFFFU == ft) ? -1.0F : ((float) ft / 100.0F),
                                  (0xFFFFU == sp) ? -1.0F : (float) sp);
                snprintf(line, sizeof(line), "# BLE control: cursor dead_zone=%u ft=%u (0.01 deg) speed=%u (FFFF = unchanged)\r\n",
                         (unsigned) dz, (unsigned) ft, (unsigned) sp);
                rtt_write(line);
            }

            break;
        }

        case BLE_CTRL_CMD_GAME:
        {
            /* 10 ver type flags seq(2) game_t_ms(4) a0 a1 a2 a3 (2 each). Logged with the sample it arrived at:
             * G,ver,type,name,flags,game_seq,game_t_ms,a0,a1,a2,a3,board_seq,board_t_ms */
            if ((len < BLE_GAME_LEN) || (BLE_GAME_VERSION != p[1]))
            {
                snprintf(line, sizeof(line), "# BLE control: game event ignored (len %u, version %u)\r\n",
                         (unsigned) len, (unsigned) ((len >= 2U) ? p[1] : 0U));
                rtt_write(line);
                break;
            }

            uint32_t gt = (uint32_t) p[6] | ((uint32_t) p[7] << 8) | ((uint32_t) p[8] << 16) | ((uint32_t) p[9] << 24);
            g_game_events++;
            session_log_game(p[2], get_i16(&p[10]), get_i16(&p[12]), get_i16(&p[14]), get_i16(&p[16]),
                             board_millis());
            snprintf(line, sizeof(line), "G,%u,%u,%s,%u,%u,%lu,%d,%d,%d,%d,%lu,%lu\r\n", (unsigned) p[1],
                     (unsigned) p[2], game_evt_name(p[2]), (unsigned) p[3],
                     (unsigned) ((uint16_t) p[4] | ((uint16_t) p[5] << 8)), (unsigned long) gt,
                     (int) get_i16(&p[10]), (int) get_i16(&p[12]), (int) get_i16(&p[14]), (int) get_i16(&p[16]),
                     (unsigned long) g_seq, (unsigned long) board_millis());
            rtt_write(line);
            break;
        }

        default:
        {
            break;
        }
    }
}
#endif

/* Rehab score: one sample per tick (accel in g, gyro in deg/s with the bias removed). Once a second, when a 2 s
 * window ends: an RTT line and a Bluetooth packet (type 0x06) with P(healthy) and the session index. */
static void ml_tick (uint32_t t_ms, imu_sample_t const * p_s)
{
    float const acc[3]  = { p_s->ax_g, p_s->ay_g, p_s->az_g };
    float const gyro[3] = { p_s->gx_dps, p_s->gy_dps, p_s->gz_dps };
    float       p       = 0.0F;
    uint32_t    c0      = DWT->CYCCNT;
    bool        done    = ml_score_step(acc, gyro, &p);
    uint32_t    cyc     = DWT->CYCCNT - c0;
    if (cyc > g_ml_cyc_max)
    {
        g_ml_cyc_max = cyc;
    }
    if (done)
    {
        char * const line = g_cur_line;   /* ml_tick runs in the tick */
        ml_window_stats_t w;
        ml_score_last_window(&w);
        session_log_tick_window(&w);       /* the round being played (if any) collects it */
        tremor_notch_window(&g_tremor, w.tremor_rms_dps, w.gyro_rms_dps, w.tremor_freq_hz);   /* auto notch */
        g_ml_p_milli = (uint16_t) ((p * 1000.0F) + 0.5F);
        g_ml_t_ms    = t_ms;
        g_ml_due     = true;
        unsigned const f10 = (unsigned) ((w.tremor_freq_hz * 10.0F) + 0.5F);
        unsigned const t10 = (unsigned) ((w.tremor_rms_dps * 10.0F) + 0.5F);
        snprintf(line, sizeof(g_cur_line),
                 "# ml p=%u.%03u idx=%u n=%u step_max=%lu us trem=%u.%u dps %u.%u Hz notch=%s %s %u.%u Hz\r\n",
                 (unsigned) (g_ml_p_milli / 1000U), (unsigned) (g_ml_p_milli % 1000U), (unsigned) ml_score_index(),
                 (unsigned) ml_score_windows(), (unsigned long) (g_ml_cyc_max / g_cycles_per_us), t10 / 10U,
                 t10 % 10U, f10 / 10U, f10 % 10U, tremor_notch_mode_name((tremor_notch_mode_t) g_tremor.notch_mode),
                 tremor_notch_active(&g_tremor) ? "ON" : "off",
                 (unsigned) ((unsigned) ((g_tremor.notch_f * 10.0F) + 0.5F) / 10U),
                 (unsigned) ((unsigned) ((g_tremor.notch_f * 10.0F) + 0.5F) % 10U));
        if (!g_rtt_quiet)
        {
            rtt_write(line);
        }
    }
}

#if APP_USE_BLE
/* Main loop: send the newest finger packet (second priority, after mouse reports). The packet is copied with the
 * tick's interrupt masked, so a new one can't be written half-way through the copy. */
static void finger_send (void)
{
    if (!g_finger_due)
    {
        return;
    }

    uint8_t  bytes[TF_SMALL_LEN];
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    tf_finger_pkt_t const pkt = g_finger_pkt;
    __set_PRIMASK(primask);
    (void) tf_finger_pack(&pkt, bytes);

    if (ble_app_send_finger(bytes, TF_SMALL_LEN))
    {
        primask = __get_PRIMASK();
        __disable_irq();
        if (g_finger_pkt.seq == pkt.seq)
        {
            g_finger_due = false;      /* a newer one that arrived meanwhile stays due */
        }
        __set_PRIMASK(primask);
        g_finger_sent++;
    }
}

/* Main loop: save a finished round, and send the session history after CMD_SESSION 00 (lowest priority: only when
 * the mouse has nothing waiting, one record at a time). */
static void session_service (void)
{
    static char line[200];
    int const   r = session_log_service(board_millis());
    if (0 != r)
    {
        uint8_t rec[SLOG_REC_LEN];
        (void) session_log_last(rec);
        snprintf(line, sizeof(line),
                 "# round %u saved%s: level %u popped %u missed %u rt %u ms | rehab %u (%u windows) tremor %u.%02u dps "
                 "@ %u.%02u Hz | tilt %u/%u (0.1 deg) | %u rounds stored\r\n",
                 (unsigned) slog_get_u16(&rec[4]), (r > 0) ? "" : " FAILED (flash)", (unsigned) rec[18],
                 (unsigned) slog_get_u16(&rec[20]), (unsigned) slog_get_u16(&rec[22]), (unsigned) slog_get_u16(&rec[24]),
                 (unsigned) rec[28], (unsigned) slog_get_u16(&rec[30]), (unsigned) (slog_get_u16(&rec[36]) / 100U),
                 (unsigned) (slog_get_u16(&rec[36]) % 100U), (unsigned) (slog_get_u16(&rec[38]) / 100U),
                 (unsigned) (slog_get_u16(&rec[38]) % 100U), (unsigned) slog_get_u16(&rec[32]),
                 (unsigned) slog_get_u16(&rec[34]), (unsigned) session_log_count());
        rtt_write(line);
    }
}

static void history_send (void)
{
    uint8_t rec[SLOG_REC_LEN];
    uint8_t left = 0U;
    if (!ble_app_can_send() || (ble_app_max_payload() < TF_HIST_LEN) || !session_log_next_history(rec, &left))
    {
        return;
    }

    uint8_t bytes[TF_HIST_LEN];
    (void) tf_hist_pack(rec, left, bytes);
    if (ble_app_send(bytes, TF_HIST_LEN))
    {
        session_log_history_sent();
    }
}

/* Main loop: send the latest rehab score packet when the link has room. */
static void ml_send (void)
{
    if (g_ml_due && ble_app_can_send())
    {
        tf_ml_pkt_t pkt =
        {
            .windows     = ml_score_windows(),
            .t_ms        = g_ml_t_ms,
            .p_milli     = g_ml_p_milli,
            .index       = ml_score_index(),
            .step_us_max = (uint16_t) ((g_ml_cyc_max / g_cycles_per_us) > 65535U ? 65535U : (g_ml_cyc_max / g_cycles_per_us)),
        };
        uint8_t bytes[TF_SMALL_LEN];
        (void) tf_ml_pack(&pkt, bytes);
        if (ble_app_send(bytes, TF_SMALL_LEN))
        {
            g_ml_due = false;
        }
    }
}
#endif

/* One 100 Hz pass. */
static void app_tick (uint32_t t_ms)
{
    static uint32_t state_ms     = 0U;   /* time the current state started */
    static uint32_t seg_samples  = 0U;
    static uint32_t seg_drop0    = 0U;
    static uint32_t seg_over0    = 0U;
    static uint32_t last_live_ms = 0U;
    static uint32_t last_retry   = 0U;
    static app_state_t prev      = ST_NO_SENSOR;

    char * const line = g_cur_line;   /* the tick's one shared text buffer */

    if (g_state != prev)
    {
        state_ms = t_ms;
        prev     = g_state;
    }

    btn_event_t btn = button_poll();
    if (BTN_SHORT == btn)
    {
        /* Double press of S1 (two short presses within 0.6 s): stop / resume the mouse from the glove, no PC
         * needed. Resuming also recentres. The first press of the pair may have started a recording countdown or
         * aborted a segment as usual; the second one is used here, and cancels a countdown. */
        static uint32_t last_short_ms = 0U;
        static bool     have_last     = false;
        if (have_last && ((t_ms - last_short_ms) <= DOUBLE_PRESS_MS))
        {
            have_last = false;
            btn       = BTN_NONE;
            if (g_mouse_paused || cursor_safety_stopped())
            {
                g_mouse_paused = false;
                g_recenter_req = true;
                log_print("# MOUSE ON (double press S1): hold the hand at rest 0.3 s for the new centre\r\n");
            }
            else
            {
                g_mouse_paused = true;
                log_print("# MOUSE STOPPED (double press S1). Double press again to resume.\r\n");
            }

            if (ST_COUNTDOWN == g_state)
            {
                g_state = ST_READY;
                print_ready();
            }
        }
        else
        {
            have_last     = true;
            last_short_ms = t_ms;
        }
    }

    proc_keys();

    /* ---- flex sensors, FSRs, battery: read every tick, sent in every packet */
    analog_t        an;
    analog_t const * p_an = NULL;
    if (analog_read(&an))
    {
        g_analog = an;
        p_an     = &an;
    }

    if (ST_NO_SENSOR == g_state)
    {
        /* Keep the packets coming (IMU fields 0, flag NO_IMU) so the flex/FSR side and Bluetooth can be
         * tested on a board without the MPU-6050. */
        send_packet(g_seq, t_ms, NULL, 0U, 0.0F, 0.0F, p_an);
        proc_sample(g_seq, t_ms, false, 0.0F, 0.0F, p_an);
        g_seq++;

        if ((t_ms - last_retry) >= RETRY_MS)
        {
            last_retry = t_ms;
            sensor_start();
        }

        return;
    }

    /* ---- read the sensor (one immediate retry unless the bus timed out, which already took 20 ms) */
    static mpu6050_raw_t last_raw    = {0};
    static uint32_t      fail_streak = 0U;
    mpu6050_raw_t raw = {0};
    uint32_t      i0  = DWT->CYCCNT;
    mpu6050_err_t err = mpu6050_read_raw(&raw);
    if (MPU6050_OK != err)
    {
        g_i2c_errors++;
        if (MPU6050_ERR_TIMEOUT != err)
        {
            err = mpu6050_read_raw(&raw);
            if (MPU6050_OK == err)
            {
                g_i2c_retry_ok++;
            }
            else
            {
                g_i2c_errors++;
            }
        }
    }

    if ((MPU6050_OK != err) && (fail_streak < I2C_HOLD_MAX) && (ST_CAL != g_state))
    {
        /* Short glitch: reuse the last good sample so the cursor and the 100 Hz stream keep going. */
        fail_streak++;
        g_i2c_held++;
        raw = last_raw;
        err = MPU6050_OK;
    }
    else if (MPU6050_OK == err)
    {
        fail_streak = 0U;
        last_raw    = raw;
    }
    else
    {
        fail_streak = 0U;              /* give up: the sensor is restarted below */
    }

    uint32_t      i2c_us = (DWT->CYCCNT - i0) / g_cycles_per_us;
    if (i2c_us > g_i2c_win_us)
    {
        g_i2c_win_us = i2c_us;
    }

    if (i2c_us > g_i2c_max_us)
    {
        g_i2c_max_us = i2c_us;
    }

    g_mpu_err = err;
    if (MPU6050_OK != err)
    {
        if (ST_REC == g_state)
        {
            snprintf(line, sizeof(g_cur_line), "# SEG ABORT idx=%lu label=%s rep=%lu reason=sensor\r\n",
                     (unsigned long) g_seg_idx, seg_label(g_seg_idx), (unsigned long) seg_rep(g_seg_idx));
            log_print(line);
        }

        snprintf(line, sizeof(g_cur_line), "# ERROR MPU6050 read: %s\r\n", mpu6050_err_str(err));
        log_print(line);
        g_state    = ST_NO_SENSOR;
        last_retry = t_ms;

        return;
    }

    g_mpu_samples++;
    uart_send_m_line(g_seq, t_ms, &raw);

    int16_t accel[3] = {raw.ax, raw.ay, raw.az};
    int16_t gyro[3]  = {raw.gx, raw.gy, raw.gz};

    /* ---- calibration */
    if (ST_CAL == g_state)
    {
        if (g_btn_down)
        {
            imu_cal_reset(&g_cal);             /* still holding S1 (long press = recalibrate): start after release */
        }

        int r = imu_cal_add(&g_cal, gyro);
        if (r < 0)
        {
            snprintf(line, sizeof(g_cur_line), "# CAL: hand turned too much, starting again (try %u of %u). Hold it roughly still; small tremor is fine.\r\n",
                     (unsigned) g_cal.retries + 1U, (unsigned) IMU_CAL_MAX_RETRIES + 1U);
            log_print(line);
        }
        else if (r > 0)
        {
            g_bias[0] = g_cal.bias[0];
            g_bias[1] = g_cal.bias[1];
            g_bias[2] = g_cal.bias[2];
            snprintf(line, sizeof(g_cur_line), "# CAL gyro_bias_raw=%d,%d,%d%s\r\n", g_bias[0], g_bias[1], g_bias[2],
                     g_cal.moved ? " (kept although the hand moved: if the cursor creeps, recentre or recalibrate)" : "");
            log_print(line);
            imu_filter_reset(&g_filter);
            proc_restart();
            ml_score_reset();          /* the rehab score's session starts at each calibration */
            g_bias_valid  = true;
            g_overruns    = 0U;        /* the live line counts from here: anything earlier was start-up */
            g_loop_max_us = 0U;
            g_i2c_max_us  = 0U;
            g_state       = ST_READY;
            print_order();
            print_ready();
        }
        else
        {
            /* Still collecting. */
        }

        send_packet(g_seq, t_ms, &raw, 0U, 0.0F, 0.0F, p_an);   /* not calibrated yet: angles are 0 */
        proc_sample(g_seq, t_ms, false, 0.0F, 0.0F, p_an);
        g_seq++;

        return;
    }

    /* ---- filter (ready, countdown and recording) */
    imu_sample_t s;
    imu_convert(accel, gyro, g_bias, &s);
    imu_filter_update(&g_filter, &s);
    ml_tick(t_ms, &s);
    session_log_tick(t_ms, true, g_filter.pitch_deg, g_filter.roll_deg);
    g_pitch_deg = g_filter.pitch_deg;
    g_roll_deg  = g_filter.roll_deg;

    uint8_t flags = TF_PKT_FLAG_CALIBRATED;
    if (ST_REC == g_state)
    {
        flags |= TF_PKT_FLAG_RECORDING;
    }
    else if (ST_COUNTDOWN == g_state)
    {
        flags |= TF_PKT_FLAG_COUNTDOWN;
    }
    else
    {
        /* Ready. */
    }

    send_packet(g_seq, t_ms, &raw, flags, g_filter.pitch_deg, g_filter.roll_deg, p_an);
    g_yaw_rate_dps = imu_yaw_rate(&g_yaw, &s);
    proc_sample(g_seq, t_ms, true, g_filter.pitch_deg, g_filter.roll_deg, p_an);

    switch (g_state)
    {
        case ST_READY:
        {
            if (BTN_SHORT == btn)
            {
                seg_info_t info = seg_info(g_seg_idx);
                snprintf(line, sizeof(g_cur_line), "# GET READY: %s %s rep %lu (p%lu) starts in %lu s: %s; %s\r\n",
                         g_task_names[info.task], g_cond_names[info.cond], (unsigned long) info.rep,
                         (unsigned long) g_person, (unsigned long) (COUNTDOWN_MS / 1000U),
                         g_task_hints[info.task], g_cond_hints[info.cond]);
                log_print(line);
                g_state = ST_COUNTDOWN;
            }
            else if ((BTN_LONG == btn) || g_cal_req)
            {
                g_cal_req = false;
                start_cal();
            }
            else if (g_rtt_quiet)
            {
                /* Quiet (key s): no periodic lines, only the '#' event lines (calibration, PINCH, CURSOR, ...). */
            }
            else if (g_rtt_mouse_view && ((t_ms - last_live_ms) >= LIVE_PRINT_MS))
            {
                /* Mouse view (key o): what was sent as the mouse in the last 0.25 s. HID dy > 0 = down. */
                last_live_ms = t_ms;
                int32_t const mx = g_mview_dx;
                int32_t const my = g_mview_dy;
                g_mview_dx = 0;
                g_mview_dy = 0;
                char const * h = (mx > 0) ? "RIGHT" : ((mx < 0) ? "LEFT" : "");
                char const * v = (my > 0) ? "DOWN" : ((my < 0) ? "UP" : "");
                snprintf(line, sizeof(g_cur_line), "# mouse dir=%s%s%s%s dx=%ld dy=%ld still=%d clutch=%d stopped=%d\r\n", h,
                         ((h[0] != '\0') && (v[0] != '\0')) ? "+" : "", v,
                         ((h[0] == '\0') && (v[0] == '\0')) ? "none" : "", (long) mx, (long) my, (int) g_yaw.still,
                         (int) cursor_clutch(), (int) (g_mouse_paused || cursor_safety_stopped()));
                rtt_write(line);
            }
            else if ((t_ms - last_live_ms) >= LIVE_PRINT_MS)
            {
                static char b[12][16];
                last_live_ms = t_ms;
                snprintf(line, sizeof(g_cur_line),
                         "# live pitch=%s roll=%s yaw=%s side=%s deg (still=%d zbias=%s dps) | a=%s,%s,%s g | w=%s,%s,%s dps | loop now=%lu max=%lu us | i2c now=%lu max=%lu us | overruns=%lu rtt_drop=%lu pkt=%lu pkt_drop=%lu | flex=%u,%u,%u,%u fsr=%u batt=%s V | ble=%d sent=%lu drop=%lu err=%lu stuck=%lu slow=%lu bpkt=%lu\r\n",
                         f2s(b[0], 16, g_filter.pitch_deg), f2s(b[1], 16, g_filter.roll_deg), f2s(b[9], 16, cursor_get_yaw()), f2s(b[11], 16, cursor_get_side()), (int) g_yaw.still, f2s(b[10], 16, g_yaw.bias[2]),
                         f2s(b[2], 16, s.ax_g), f2s(b[3], 16, s.ay_g), f2s(b[4], 16, s.az_g),
                         f2s(b[5], 16, s.gx_dps), f2s(b[6], 16, s.gy_dps), f2s(b[7], 16, s.gz_dps),
                         (unsigned long) g_loop_win_us, (unsigned long) g_loop_max_us,
                         (unsigned long) g_i2c_win_us, (unsigned long) g_i2c_max_us,
                         (unsigned long) g_overruns, (unsigned long) g_rtt_dropped,
                         (unsigned long) g_pkt_sent, (unsigned long) g_pkt_dropped,
                         g_analog.flex[0], g_analog.flex[1], g_analog.flex[2], g_analog.flex[3],
                         g_analog.fsr[0], f2s(b[8], 16, (float) g_analog.batt_mv / 1000.0F),
#if APP_USE_BLE
                         (int) g_ble_state, (unsigned long) g_ble_packets_sent, (unsigned long) g_ble_dropped,
                         (unsigned long) g_ble_send_errors, (unsigned long) g_ble_inflight_resets,
                         (unsigned long) g_ble_restarts, (unsigned long) g_ble_pkts_sent);
#else
                         -1, 0UL, 0UL, 0UL, 0UL, 0UL, 0UL);
#endif
                g_loop_win_us = 0U;    /* "now" = worst pass in the last 250 ms */
                g_i2c_win_us  = 0U;
                rtt_write(line);   /* RTT only, so the UART keeps carrying the M lines */

                static uint32_t last_proc_ms = 0U;
                if ((t_ms - last_proc_ms) >= PROC_PRINT_MS)
                {
                    static char b2[2][16];
                    last_proc_ms = t_ms;
                    snprintf(line, sizeof(g_cur_line),
                             "# proc filter=%s pitch_f=%s roll_f=%s | filt_cyc max=%lu cursor_cyc max=%lu | mouse b=%u dx=%d dy=%d w=%d | out=%lu out_drop=%lu | i2c_err=%lu retry_ok=%lu held=%lu restarts=%lu\r\n",
                             tremor_method_name(g_tremor.method), f2s(b2[0], 16, g_pitch_filt_deg),
                             f2s(b2[1], 16, g_roll_filt_deg), (unsigned long) g_filt_cyc_max,
                             (unsigned long) g_cursor_cyc_max, (unsigned) g_mouse.buttons, (int) g_mouse.dx,
                             (int) g_mouse.dy, (int) g_mouse.wheel, (unsigned long) g_out_sent,
                             (unsigned long) g_out_dropped, (unsigned long) g_i2c_errors,
                             (unsigned long) g_i2c_retry_ok, (unsigned long) g_i2c_held,
                             (unsigned long) g_sensor_restarts);
                    rtt_write(line);
                    if (TREMOR_WFLC == g_tremor.method)
                    {
                        /* WFLC state: tracked tremor frequency and whether the canceller is on (pitch, roll) */
                        snprintf(line, sizeof(g_cur_line), "# wflc f_hz=%s,%s on=%u,%u\r\n",
                                 f2s(b2[0], 16, tr_wflc_freq_hz(&g_tremor.wflc[0])),
                                 f2s(b2[1], 16, tr_wflc_freq_hz(&g_tremor.wflc[1])),
                                 (unsigned) g_tremor.wflc[0].active, (unsigned) g_tremor.wflc[1].active);
                        rtt_write(line);
                    }
#if APP_USE_BLE
                    snprintf(line, sizeof(g_cur_line),
                             "# link intv=%u (x1.25 ms) raw=%s mpkts=%s mouse=%s sent=%lu merged=%lu latched=%lu age_max=%lu ms pings=%lu | stuck=%lu slow=%lu rx_nobuf=%lu pend_drop=%lu\r\n",
                             (unsigned) g_ble_conn_intv, g_ble_raw_on ? "on" : "off", g_ble_mouse_pkts_on ? "on" : "off",
                             g_mouse_link_on ? "on" : "off", (unsigned long) g_mouse_link_sent,
                             (unsigned long) g_mouse_link_merged, (unsigned long) g_mouse_link_latched,
                             (unsigned long) g_mouse_link_age_max, (unsigned long) g_ble_pings,
                             (unsigned long) g_ble_inflight_resets, (unsigned long) g_ble_restarts,
                             (unsigned long) g_ble_gtl_rx_nobuf, (unsigned long) g_ble_gtl_pend_drops);
                    rtt_write(line);
#endif
                }
            }
            else
            {
                /* Nothing to do this tick. */
            }

            break;
        }

        case ST_COUNTDOWN:
        {
            if (BTN_SHORT == btn)
            {
                log_print("# Cancelled.\r\n");
                g_state = ST_READY;
                print_ready();
            }
            else if ((t_ms - state_ms) >= COUNTDOWN_MS)
            {
                seg_samples = 0U;
                seg_drop0   = g_rtt_dropped;
                seg_over0   = g_overruns;
                /* The gyro bias is repeated here so each segment can be converted even if the log
                 * was started after the "# CAL" line. */
                static char fields[120];
                seg_fields(g_seg_idx, fields, sizeof(fields));
                snprintf(line, sizeof(g_cur_line),
                         "# SEG START idx=%lu label=%s rep=%lu dur_s=%lu t_ms=%lu gyro_bias_raw=%d,%d,%d %s\r\n",
                         (unsigned long) g_seg_idx, seg_label(g_seg_idx), (unsigned long) seg_rep(g_seg_idx),
                         (unsigned long) SEG_SECONDS, (unsigned long) t_ms, g_bias[0], g_bias[1], g_bias[2], fields);
                log_print(line);
                g_state = ST_REC;
                ml_score_reset();      /* each recording segment gets its own rehab index */
            }
            else
            {
                /* Counting down. */
            }

            break;
        }

        case ST_REC:
        {
            /* Data line for this sample. */
            snprintf(line, sizeof(g_cur_line), "D,%lu,%lu,%d,%d,%d,%d,%d,%d,%ld,%ld,%lu", (unsigned long) g_seq,
                     (unsigned long) t_ms, raw.ax, raw.ay, raw.az, raw.gx, raw.gy, raw.gz,
                     (long) to_centi(g_filter.pitch_deg), (long) to_centi(g_filter.roll_deg),
                     (unsigned long) g_seg_idx);
            add_checksum(line, sizeof(g_cur_line));
            rtt_write(line);
            seg_samples++;

            if (BTN_SHORT == btn)
            {
                snprintf(line, sizeof(g_cur_line), "# SEG ABORT idx=%lu label=%s rep=%lu reason=button\r\n",
                         (unsigned long) g_seg_idx, seg_label(g_seg_idx), (unsigned long) seg_rep(g_seg_idx));
                log_print(line);
                g_state = ST_READY;
                print_ready();
            }
            else if (seg_samples >= (SEG_SECONDS * IMU_SAMPLE_HZ))
            {
                snprintf(line, sizeof(g_cur_line),
                         "# SEG END idx=%lu label=%s rep=%lu samples=%lu rtt_dropped=%lu overruns=%lu\r\n",
                         (unsigned long) g_seg_idx, seg_label(g_seg_idx), (unsigned long) seg_rep(g_seg_idx),
                         (unsigned long) seg_samples, (unsigned long) (g_rtt_dropped - seg_drop0),
                         (unsigned long) (g_overruns - seg_over0));
                log_print(line);
                g_seg_idx++;
                if (g_seg_idx >= SEG_TOTAL)
                {
                    log_print("# ALL DONE: all 18 segments of this person recorded. Stop the logger now. Type p<n>+Enter for the next person (S1 alone starts this person over).\r\n");
                    g_seg_idx = 0U;
                }

                g_state = ST_READY;
                print_ready();
            }
            else
            {
                /* Recording. */
            }

            break;
        }

        default:
        {
            break;
        }
    }

    g_seq++;
}

/* Battery %: once a second, from the main loop (Bluetooth may only be used there). The 100 Hz tick keeps
 * g_analog.batt_mv up to date; battery.c averages a minute of these and only ever lowers the %. */
#define BATTERY_PERIOD_MS        (1000U)

volatile uint8_t g_batt_pct = 0U;      /* watch variable: the % shown (0 until the first reading) */

static void battery_tick (void)
{
    static uint32_t last_ms = 0U;
    static bool     seen    = false;   /* a believable reading came at least once since power-on */

    uint32_t now = board_millis();
    if ((now - last_ms) < BATTERY_PERIOD_MS)
    {
        return;
    }

    last_ms = now;

    uint16_t mv = g_analog.batt_mv;    /* one 16-bit read: never torn by the tick */
    if (0U != mv)
    {
        seen = true;
    }

    uint8_t pct = battery_update(mv);
    g_batt_pct = pct;

#if APP_USE_BLE
    if (seen)
    {
        /* Notifies only when the % changed; if the link is busy it's simply tried again next second. */
        ble_app_set_battery(pct);
    }
#endif
}

/* The 100 Hz tick: SysTick (board_time.c) pends PendSV every 10 ms once board_tick_enable() was called.
 * Overruns and loop time only count passes where the sensor was already running before and after.
 * Passes that (re)start the sensor include its 10 ms wake-up delay and I2C timeouts, which are expected. */
void PendSV_Handler(void);
void PendSV_Handler (void)
{
    static bool measure_prev = false;

    uint32_t t_ms    = 0U;
    uint32_t pending = board_take_ticks(&t_ms);
    if (0U == pending)
    {
        return;
    }

    if ((pending > 1U) && measure_prev)
    {
        g_overruns += pending - 1U;     /* the previous pass took longer than 10 ms */
    }

    if (pending > 1U)
    {
        g_seq += pending - 1U;          /* missed samples show up as a gap in seq */
    }

    app_state_t before = g_state;
    uint32_t    c0     = DWT->CYCCNT;
    app_tick(t_ms);
    uint32_t us = (DWT->CYCCNT - c0) / g_cycles_per_us;

    measure_prev = (ST_NO_SENSOR != before) && (ST_NO_SENSOR != g_state);
    if (measure_prev && (us > g_loop_max_us))
    {
        g_loop_max_us = us;
    }

    if (measure_prev && (us > g_loop_win_us))
    {
        g_loop_win_us = us;
    }

    leds_update(g_state, t_ms);
    if (g_pinch_led_ticks > 0U)
    {
        /* A pinch / FSR click (Dec 18): both LEDs on for 0.3 s, so a press can be seen on battery without RTT. */
        g_pinch_led_ticks--;
        leds(true, true);
    }
}

#if (1 == BSP_MULTICORE_PROJECT) && BSP_TZ_SECURE_BUILD
bsp_ipc_semaphore_handle_t g_core_start_semaphore =
{
    .semaphore_num = 0
};
#endif

/*******************************************************************************************************************//**
 * main() is generated by the RA Configuration editor and is used to generate threads if an RTOS is used.  This function
 * is called by main() when no RTOS is used.
 **********************************************************************************************************************/
/* ---------------------------------------------------------------- memory high-water marks (key x, Dec 17)
 * Stack: at power-up the unused part of the main stack (below the current stack pointer) is filled with 0xA5;
 * the peak is how much of it has ever been overwritten (main loop + every interrupt, they share this stack).
 * Heap: the FSP sbrk() only ever grows, so sbrk(0) - g_heap is the most the heap has ever been asked for.
 * Bluetooth (GTL) message pool: counters in src/ble/fsp/r_ble_gtl.c. RAM cost: 8 bytes. */
#define MEM_FILL_BYTE   (0xA5U)
#define MEM_FILL_MARGIN (64U)                   /* leave the frame of hal_entry itself alone */
extern uint8_t           g_main_stack[];
extern uint8_t           g_heap[];
extern void            * sbrk(ptrdiff_t incr);
extern volatile uint32_t g_gtl_pool_used_max;
extern volatile uint32_t g_gtl_msg_len_max;

static void mem_fill_stack (void)
{
    uint32_t const sp  = __get_MSP();
    uint32_t const bot = (uint32_t) &g_main_stack[0];
    if ((sp > (bot + MEM_FILL_MARGIN)) && (sp <= (bot + BSP_CFG_STACK_MAIN_BYTES)))
    {
        memset(&g_main_stack[0], (int) MEM_FILL_BYTE, (size_t) (sp - bot - MEM_FILL_MARGIN));
    }
}

static void mem_print (void)
{
    uint32_t untouched = 0U;
    while ((untouched < BSP_CFG_STACK_MAIN_BYTES) && (MEM_FILL_BYTE == g_main_stack[untouched]))
    {
        untouched++;
    }

    uint32_t const heap = (uint32_t) ((uint8_t *) sbrk(0) - &g_heap[0]);
    snprintf(g_cur_line, sizeof(g_cur_line),
             "# MEM peak use: stack %lu of %u B | heap %lu of %u B | Bluetooth message pool %lu of 4 buffers, "
             "longest message %lu of 528 B\r\n",
             (unsigned long) (BSP_CFG_STACK_MAIN_BYTES - untouched), (unsigned) BSP_CFG_STACK_MAIN_BYTES,
             (unsigned long) heap, (unsigned) BSP_CFG_HEAP_BYTES, (unsigned long) g_gtl_pool_used_max,
             (unsigned long) g_gtl_msg_len_max);
    rtt_write(g_cur_line);
}

void hal_entry(void)
{
    mem_fill_stack();                    /* first: before anything has used the deep part of the stack */

    /* Build marker: both LEDs flash 3 times quickly at power-up. If you don't see this, the board
     * is still running an older build. */
    for (uint32_t i = 0U; i < 3U; i++)
    {
        leds(true, true);
        R_BSP_SoftwareDelay(100, BSP_DELAY_UNITS_MILLISECONDS);
        leds(false, false);
        R_BSP_SoftwareDelay(100, BSP_DELAY_UNITS_MILLISECONDS);
    }

    SEGGER_RTT_Init();
    rtt_pkt_init();
#if !APP_USE_BLE
    g_uart_open_err = R_SCI_UART_Open(&g_uart0_ctrl, &g_uart0_cfg);
#endif

    log_print("# Hello from TremorFree on BGK-RA6E2 fw dec11-ble (dec15-rehab-v1 + Bluetooth mouse + low-latency reports + two-way control), built " __DATE__ " " __TIME__ "\r\n");
#if !APP_USE_BLE
    if (FSP_SUCCESS != g_uart_open_err)
    {
        rtt_write("# SCI9 UART open failed\r\n");
    }
#endif

    button_init();
    analog_init();
    tremor_init(&g_tremor, TREMOR_DEFAULT_METHOD);
    cursor_init();

    /* Cycle counter for measuring how long each 100 Hz pass takes. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT       = 0U;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
    g_cycles_per_us = SystemCoreClock / 1000000U;

    /* 1 ms SysTick; every 10th tick is a 100 Hz sample. */
    board_time_init();

#if APP_USE_BLE
    /* Loads the DA14531 (1-2 s) before the sensor starts, so calibration is not interrupted. */
    (void) ble_app_start();
#endif

    session_log_init();
    {
        char line[96];
        snprintf(line, sizeof(line), "# session history: %u rounds stored, next round %u\r\n",
                 (unsigned) session_log_count(), (unsigned) session_log_next_round());
        rtt_write(line);
    }

    sensor_start();

    /* From here on the 100 Hz work runs in the PendSV interrupt (lowest priority, started by SysTick every
     * 10 ms), so it is never held up by the main loop waiting for Bluetooth. The UART, I2C and DA14531
     * interrupts (priority 12) still run during it. */
    board_tick_enable();

    while (1)
    {
        /* Busy loop (no __WFI sleep, so the J-Link keeps reliable RTT access): Bluetooth and the battery %. */
#if ANALOG_BATTERY_ENABLE
        battery_tick();
#endif
#if APP_USE_BLE
        ble_app_process();
        mouse_link_send();             /* mouse reports first: they are what the user feels */
        {
            /* Laptop connected (mouse reports start): recentre on the hand's pose now (Dec 17), not only at power-up. */
            static bool was_on = false;
            if (g_mouse_link_on && !was_on)
            {
                g_recenter_req = true;
                SEGGER_RTT_WriteString(0, "# CURSOR recentre on connect: hold the hand at rest for 0.3 s\r\n");
            }

            was_on = g_mouse_link_on;
        }
        session_service();             /* a round just ended: save it (a few ms of data flash, once per round) */
        finger_send();                 /* then flex + FSR for games, at the rate the PC asked for */
        ble_app_process_late();        /* ping answers (latency measurement) */
        if (!g_mouse_link_on || mouse_link_idle())
        {
            ml_send();                 /* rehab score, once a second */
            history_send();            /* saved rounds, after CMD_SESSION 00 */
            ble_send_queued();         /* raw samples only when no mouse report is waiting */
        }
#endif
    }

    /* Wake up 2nd core if this is first core and we are inside a multicore project. */
#if (0 == _RA_CORE) && (1 == BSP_MULTICORE_PROJECT) && !BSP_TZ_NONSECURE_BUILD

#if BSP_TZ_SECURE_BUILD
    /* Take semaphore so 2nd core can clear it */
    R_BSP_IpcSemaphoreTake(&g_core_start_semaphore);
#endif

    R_BSP_SecondaryCoreStart();

#if BSP_TZ_SECURE_BUILD
    /* Wait for 2nd core to start and clear semaphore */
    while(FSP_ERR_IN_USE == R_BSP_IpcSemaphoreTake(&g_core_start_semaphore))
    {
        ;
    }
#endif
#endif

#if (1 == _RA_CORE) && (1 == BSP_MULTICORE_PROJECT) && BSP_TZ_SECURE_BUILD
    /* Signal to 1st core that 2nd core has started */
    R_BSP_IpcSemaphoreGive(&g_core_start_semaphore);
#endif


#if BSP_TZ_SECURE_BUILD
    /* Enter non-secure code */
    R_BSP_NonSecureEnter();
#endif
}

#if BSP_TZ_SECURE_BUILD

FSP_CPP_HEADER
BSP_CMSE_NONSECURE_ENTRY void template_nonsecure_callable ();

/* Trustzone Secure Projects require at least one nonsecure callable function in order to build (Remove this if it is not required to build). */
BSP_CMSE_NONSECURE_ENTRY void template_nonsecure_callable ()
{

}
FSP_CPP_FOOTER

#endif
