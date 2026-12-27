/* TremorFree binary sample packet. One packet per 100 Hz sample, 42 bytes, little-endian.
 * Pure C with no hardware access, so it builds on a PC too (see tests/test_tf_packet.c).
 * The same bytes go over J-Link RTT channel 1 and, one packet per notification, over BLE
 * (IMU Data characteristic, needs ATT MTU >= 45). The receiver finds packets by the sync bytes and the CRC.
 *
 *  off size field
 *   0   2   sync      0xA5 0x5A
 *   2   1   type      0x02 = IMU + analog sample (TF_PKT_TYPE_SAMPLE). Type 0x01 was the 28-byte
 *                     IMU-only packet of fw dec9-v1/v2; it is no longer sent.
 *   3   1   flags     bit0 calibrated (pitch/roll valid), bit1 recording a segment, bit2 countdown,
 *                     bit3 analog valid (flex/FSR/battery were read by the ADC this sample),
 *                     bit4 no IMU (MPU-6050 missing: ax..roll are 0, analog values still valid)
 *   4   2   seq       uint16, +1 per 100 Hz sample, wraps; a gap means lost packets
 *   6   4   t_ms      uint32, board time in ms
 *  10  12   ax ay az gx gy gz   int16 raw counts (8192 LSB/g, or 4096 if flag ACCEL_8G; 65.5 LSB/dps, gyro bias NOT removed)
 *  22   2   pitch     int16, 0.01 deg
 *  24   2   roll      int16, 0.01 deg
 *  26   8   flex[4]   uint16 raw ADC counts 0..4095: index, middle, ring, 4th finger (A0..A3)
 *  34   4   fsr[2]    uint16 raw ADC counts 0..4095: left, right (A4, A5)
 *  38   2   batt_mv   uint16 battery voltage in mV (Arduino A5 = P013 since Dec 17, 10k/10k divider), 0 = not measured
 *  40   2   crc       CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over bytes 0..39
 */
#ifndef TF_PACKET_H_
#define TF_PACKET_H_

#include <stddef.h>
#include <stdint.h>

#define TF_PKT_SYNC0           (0xA5U)
#define TF_PKT_SYNC1           (0x5AU)
#define TF_PKT_TYPE_SAMPLE     (0x02U)
#define TF_PKT_LEN             (42U)
#define TF_PKT_FLEX_COUNT      (4U)
#define TF_PKT_FSR_COUNT       (2U)

#define TF_PKT_FLAG_CALIBRATED (0x01U)
#define TF_PKT_FLAG_RECORDING  (0x02U)
#define TF_PKT_FLAG_COUNTDOWN  (0x04U)
#define TF_PKT_FLAG_ANALOG     (0x08U)
#define TF_PKT_FLAG_NO_IMU     (0x10U)
#define TF_PKT_FLAG_ACCEL_8G   (0x20U)   /* accel counts are 4096 LSB/g (+-8 g), else 8192 LSB/g */

typedef struct st_tf_imu_pkt
{
    uint8_t  flags;
    uint16_t seq;
    uint32_t t_ms;
    int16_t  raw[6];                  /* ax, ay, az, gx, gy, gz */
    int16_t  pitch_cdeg;
    int16_t  roll_cdeg;
    uint16_t flex[TF_PKT_FLEX_COUNT];  /* index, middle, ring, 4th; 0..4095 */
    uint16_t fsr[TF_PKT_FSR_COUNT];    /* left, right; 0..4095 */
    uint16_t batt_mv;                  /* 0 = not measured */
} tf_imu_pkt_t;

uint16_t tf_crc16(uint8_t const * p_data, size_t len);

/* Serialise into out[TF_PKT_LEN]. Returns TF_PKT_LEN. */
size_t tf_pkt_pack(tf_imu_pkt_t const * p_pkt, uint8_t out[TF_PKT_LEN]);

/* Parse one packet; returns 0 if sync, type and CRC are good, -1 otherwise. */
int tf_pkt_unpack(uint8_t const in[TF_PKT_LEN], tf_imu_pkt_t * p_pkt);

/* Float degrees to saturated 0.01 deg. */
int16_t tf_cdeg(float deg);

/* ---------------------------------------------------------------- processed-output packet
 * One per 100 Hz sample on RTT channel 2 "OUT" (fw dec13-v1 and newer): what the tremor filter and the cursor
 * mapping made of the sample with the same seq on channel 1. Read by tools/imu_live.py --out-csv and checked
 * against Python by tools/check_tremor_board.py. 38 bytes, little-endian, same sync and CRC as above:
 *
 *  off size field
 *   0   2   sync        0xA5 0x5A
 *   2   1   type        0x03 (TF_OUT_TYPE)
 *   3   1   flags       bit0 filter restarted at this sample (method change / calibration / sensor restart),
 *                       bit1 IMU valid (calibrated), bit2 cursor_update() asked to send this report,
 *                       bit3 analog valid
 *   4   1   method      0 none, 1 moving average, 2 Butterworth, 3 Kalman, 4 WFLC (tremor_method_t)
 *   5   1   inject      tremor test signal frequency in 0.1 Hz (60 = 6.0 Hz), 0 = off (keys j / J / n, see
 *                       hal_entry.c). When on, pitch_in / roll_in already include the test sine.
 *   6   2   seq         uint16, same seq as the channel-1 sample
 *   8   4   t_ms        uint32
 *  12   4   pitch_in    float32 deg, complementary filter (tremor filter input)
 *  16   4   roll_in     float32 deg
 *  20   4   pitch_out   float32 deg, tremor filter output
 *  24   4   roll_out    float32 deg
 *  28   4   mouse       buttons u8, dx i8, dy i8, wheel i8 (mouse_report_t, HID boot mouse order)
 *  32   2   filt_cyc    uint16 CPU cycles of tremor_step() for pitch + roll (DWT, 200 MHz: 200 = 1 us)
 *  34   2   cursor_cyc  uint16 CPU cycles of cursor_update()
 *  36   2   crc         CRC-16/CCITT-FALSE over bytes 0..35
 */
#define TF_OUT_TYPE            (0x03U)
#define TF_OUT_LEN             (38U)
#define TF_OUT_FLAG_RESTART    (0x01U)
#define TF_OUT_FLAG_IMU        (0x02U)
#define TF_OUT_FLAG_SEND       (0x04U)
#define TF_OUT_FLAG_ANALOG     (0x08U)
#define TF_OUT_FLAG_STILL      (0x10U)   /* hand at rest (the yaw ZUPT "still", as still= on the # live line) */
#define TF_OUT_FLAG_CLUTCH     (0x20U)   /* clutch held: the cursor doesn't move */
#define TF_OUT_FLAG_STOPPED    (0x40U)   /* mouse stopped (double press S1) or safety stop */

typedef struct st_tf_out_pkt
{
    uint8_t  flags;
    uint8_t  method;
    uint8_t  inject;                   /* test sine frequency, 0.1 Hz units, 0 = off */
    uint16_t seq;
    uint32_t t_ms;
    float    in[2];                    /* pitch, roll before the tremor filter */
    float    out[2];                   /* pitch, roll after it */
    uint8_t  buttons;
    int8_t   dx;
    int8_t   dy;
    int8_t   wheel;
    uint16_t filt_cyc;
    uint16_t cursor_cyc;
} tf_out_pkt_t;

/* Serialise into out[TF_OUT_LEN]. Returns TF_OUT_LEN. */
size_t tf_out_pack(tf_out_pkt_t const * p_pkt, uint8_t out[TF_OUT_LEN]);

/* Parse one output packet; returns 0 if sync, type and CRC are good, -1 otherwise. */
int tf_out_unpack(uint8_t const in[TF_OUT_LEN], tf_out_pkt_t * p_pkt);

/* ---------------------------------------------------------------- Bluetooth mouse / latency packets
 * Sent on the IMU Data characteristic ONLY after the receiver asked for them over the Control characteristic
 * (BLE_CTRL_CMD_SET in ble_app.h), so older tools that expect only 42-byte samples never see them. One packet per
 * notification, 20 bytes each, so they fit even the default 20-byte notifications. Same sync and CRC as above.
 *
 * Mouse packet, type 0x04 (TF_MOUSE_TYPE): one per mouse report the board sends (tools/glove_mouse.py --ble).
 *  off size field
 *   0   2   sync        0xA5 0x5A
 *   2   1   type        0x04
 *   3   1   flags       bit0 the same report also went to the PC as a Bluetooth mouse (HID) report,
 *                       bit1 the raw sample stream is on, bit2 a short button press was held for this report
 *   4   2   seq         uint16, +1 per mouse packet; a gap means lost packets
 *   6   4   t_ms        uint32, board time of the 100 Hz sample of the OLDEST movement in this report (the latency
 *                       start point: sample -> report -> PC)
 *  10   1   span_ms     newest minus oldest sample time in this report (0 = one sample; more = Bluetooth was busy)
 *  11   1   board_ms    board time when the report was handed to the DA14531 minus t_ms (saturates at 255)
 *  12   4   mouse       buttons u8, dx i8, dy i8, wheel i8 (as sent)
 *  16   2   conn_intv   uint16, connection interval in 1.25 ms units (6 = 7.5 ms), 0 = unknown
 *  18   2   crc         CRC-16/CCITT-FALSE over bytes 0..17
 *
 * Pong packet, type 0x05 (TF_PONG_TYPE): the answer to one ping written to the Control characteristic. With the
 * PC's send / receive times it gives the round trip and the board-PC clock offset (NTP style).
 *   0   2   sync
 *   2   1   type        0x05
 *   3   1   flags       bit0 Bluetooth mouse (HID) reports on, bit1 raw stream on, bit3 mouse packets on
 *   4   2   ping_id     uint16, copied from the ping
 *   6   4   t_rx_ms     uint32, board time when the ping arrived
 *  10   2   hold_ms     uint16, ping arrival -> pong handed to the DA14531, ms
 *  12   2   conn_intv   uint16, 1.25 ms units
 *  14   2   mtu         uint16, ATT MTU
 *  16   2   mouse_sent  uint16, mouse reports sent so far (low 16 bits)
 *  18   2   crc
 */
#define TF_MOUSE_TYPE          (0x04U)
#define TF_PONG_TYPE           (0x05U)
#define TF_ML_TYPE             (0x06U)
#define TF_FINGER_TYPE         (0x07U)
#define TF_HIST_TYPE           (0x08U)
#define TF_HIST_LEN            (70U)
#define TF_SMALL_LEN           (20U)
#define TF_MOUSE_FLAG_HID      (0x01U)
#define TF_MOUSE_FLAG_RAW      (0x02U)
#define TF_MOUSE_FLAG_LATCHED  (0x04U)
#define TF_PONG_FLAG_HID       (0x01U)
#define TF_PONG_FLAG_RAW       (0x02U)
#define TF_PONG_FLAG_ECHO      (0x08U)

typedef struct st_tf_mouse_pkt
{
    uint8_t  flags;
    uint16_t seq;
    uint32_t t_ms;
    uint8_t  span_ms;
    uint8_t  board_ms;
    uint8_t  buttons;
    int8_t   dx;
    int8_t   dy;
    int8_t   wheel;
    uint16_t conn_intv;
} tf_mouse_pkt_t;

typedef struct st_tf_pong_pkt
{
    uint8_t  flags;
    uint16_t ping_id;
    uint32_t t_rx_ms;
    uint16_t hold_ms;
    uint16_t conn_intv;
    uint16_t mtu;
    uint16_t mouse_sent;
} tf_pong_pkt_t;

/* Rehab score packet, type 0x06 (TF_ML_TYPE): sent once per scored 2 s window (src/ml_score.c), when the link
 * has room. The session restarts at each gyro calibration and at the start of each recording segment.
 *   0   2   sync
 *   2   1   type        0x06
 *   3   1   flags       0 (reserved)
 *   4   2   windows     uint16, windows scored this session
 *   6   4   t_ms        uint32, board time at the window's last sample
 *  10   2   p_milli     uint16, this window's P(healthy) x 1000
 *  12   1   index       uint8, session index 0-100 (100 x mean P(healthy))
 *  13   1   reserved
 *  14   2   step_us_max uint16, longest ml_score_step() so far, us
 *  16   2   reserved
 *  18   2   crc
 */
typedef struct st_tf_ml_pkt
{
    uint16_t windows;
    uint32_t t_ms;
    uint16_t p_milli;
    uint8_t  index;
    uint16_t step_us_max;
} tf_ml_pkt_t;

size_t tf_ml_pack(tf_ml_pkt_t const * p_pkt, uint8_t out[TF_SMALL_LEN]);

/* Finger packet, type 0x07 (TF_FINGER_TYPE): flex + FSR at a fixed rate (Control CMD_SET byte 3 = rate in Hz,
 * 0 = off, the default) with priority over the raw stream while the glove is a mouse: it may wait behind mouse
 * reports but always gets a turn (see ble_app_send_finger). Only the newest unsent one is kept.
 *   0   2   sync
 *   2   1   type        0x07
 *   3   1   flags       tf_packet flags of the sample (TF_PKT_FLAG_*)
 *   4   2   seq         uint16, finger packet counter (consecutive: gaps = lost finger packets)
 *   6   3   t_ms        uint24, board time of the sample (low 24 bits, wraps after 4.66 h)
 *   9   9   values      flex 1..4, FSR left, right: six 12-bit ADC values, two per 3 bytes:
 *                       b0 = a & 0xFF, b1 = (a >> 8) | ((b & 0x0F) << 4), b2 = b >> 4
 *  18   2   crc
 */
typedef struct st_tf_finger_pkt
{
    uint8_t  flags;
    uint16_t seq;
    uint32_t t_ms;
    uint16_t flex[4];
    uint16_t fsr[2];
} tf_finger_pkt_t;

size_t tf_finger_pack(tf_finger_pkt_t const * p_pkt, uint8_t out[TF_SMALL_LEN]);

/* History packet, type 0x08 (TF_HIST_TYPE), 70 bytes: one saved round of the session history (src/session_log.h)
 * after Control CMD_SESSION 00. Needs an MTU of at least 73 (the PC tools ask for 247).
 *   0 2 sync   2 1 type 0x08   3 1 left = records still to come after this one   4 64 record   68 2 crc */
size_t tf_hist_pack(uint8_t const rec[64], uint8_t left, uint8_t out[TF_HIST_LEN]);

/* Serialise into out[TF_SMALL_LEN]. Return TF_SMALL_LEN. */
size_t tf_mouse_pack(tf_mouse_pkt_t const * p_pkt, uint8_t out[TF_SMALL_LEN]);
size_t tf_pong_pack(tf_pong_pkt_t const * p_pkt, uint8_t out[TF_SMALL_LEN]);

#endif /* TF_PACKET_H_ */
