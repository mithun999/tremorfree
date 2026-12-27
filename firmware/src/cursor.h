/* Cursor mapping interface: filtered glove sample in, mouse report out. Runs on the board every 10 ms.
 *
 * THE TEAMMATE'S FILE GOES HERE: write src/cursor.c that defines cursor_init(), cursor_reset() and
 * cursor_update() exactly as declared below (tunables at the top of that file). src/cursor_stub.c has
 * weak placeholder versions; a cursor.c with the same three functions replaces them automatically
 * (no other file changes; in VS Code run "CMake: Delete Cache and Reconfigure" once so the new file is built).
 *
 * Transport-agnostic: hal_entry.c calls cursor_update() and hands the report to whatever link is chosen
 * (today: RTT channel 2 "OUT" packet, tf_out_pkt in tf_packet.h; later BLE and/or USB HID).
 * The report layout is the standard HID boot-protocol mouse, so it can go to a HID link unchanged.
 * Pure C with no hardware access, so it can be tested on a PC (tests/test_cursor.c).
 */
#ifndef CURSOR_H_
#define CURSOR_H_

#include <stdbool.h>
#include <stdint.h>

#define CURSOR_FLEX_INDEX    (0U)      /* scroll up */
#define CURSOR_FLEX_MIDDLE   (1U)      /* scroll down */
#define CURSOR_FLEX_RING     (2U)      /* back */
#define CURSOR_FLEX_LITTLE   (3U)      /* 4th finger: only used by pinch keys */
#define CURSOR_FLEX_4TH      (3U)      /* spare */
#define CURSOR_FSR_LEFT      (0U)      /* left click */
#define CURSOR_FSR_RIGHT     (1U)      /* right click */

/* One 100 Hz sample, after the gyro calibration, complementary filter and tremor filter. */
typedef struct st_cursor_in
{
    uint32_t t_ms;                     /* board time, ms (10 ms steps) */
    bool     imu_valid;                /* false: sensor missing or not calibrated; the angles are 0 */
    float    pitch_deg;                /* tremor-filtered pitch (+ = hand tilted up/back, rotation about Y) */
    float    roll_deg;                 /* tremor-filtered roll  (rotation about X) */
    float    pitch_raw_deg;            /* the same before the tremor filter (complementary filter only) */
    float    roll_raw_deg;
    float    yaw_rate_dps;             /* gyro Z with bias removed, deg/s (+ = counter-clockwise seen from above);
                                        * only used when left/right comes from yaw */
    bool     yaw_still;                /* hand at rest (imu_yaw_t.still): yaw inside the dead zone is re-centred */
    bool     analog_valid;             /* false: flex/FSR values not read this sample */
    uint16_t flex[4];                  /* raw ADC 0..4095: index, middle, ring, 4th (see analog.h for wiring) */
    uint16_t fsr[2];                   /* raw ADC 0..4095: left, right */
} cursor_in_t;

/* HID boot mouse report: buttons, X, Y, wheel. dx > 0 = right, dy > 0 = down, wheel > 0 = scroll up. */
#define MOUSE_BTN_LEFT       (0x01U)
#define MOUSE_BTN_RIGHT      (0x02U)
#define MOUSE_BTN_MIDDLE     (0x04U)
#define MOUSE_BTN_BACK       (0x08U)   /* HID button 4 = browser "back" */
#define MOUSE_BTN_FORWARD    (0x10U)   /* HID button 5 */

typedef struct st_mouse_report
{
    uint8_t buttons;                   /* MOUSE_BTN_* bits held down */
    int8_t  dx;
    int8_t  dy;
    int8_t  wheel;
} mouse_report_t;

/* Once at start-up. */
void cursor_init(void);

/* After a re-calibration or a sensor restart: forget held buttons, hysteresis state, sub-pixel remainders. */
void cursor_reset(void);

/* Every 100 Hz sample. Fills *p_out and returns true if the report should be sent (something moved,
 * a button/scroll changed); false = nothing new (send nothing, or an all-zero report, as the link prefers). */
bool cursor_update(cursor_in_t const * p_in, mouse_report_t * p_out);

/* Change the movement settings at run time (all four directions) (from the PC over Bluetooth, see ble_control.py). Out-of-range values
 * are ignored: dead zone 0..45 deg, full-speed tilt 1..90 deg beyond the dead zone, max speed 10..5000 counts/s.
 * Called from the main loop; takes effect at the next sample. */
void cursor_set_tuning(float dead_zone_deg, float full_tilt_deg, float max_speed);

/* Per-direction speed gain (cursor direction): left, right, up, down. 1.0 = symmetric (default). Values outside
 * 0.1..5 are ignored (pass -1 to keep one). For a wrist that tilts more easily one way, raise the harder side. */
#define CURSOR_DIR_LEFT      (0U)
#define CURSOR_DIR_RIGHT     (1U)
#define CURSOR_DIR_UP        (2U)
#define CURSOR_DIR_DOWN      (3U)
#define CURSOR_DIR_COUNT     (4U)

/* Dead zone and full-speed tilt (beyond the dead zone) for one direction, deg; out-of-range values (dead zone
 * 0..45, full 1..90) are ignored. cursor_set_tuning() sets all four. */
void cursor_set_zone(uint32_t dir, float dead_zone_deg, float full_tilt_deg);
void cursor_get_zones(float dz[CURSOR_DIR_COUNT], float full[CURSOR_DIR_COUNT]);

/* The dead zone is an ellipse over both tilts (half-axes = the per-direction zones), so diagonals move. */

/* Where left/right comes from: roll (rolling the wrist like a doorknob, default), yaw (turning the flat hand), or
 * blend (quick moves from yaw + steady offset from roll, see cursor.c). Other values are ignored. */
#define CURSOR_X_ROLL        (0U)
#define CURSOR_X_YAW         (1U)
#define CURSOR_X_BLEND       (2U)
void     cursor_set_x_source(uint32_t src);
uint32_t cursor_x_source(void);
bool     cursor_x_is_yaw(void);               /* true only in CURSOR_X_YAW */

/* Blend settings: fade_s = how fast a held yaw turn fades out (s, 0.5..10, or 0 = never: plain yaw + roll sum);
 * roll_share = a: left/right = a x roll + (1 - a) x yaw, 0..1 (default 0.85). Out-of-range values are ignored. */
void     cursor_set_blend(float fade_s, float roll_share);

/* Speed curve past the dead zone (both axes, every left/right source): how speed grows with tilt. m = tilt past the
 * dead zone / full-speed tilt; speed = max speed x linear m, m^1.5 (default), m^2, or mix 0.5 m + 0.5 m^2. */
#define CURSOR_CURVE_LINEAR  (0U)
#define CURSOR_CURVE_POW15   (1U)
#define CURSOR_CURVE_SQUARED (2U)
#define CURSOR_CURVE_MIXED   (3U)
void     cursor_set_curve(uint32_t curve);

/* Yaw recentre at rest: when on, yaw eases back to 0 (1 s) while the hand rests inside the left/right dead zone,
 * which removes the few degrees a turn and return leaves behind. Off by default (Dec 14). */
void     cursor_set_yaw_recentre(bool on);

/* Clutch: held = the cursor doesn't move; on release the current hand pose becomes the new rest (pitch, roll, yaw;
 * the next 0.3 s averaged). The trigger is up to the caller (today RTT key h / Control 12; a glove gesture later). */
void     cursor_set_clutch(bool held);
bool     cursor_clutch(void);

/* Rest follow (off by default): while the hand is still and inside the dead zone, the rest pose eases (3 s) to
 * the current pose, so a slowly changing rest is absorbed; a held tilt outside the dead zone never moves it. */
void     cursor_set_rest_follow(bool on);
bool     cursor_rest_follow(void);
bool     cursor_yaw_recentre(void);    /* others ignored */
uint32_t cursor_curve(void);
void     cursor_get_blend(float * p_fade_s, float * p_roll_share);

/* Clicks / scroll / back from the FSRs and flex sensors: ON at start-up since Dec 18 (CURSOR_ANALOG_ON; was off so unwired, floating ADC
 * pins can't click. Even when on, an input whose reading jumps around like an open pin is ignored.
 * cursor_analog_floating(): bit 0 FSR left, 1 FSR right, 2 flex index (scroll up), 3 flex middle (down), 4 ring (back),
 * 5 little finger. */
/* Safety stop: true after yaw sat at its +-90 deg limit for 1 s or the cursor ran at full speed for 10 s; movement
 * stays off until cursor_reset() (recentre). */
bool     cursor_safety_stopped(void);

/* Up/down direction: invert = true (default) moves the cursor up when the measured pitch goes negative (hand up on
 * the glove). Per-direction up/down zones and gains belong to the cursor direction, so they follow the swap. */
void     cursor_set_invert_y(bool invert);
bool     cursor_invert_y(void);
void     cursor_set_analog(bool on);
bool     cursor_analog_on(void);
uint32_t cursor_analog_floating(void);

/* Range calibration: for `seconds` the cursor stays still and records how far the hand tilts each way from
 * neutral; then each direction's dead zone and full-speed tilt are set from it. cursor_range_state() returns
 * 1 while running, 2 once just after it finished (with the ranges in deg), else 0. */
void cursor_range_start(uint32_t seconds);

/* Flex calibration (Dec 16): 3 s fingers straight, then 3 s bent (a loose fist, FSRs not pressed); the cursor stays
 * still and nothing clicks or scrolls meanwhile. Then each finger (index, middle, ring) gets its own thresholds:
 * bent above 60 % of the way from its straight to its bent reading, straight again below 40 %. Works whichever way
 * the reading moves on bending. Flex readings pass a median of 5 (drops to 0 for a sample or two are removed). A
 * finger whose readings barely change (< 25 counts) or keep falling back to straight / 0 while bent is left off. Only in RAM: a reset goes back to the defaults (bent > 2500, straight < 2200).
 * cursor_flex_cal_state(): 1 while running (phase 1 straight / 2 bent, ms left in that phase), 2 once just after it
 * finished, else 0. */
#define CURSOR_FLEX_USED     (4U)      /* index, middle, ring, little (the 4th is only used by pinch keys) */
typedef struct st_cursor_flex
{
    uint16_t straight;                 /* calibrated straight reading (0 until calibrated) */
    uint16_t bent;                     /* calibrated bent reading */
    uint16_t on_above;                 /* bent above this ... (in "bend" sense: 4095 - raw when invert) */
    uint16_t off_below;                /* ... straight below this */
    uint8_t  ok_pct;                   /* % of bent-window readings that were really bent (not back at straight / 0) */
    bool     invert;                   /* reading goes down on bending */
    bool     enabled;                  /* false: calibration found no usable swing; never scrolls / clicks */
    bool     calibrated;               /* false: still the defaults */
} cursor_flex_t;
void cursor_flex_cal_start(void);
int  cursor_flex_cal_state(uint32_t * p_phase, uint32_t * p_left_ms);
bool cursor_flex_get(uint32_t finger, cursor_flex_t * p_out);
int  cursor_range_state(float range[CURSOR_DIR_COUNT]);

/* Press mode (test branch pinch-key-presses, Dec 16).
 *   CURSOR_PRESS_TWO_FSR  the old way: FSR left (A4) = left click, FSR right (A5) = right click.
 *   CURSOR_PRESS_PINCH    one FSR on the THUMB (wired to the FSR-left input, A4). Pressing the thumb against a
 *                         finger = a pinch. The finger is picked by MOVEMENT (Dec 17): each finger keeps a rest
 *                         level that follows it while it is quiet and the thumb is off the FSR; at the thumb press the
 *                         finger that rose most above its rest level (as a share of its calibrated swing, and above
 *                         6 x its rest jitter / 15 % of the swing) wins:
 *                           index  -> left click     middle -> right click
 *                           ring   -> middle click   little -> double click (left, down-up-down-up)
 *                           no finger rose enough -> left click
 *                         Left / right / middle are held while the thumb stays pressed (drag works). Flex alone (thumb
 *                         not touching the FSR at all) still scrolls / goes back once the finger has stayed risen
 *                         CURSOR_PINCH_FLEX_HOLD_MS (0.6 s); a finger that rose while the thumb touched does nothing
 *                         until it is back near rest.
 * cursor_pinch_last(): count of pinches so far, and the finger of the last one (CURSOR_FLEX_*, CURSOR_PINCH_NO_FINGER)
 * and its rise as a share of its swing, so the board can print each pinch on RTT. */
#define CURSOR_PRESS_TWO_FSR   (0U)
#define CURSOR_PRESS_PINCH     (1U)
#define CURSOR_PINCH_NO_FINGER (4U)
#define CURSOR_PINCH_DOUBLE    (0x80U)   /* pinch key value meaning "double click" */
/* Flex Kalman filter after the median of 5 (Dec 17, on at start-up): smooths what clicks, scroll, pinch and the
 * flex calibration see; ~20 ms extra delay on a bend. Key K / Control 18 / ble_control.py flex-kalman on|off. */
void     cursor_set_flex_kalman(bool on);
bool     cursor_flex_kalman(void);
void     cursor_set_press_mode(uint32_t mode);   /* others ignored */
uint32_t cursor_press_mode(void);
uint8_t  cursor_pinch_key(uint32_t finger);     /* MOUSE_BTN_* or CURSOR_PINCH_DOUBLE */
uint32_t cursor_pinch_last(uint32_t * p_finger, float * p_share);
void     cursor_pinch_rises(float out[CURSOR_FLEX_USED]);   /* each finger's rise / swing at the last pinch */
/* Pinch mode: bit f set while finger f has risen past its gate (off again below half of it); now[] / gate[] are
 * each finger's rise and gate as a share of its swing. For the board's "# SWING" event lines. */
uint32_t cursor_swing(float now[CURSOR_FLEX_USED], float gate[CURSOR_FLEX_USED]);
void cursor_set_gains(float left, float right, float up, float down);
void cursor_get_gains(float out[CURSOR_DIR_COUNT]);

/* The neutral (rest) hand angle the cursor measures tilt from. Set by averaging the first 0.3 s after start-up,
 * calibration or cursor_reset() (recentre). Returns false while it is still being taken. */
bool cursor_get_neutral(float * p_pitch_deg, float * p_roll_deg);

/* Hand yaw from the rest pose in degrees, turning right +: drift-corrected turn rate added up and low-passed.
 * Kept up to date in every left/right mode. */
float cursor_get_yaw(void);

/* The left/right input the cursor used last sample, deg from neutral, right +: roll, yaw or the blend (whichever
 * mode is on), before the dead zone. Shown as side= on the RTT "# live" line and plotted by imu_live.py. */
float cursor_get_side(void);

#endif /* CURSOR_H_ */
