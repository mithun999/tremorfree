/* Cursor mapping: tremor-filtered hand angles + flex / FSR readings in, mouse report out (interface: cursor.h).
 * Replaces the weak placeholder in cursor_stub.c. Pure C, no hardware access: PC tests in tests/test_cursor.c.
 *
 *   Movement  tilt away from the neutral pose (the hand angle at start-up / after cursor_reset()) beyond a dead
 *             zone gives a cursor speed; bigger tilt = faster (curve below), capped. Roll = left/right, pitch =
 *             up/down (tilt up = cursor up). Fractions of a count carry over to the next sample.
 *   Clicks    FSR left / right = left / right button, held while pressed (press + move = drag).
 *   Flex      index = scroll up, middle = scroll down (one step when the finger bends, then one every
 *             CURSOR_SCROLL_REPEAT_MS while it stays bent), ring = back (HID button 4, held while bent).
 *   Pinch keys (test, cursor_set_press_mode): thumb FSR + which flex finger is bent = 4 keys; see cursor.h.
 *   Each FSR / flex has two thresholds (hysteresis) and must stay past them for CURSOR_DEBOUNCE_MS before it
 *   counts, so noise around one threshold can't make it chatter.
 *   Flex calibration (cursor_flex_cal_start, Dec 16): cheap flex sensors differ a lot (250 k to 1 M straight), so
 *   each finger's straight and bent readings are recorded and its thresholds set between them.
 */
#include <math.h>
#include <string.h>
#include "cursor.h"

/* ---- Tunables ------------------------------------------------------------------------------------------------- */

#define CURSOR_SAMPLE_MS          (10U)       /* time between cursor_update() calls (100 Hz) */

/* Movement */
/* Dead zone and full-speed tilt per cursor direction (left, right, up, down). Glove testing Dec 11: at least 10
 * deg needed, 15-20 preferred; tilting up is harder, so up gets a smaller zone. A range calibration
 * (cursor_range_start) replaces these with values from the person's own range of movement. */
#define CURSOR_DEAD_ZONE_DEG      (15.0F)     /* tilts smaller than this don't move the cursor */
#define CURSOR_DEAD_ZONE_UP_DEG   (12.0F)
#define CURSOR_FULL_TILT_DEG      (25.0F)     /* tilt beyond the dead zone that gives full speed */

/* Left/right from roll (default since Dec 16, team decision: rolling the wrist like a doorknob; roll goes through
 * the tremor filter with pitch) or from yaw (turning the flat hand; only a 3 Hz low-pass, no tremor filter). Yaw
 * comes from the gyro alone (no magnetometer); the drift is corrected upstream (imu_yaw_rate in imu.c: tilt
 * compensation + still-hand bias update), so a held turn stays put here. Recentre if the cursor starts creeping. */
#define CURSOR_X_DEFAULT          (0)         /* 0 roll (default since Dec 16), 1 yaw (Dec 11-16), 2 blend (below);
                                               * changeable: cursor_set_x_source() */
/* Blend (mode 2, Dec 14): left/right = a x roll + (1 - a) x quick part of the yaw, a = CURSOR_BLEND_A (0.85: mostly
 * roll, which is gravity-referenced and never creeps; the person found it steadier than yaw on the glove). The gyro
 * (yaw) adds a little fast response. A held turn fades out of the yaw part over CURSOR_BLEND_FADE_S, so yaw creep
 * can't pile up. Roll is used as is (a low-pass on it, as in a textbook complementary filter, would delay it by
 * seconds). Fade 0 = no fade: a plain weighted mix, which still carries (1 - a) of any yaw creep. Both changeable:
 * cursor_set_blend(). */
#define CURSOR_BLEND_FADE_S       (2.0F)      /* time constant of the yaw fade, s; 0 = off (0.5..10 when on) */
#define CURSOR_BLEND_A            (0.85F)     /* roll share a (0..1); yaw share is 1 - a */
#define CURSOR_YAW_SIGN           (-1.0F)     /* gyro Z positive = counter-clockwise seen from above = cursor left */
#define CURSOR_YAW_MAX_DEG        (90.0F)     /* beyond this from the rest pose for 1 s: safety stop (not clamped:
                                               * clamping lost the excess, so coming back shifted the centre) */
/* Safety stop: movement stops (until cursor_reset(), i.e. recentre) when yaw sits at its limit for this long
 * (no wrist turns that far: the yaw estimate is wrong) or the cursor runs at full speed for this long. */
#define CURSOR_SAFETY_YAW_MS      (1000U)
#define CURSOR_SAFETY_FULL_MS     (10000U)   /* 4 s until Dec 14: the person may need full speed for 4 s */
#define CURSOR_SAFETY_RESUME_MS   (2000U)     /* hand at rest this long after a safety stop: recentre and resume */
#define CURSOR_YAW_RECENTRE_S     (1.0F)      /* at rest inside the dead zone: yaw eases back to 0 ... */
#define CURSOR_YAW_RECENTRE_ON    (0)         /* ... only if on. Off by default since Dec 14: the person found the pull
                                               * back confusing for users, and the drift-corrected yaw (ZUPT in imu.c)
                                               * alone was stable and roughly repeatable. cursor_set_yaw_recentre() */
/* Rest pose. Clutch (Dec 14): while held the cursor doesn't move; on release the pose the hand is in becomes the new
 * rest (pitch, roll and yaw), taken as the average of the next 0.3 s like a recentre. Rest follow (off by default):
 * while the hand is still (imu still) AND inside the dead zone, the rest pose eases towards the current pose
 * (CURSOR_REST_FOLLOW_S), so a slowly changing rest is absorbed but a held tilt that moves the cursor never is. */
#define CURSOR_REST_FOLLOW_ON     (0)
#define CURSOR_REST_FOLLOW_S      (3.0F)
#define CURSOR_YAW_LPF_HZ         (3.0F)      /* one-pole low-pass on yaw (no tremor filter on that axis) */

/* Range calibration: the person tilts as far as is comfortable in every direction for this long. Per direction:
 * dead zone = clamp(fraction x range), full speed at CURSOR_RANGE_FULL x range. */
#define CURSOR_RANGE_DZ_FRAC      (0.4F)
#define CURSOR_RANGE_DZ_MIN       (10.0F)
#define CURSOR_RANGE_DZ_MAX       (20.0F)
#define CURSOR_RANGE_FULL         (0.85F)
#define CURSOR_RANGE_MIN_DEG      (12.0F)     /* less range than this in a direction: keep its old values */
#define CURSOR_MAX_SPEED          (1200.0F)   /* full speed, counts (about pixels) per second */
#define CURSOR_CURVE              (1.5F)      /* power for CURSOR_CURVE_POW15 (the default since Dec 10) */
/* Speed curve (Dec 14), m = tilt past the dead zone / full-speed tilt (0..1), speed = max speed x f(m), sign kept:
 * linear m, power 1.5 m^1.5 (default), squared m^2 (slow and precise near the dead zone, fast at full tilt),
 * mix (1 - CURSOR_CURVE_MIX) m + CURSOR_CURVE_MIX m^2. Changeable at run time: cursor_set_curve(). */
#define CURSOR_CURVE_DEFAULT      (CURSOR_CURVE_POW15)
#define CURSOR_CURVE_MIX          (0.5F)      /* squared share in the mix */
#define CURSOR_INVERT_X           (0)         /* 1 = swap left / right */
#define CURSOR_INVERT_Y           (1)         /* 1 = swap up / down. Default 1 since Dec 11: on the glove the hand tilting
                                               * up reads as negative pitch. Changeable: cursor_set_invert_y() */
#define CURSOR_NEUTRAL_AT_START   (1)         /* 1: the hand angle just after init / reset = no movement; 0: level */
#define CURSOR_NEUTRAL_SAMPLES    (30U)       /* neutral = average of this many samples (0.3 s, no movement meanwhile) */

/* Per-direction gain: multiplies the speed when the cursor goes that way, so a direction the wrist finds harder
 * (e.g. roll left) can be made faster. 1.0 = symmetric. Changeable at run time: cursor_set_gains(). */
#define CURSOR_GAIN_LEFT          (1.0F)
#define CURSOR_GAIN_RIGHT         (1.0F)
#define CURSOR_GAIN_UP            (1.0F)
#define CURSOR_GAIN_DOWN          (1.0F)

/* Clicks (FSR, raw ADC 0..4095; higher = pressed harder) */
#define CURSOR_FSR_PRESS          (150U)      /* pressed above this ... (Dec 17: was 500; rest 0-20, pressed ~2000-3000) */
#define CURSOR_FSR_RELEASE        (80U)      /* ... released below this */

/* Flex (raw ADC 0..4095). Defaults until a flex calibration replaces them per finger. */
#define CURSOR_FLEX_BENT          (2500U)     /* bent above this ... */
#define CURSOR_FLEX_STRAIGHT      (2200U)     /* ... straight again below this */
#define CURSOR_FLEX_INVERT        (0)         /* 1 if the reading goes DOWN as the finger bends */

/* Every flex reading first goes through a median of the last FLEX_MEDIAN_N samples (20 ms delay), which removes
 * single-sample drops to 0 and spikes.
 * Flex calibration: hold straight for PHASE_MS, then bent for PHASE_MS; each finger's (median-filtered) reading is
 * averaged over the last AVG_MS of each phase (the first part is for getting into position). Bent counts from
 * ON_SHARE of the way from straight to bent, straight again below OFF_SHARE (hysteresis = 20 % of the swing).
 * A small swing is fine as long as it is steady (Dec 16 glove: 0-10 straight, 40-80 bent with a 10k resistor).
 * A finger is left off only if the swing is under MIN_SPAN, or if during the bent window the reading keeps falling
 * back to its straight value (within MIN_SPAN / 2) or to 0 / full scale (a flapping contact) in more than
 * 100 - MIN_VALID % of the samples. */
#define CURSOR_FLEX_MEDIAN_N      (5U)
#define CURSOR_FLEX_CAL_PHASE_MS  (3000U)
#define CURSOR_FLEX_CAL_AVG_MS    (1500U)
#define CURSOR_FLEX_CAL_MIN_SPAN  (25U)       /* straight and bent closer than this: the finger is left off */
#define CURSOR_FLEX_CAL_RAIL_LO   (5U)        /* bent reading at or below this (or at or above RAIL_HI) = dropout, */
#define CURSOR_FLEX_CAL_RAIL_HI   (4090U)     /* unless straight is itself near that rail */
#define CURSOR_FLEX_CAL_MIN_VALID (70U)       /* % of bent samples that must be real bent readings */
/* Flex Kalman (after the median): steady-state gain K = 0.4 per 10 ms sample (Q/R = K^2/(1-K) = 0.267), so a
 * step is 64 % through in 2 samples and 78 % in 3 (calibration thresholds sit at 40 / 60 %): ~20 ms on top of the
 * median's 20 ms. Noise std at the output ~ 0.5 x that of the median. R = (15 counts)^2. */
#define CURSOR_FLEX_KF_ON         (1)
#define CURSOR_FLEX_KF_R          (225.0F)
#define CURSOR_FLEX_KF_Q          (60.0F)
#define CURSOR_FLEX_KF_GATE       (4096.0F)   /* restart on a jump bigger than this (4096 = never) */
#define CURSOR_FLEX_ON_SHARE      (0.6F)
#define CURSOR_FLEX_OFF_SHARE     (0.4F)

#define CURSOR_DEBOUNCE_MS        (30U)       /* a press / release must stay past its threshold this long (3 samples) */
#define CURSOR_ANALOG_ON          (1)         /* clicks/scroll/back from FSR + flex at start-up: ON since Dec 18 (glove soldered); was off until the sensors are
                                               * wired and checked (floating pins clicked at random); key a / cmd 0C */
/* Floating (unconnected) input: an open ADC pin jumps around from sample to sample, a sensor in a divider doesn't.
 * Average |change per sample| (counts, each change clipped at FLOAT_CLIP so a real press, one big step, barely
 * counts) above FLOAT_ON marks the input floating and it is ignored, below FLOAT_OFF it
 * is trusted again. A change in the same direction as the sample before's (the ramp of a press or release) counts only
 * FLOAT_RAMP_SHARE of its size; a floating pin jumps back and forth, a finger ramps one way. Without this, quick
 * double / triple clicks looked like a floating pin and the 2nd press was dropped (Dec 16 simulation). */
/* 0 = the floating-pin guard never blocks an input (soldered glove; branch battery-no-pin-guard, Dec 18). */
#ifndef CURSOR_FLOAT_GUARD
#define CURSOR_FLOAT_GUARD        (0)
#endif
#define CURSOR_FLOAT_ON           (40.0F)
#define CURSOR_FLOAT_OFF          (15.0F)
#define CURSOR_FLOAT_TAU_SAMPLES  (16.0F)
#define CURSOR_FLOAT_CLIP         (100.0F)
#define CURSOR_FLOAT_RAMP_SHARE   (0.25F)
#define CURSOR_FLOAT_BLOCK        (20.0F)     /* no new press while the noise is above this (a pin that just came loose) */
#define CURSOR_SCROLL_REPEAT_MS   (100U)      /* scroll step period while the finger stays bent */

/* Pinch keys (cursor.h). Start-up mode: pinch (final glove: one thumb FSR + 4 flex, Dec 17); key q / Control 17 switch to two FSRs. */
#define CURSOR_PRESS_MODE_DEFAULT CURSOR_PRESS_PINCH
/* Pinch finger by MOVEMENT (Dec 17 glove test: every flex sensor rests at a different, drifting level, often ~40 %
 * of its swing, so a fixed "bent" level picks the wrong finger). Each finger keeps a rest level that follows it while
 * it is quiet and the thumb is off the FSR; the rise above that rest level is what counts. */
#define CURSOR_PINCH_TOUCH        (60U)       /* thumb FSR above this = touching: rest levels stop following */
#define CURSOR_PINCH_REST_TAU     (150.0F)    /* samples (1.5 s): rest level follows a quiet finger */
#define CURSOR_PINCH_REST_TAU_DOWN (20.0F)    /* samples (0.2 s): ... and quickly one that went clearly below it */
#define CURSOR_PINCH_REST_TAU_SLOW (500.0F)   /* samples (5 s): ... and a held offset, so a stuck sensor recovers */
#define CURSOR_PINCH_JIT_TAU      (100.0F)    /* samples: rest jitter estimate (mean |change per sample| while quiet) */
#define CURSOR_PINCH_JIT_MIN      (5.0F)      /* counts */
#define CURSOR_PINCH_JIT_K        (6.0F)      /* a rise counts once above 6 x the finger's rest jitter ... */
#define CURSOR_PINCH_MIN_SHARE    (0.15F)     /* ... and above 15 % of its calibrated swing (30 counts if not calibrated); Dec 18: was 12 % */
#define CURSOR_PINCH_MIN_COUNTS   (150.0F)    /* not calibrated: 15 % of an assumed 1000-count swing (Dec 18: was 30, which
                                               * looked like ~3-5 % when b had not been run since the last reset) */
#define CURSOR_PINCH_FLEX_HOLD_MS (600U)      /* pinch mode: a finger risen alone (thumb off) this long = scroll / back */
#define CURSOR_PINCH_DBL_STEP_MS  (50U)       /* double click: down, up, down, up, each this long (>= 2 Bluetooth
                                               * reports even at the 50 Hz fallback, well inside the PC's 500 ms) */

/* ---- State ---------------------------------------------------------------------------------------------------- */

enum { IN_FSR_LEFT, IN_FSR_RIGHT, IN_SCROLL_UP, IN_SCROLL_DOWN, IN_BACK, IN_LITTLE, IN_COUNT };
#define IN_THUMB  IN_FSR_LEFT              /* pinch mode: the thumb FSR is wired to the FSR-left input (A4) */

/* Flex input of each finger (CURSOR_FLEX_*). */
static uint8_t const g_flex_in[CURSOR_FLEX_USED] = {IN_SCROLL_UP, IN_SCROLL_DOWN, IN_BACK, IN_LITTLE};

/* What each pinch does: index, middle, ring, little, thumb with no finger bent enough. */
static uint8_t const g_pinch_key[CURSOR_PINCH_NO_FINGER + 1U] = {
    MOUSE_BTN_LEFT, MOUSE_BTN_RIGHT, MOUSE_BTN_MIDDLE, CURSOR_PINCH_DOUBLE, MOUSE_BTN_LEFT
};

static struct
{
    bool     have_neutral;
    uint8_t  neutral_n;             /* samples averaged so far */
    float    sum_pitch_deg;
    float    sum_roll_deg;
    float    neutral_pitch_deg;
    float    neutral_roll_deg;
    float    yaw_deg;               /* integrated yaw since the last reset, cursor-right positive */
    float    yaw_f_deg;             /* low-passed */
    float    yaw_slow_deg;          /* blend: the slow part of yaw_f that has faded out */
    float    side_deg;              /* last left/right input (roll, yaw or blend), deg, right + */
    uint16_t range_left;            /* range calibration: samples to go (0 = not running) */
    bool     range_done;            /* finished, not yet reported */
    float    range_min[2];          /* x, y tilt extremes seen (cursor sense: x right +, y down +) */
    float    range_max[2];
    float    rem_x;                 /* sub-count movement carried to the next sample */
    float    rem_y;
    bool     on[IN_COUNT];          /* debounced state of each FSR / flex input */
    uint8_t  settle_ms[IN_COUNT];   /* how long the raw state has differed from on[] */
    uint16_t scroll_ms[2];          /* time since the last scroll step (up, down) */
    uint8_t  prev_buttons;
    bool     pinch_on;              /* pinch mode: thumb press in progress */
    uint8_t  pinch_btn;             /* its held button (0 for a double click) */
    uint8_t  dbl_ms;                /* double click: time into the down-up-down-up pattern (0 = not running) */
    bool     dbl_run;
    uint8_t  flex_block;            /* bit f: finger f rose during a pinch, ignored until it is back near rest */
    uint8_t  flex_act;              /* bit f: finger f is doing its flex-alone action (scroll / back) */
    uint16_t flex_hold_ms[CURSOR_FLEX_USED];   /* pinch mode: how long each finger has risen alone */
    bool     act_prev[2];           /* pinch mode: scroll up / down acting last sample */
    bool     rest_ok;               /* rest levels started */
    float    rest[CURSOR_FLEX_USED];           /* pinch mode: each finger's rest level ("bend" sense, counts) */
    float    jit[CURSOR_FLEX_USED];            /* ... and its jitter at rest (mean |change per sample|) */
    float    prev_v[CURSOR_FLEX_USED];
    uint16_t yaw_pinned_ms;         /* safety stop timers */
    uint16_t full_ms;
    bool     safety_stop;
    uint16_t stop_still_ms;
} s;

/* Flex thresholds per finger (index, middle, ring), kept across cursor_reset(). */
static cursor_flex_t g_flex[CURSOR_FLEX_USED] = {
    {0U, 0U, CURSOR_FLEX_BENT, CURSOR_FLEX_STRAIGHT, 0U, 0 != CURSOR_FLEX_INVERT, true, false},
    {0U, 0U, CURSOR_FLEX_BENT, CURSOR_FLEX_STRAIGHT, 0U, 0 != CURSOR_FLEX_INVERT, true, false},
    {0U, 0U, CURSOR_FLEX_BENT, CURSOR_FLEX_STRAIGHT, 0U, 0 != CURSOR_FLEX_INVERT, true, false},
    {0U, 0U, CURSOR_FLEX_BENT, CURSOR_FLEX_STRAIGHT, 0U, 0 != CURSOR_FLEX_INVERT, true, false},
};
static volatile uint8_t g_press_mode = (uint8_t) CURSOR_PRESS_MODE_DEFAULT;
static uint32_t g_pinch_count;
static uint8_t  g_pinch_finger = (uint8_t) CURSOR_PINCH_NO_FINGER;
static float    g_pinch_share;
static float    g_pinch_rise[CURSOR_FLEX_USED];   /* each finger's rise (share of swing) at the last pinch */
static uint8_t  g_swing_mask;                     /* bit f: finger f is risen past its gate now (# SWING lines) */
static float    g_swing_now[CURSOR_FLEX_USED];    /* each finger's rise now, share of swing */
static float    g_swing_gate[CURSOR_FLEX_USED];   /* its gate, share of swing */

/* Flex calibration in progress. */
static struct
{
    uint16_t left;                        /* samples to go (0 = not running) */
    bool     done;                        /* finished, not yet reported */
    uint32_t sum[CURSOR_FLEX_USED];       /* readings added up in the current averaging window */
    uint16_t n_drop[CURSOR_FLEX_USED];    /* bent window: readings back at straight or at a rail */
    uint16_t n_all;                       /* samples in the window */
    uint16_t straight[CURSOR_FLEX_USED];
} g_fcal;

/* Median filter on the flex readings: last CURSOR_FLEX_MEDIAN_N raw values per finger, and the filtered value. */
static uint16_t g_flex_hist[CURSOR_FLEX_USED][CURSOR_FLEX_MEDIAN_N];
static uint8_t  g_flex_hist_i;
static uint16_t g_flex_med[CURSOR_FLEX_USED];
/* Then a 1-D Kalman filter per finger (Dec 17, switchable): the value everything uses (clicks, scroll, pinch,
 * calibration) is g_flex_val = Kalman output when on, else the median. */
static float    g_flex_kx[CURSOR_FLEX_USED];      /* estimate, ADC counts */
static float    g_flex_kp[CURSOR_FLEX_USED];      /* its variance; 0 = not started */
static uint16_t g_flex_val[CURSOR_FLEX_USED];
static volatile bool g_flex_kf_on = (0 != CURSOR_FLEX_KF_ON);

/* Floating-input detector, kept across cursor_reset(). */
static float    g_noise[IN_COUNT] = {60.0F, 60.0F, 60.0F, 60.0F, 60.0F, 60.0F};   /* untrusted until it has read steady */
static uint16_t g_prev_raw[IN_COUNT];
static int8_t   g_prev_dir[IN_COUNT];                                       /* sign of the last change (0 = none) */
static uint8_t  g_floating        = (uint8_t) ((1U << IN_COUNT) - 1U);     /* bit i: input i looks unconnected */

/* ---- Helpers -------------------------------------------------------------------------------------------------- */

/* Movement settings that can change at run time (cursor_set_tuning(), e.g. from the PC over Bluetooth). */
static volatile float g_dz[CURSOR_DIR_COUNT]   = {CURSOR_DEAD_ZONE_DEG, CURSOR_DEAD_ZONE_DEG, CURSOR_DEAD_ZONE_UP_DEG,
                                                  CURSOR_DEAD_ZONE_DEG};
static volatile float g_full[CURSOR_DIR_COUNT] = {CURSOR_FULL_TILT_DEG, CURSOR_FULL_TILT_DEG, CURSOR_FULL_TILT_DEG,
                                                  CURSOR_FULL_TILT_DEG};
static volatile uint8_t g_x_src   = (uint8_t) CURSOR_X_DEFAULT;     /* CURSOR_X_ROLL / _YAW / _BLEND */
static volatile float g_blend_fade = CURSOR_BLEND_FADE_S;
static volatile bool  g_yaw_recentre = (0 != CURSOR_YAW_RECENTRE_ON);
static volatile bool  g_rest_follow  = (0 != CURSOR_REST_FOLLOW_ON);
static volatile bool  g_clutch       = false;
static volatile uint8_t g_curve    = (uint8_t) CURSOR_CURVE_DEFAULT;
static volatile float g_blend_a    = CURSOR_BLEND_A;
static volatile bool  g_analog_on = (0 != CURSOR_ANALOG_ON);
static volatile bool  g_invert_y  = (0 != CURSOR_INVERT_Y);
static volatile float g_max_speed = CURSOR_MAX_SPEED;
static volatile float g_gain[CURSOR_DIR_COUNT] = {CURSOR_GAIN_LEFT, CURSOR_GAIN_RIGHT, CURSOR_GAIN_UP, CURSOR_GAIN_DOWN};

/* Speed from both tilts together, so diagonals work: the dead zone is an ellipse whose half-axes are the
 * per-direction dead zones (left or right, up or down, by the side the hand is on). Outside it, the part of the
 * tilt past the ellipse (along the same direction) is scaled by the per-direction full-speed tilt; its length sets
 * the speed (curve, max speed) and its direction the direction of travel, times the per-direction gain. Straight
 * along one axis this is exactly the old per-axis mapping. */
static bool tilt_speed (float tx, float ty, float * p_vx, float * p_vy)
{
    uint32_t const dx = (tx < 0.0F) ? CURSOR_DIR_LEFT : CURSOR_DIR_RIGHT;
    uint32_t const dy = (ty < 0.0F) ? CURSOR_DIR_UP : CURSOR_DIR_DOWN;
    float const    nx = tx / fmaxf(g_dz[dx], 0.5F);
    float const    ny = ty / fmaxf(g_dz[dy], 0.5F);
    float const    e  = sqrtf((nx * nx) + (ny * ny));
    *p_vx = 0.0F;
    *p_vy = 0.0F;
    if (e <= 1.0F)
    {
        return false;                                    /* inside the dead zone */
    }

    /* Part of the tilt past the ellipse, along the same direction (straight along an axis: |tilt| - dead zone). */
    float const ex = (fabsf(tx) - (fabsf(tx) / e)) / g_full[dx];
    float const ey = (fabsf(ty) - (fabsf(ty) / e)) / g_full[dy];
    float const m  = (0.0F == ey) ? ex : ((0.0F == ex) ? ey : sqrtf((ex * ex) + (ey * ey)));
    float const mc = fminf(m, 1.0F);
    float       f  = mc;                                 /* CURSOR_CURVE_LINEAR */
    if (CURSOR_CURVE_POW15 == g_curve)
    {
        f = powf(mc, CURSOR_CURVE);
    }
    else if (CURSOR_CURVE_SQUARED == g_curve)
    {
        f = mc * mc;
    }
    else if (CURSOR_CURVE_MIXED == g_curve)
    {
        f = ((1.0F - CURSOR_CURVE_MIX) * mc) + (CURSOR_CURVE_MIX * mc * mc);
    }
    else
    {
        /* Linear. */
    }

    float const sp = g_max_speed * f;
    float const ux = (0.0F == ey) ? 1.0F : (ex / m);  /* direction; exact 1 / 0 straight along an axis */
    float const uy = (0.0F == ex) ? 1.0F : (ey / m);
    *p_vx = copysignf(sp * ux * g_gain[dx], tx);
    *p_vy = copysignf(sp * uy * g_gain[dy], ty);

    return true;
}

/* Add a move (counts, fractional) to the carried remainder and take out the whole counts (-127..127). */
static int8_t whole_counts (float * p_rem, float move)
{
    float t = *p_rem + move;
    if (t > 127.0F)
    {
        t = 127.0F;
    }

    if (t < -127.0F)
    {
        t = -127.0F;
    }

    float whole = truncf(t);
    *p_rem = t - whole;

    return (int8_t) whole;
}

/* Hysteresis + debounce for input i. raw is "higher = more pressed / more bent". */
static void input_update (uint32_t i, uint16_t raw, uint16_t on_above, uint16_t off_below)
{
    /* Floating detector: low-passed |change per sample|. */
    float  d   = (float) ((raw > g_prev_raw[i]) ? (raw - g_prev_raw[i]) : (g_prev_raw[i] - raw));
    int8_t dir = (int8_t) ((raw > g_prev_raw[i]) ? 1 : ((raw < g_prev_raw[i]) ? -1 : 0));
    d             = (d > CURSOR_FLOAT_CLIP) ? CURSOR_FLOAT_CLIP : d;
    if ((0 != dir) && (dir == g_prev_dir[i]))
    {
        d *= CURSOR_FLOAT_RAMP_SHARE;        /* same direction as the sample before: part of a ramp */
    }

    g_prev_dir[i] = dir;                     /* a still sample (0) breaks the ramp: the next step counts in full */

    /* Above the press level only a jump bigger than a quarter of the reading counts (Dec 17): a pressed FSR wobbles by
     * +-100 counts, which used to look like a loose pin and blocked slow presses (simulation: 3 of 20 clicked at
     * +-100 over 0.5 s), while a floating pin jumps by hundreds or thousands. */
    if ((raw > on_above) && ((4.0F * (float) ((raw > g_prev_raw[i]) ? (raw - g_prev_raw[i]) : (g_prev_raw[i] - raw)))
                             <= (float) raw))
    {
        d = 0.0F;
    }

    g_prev_raw[i] = raw;
    g_noise[i]   += (d - g_noise[i]) / CURSOR_FLOAT_TAU_SAMPLES;
    if (g_noise[i] > CURSOR_FLOAT_ON)
    {
        g_floating |= (uint8_t) (1U << i);
    }
    else if (g_noise[i] < CURSOR_FLOAT_OFF)
    {
        g_floating &= (uint8_t) ~(1U << i);
    }
    else
    {
        /* Keep. */
    }

    bool want = s.on[i] ? (raw >= off_below) : (raw > on_above);
    if (!g_analog_on || (CURSOR_FLOAT_GUARD && ((0U != (g_floating & (1U << i))) ||
                                                (!s.on[i] && (g_noise[i] > CURSOR_FLOAT_BLOCK)))))
    {
        want = false;                        /* switched off / unconnected / suddenly noisy: not pressed */
    }

    if (want == s.on[i])
    {
        s.settle_ms[i] = 0U;

        return;
    }

    s.settle_ms[i] = (uint8_t) (s.settle_ms[i] + CURSOR_SAMPLE_MS);
    if (s.settle_ms[i] >= CURSOR_DEBOUNCE_MS)
    {
        s.on[i]        = want;
        s.settle_ms[i] = 0U;
    }
}

/* Finger f's reading as "higher = more bent" (the thresholds in g_flex are in the same sense). */
static uint16_t flex_bend (uint32_t f, uint16_t raw)
{
    return g_flex[f].invert ? (uint16_t) (4095U - raw) : raw;
}

/* Flex input i (IN_SCROLL_UP / DOWN / BACK) from finger f; a finger left off by calibration never turns on. */
static void flex_update (uint32_t i, uint32_t f, uint16_t raw)
{
    cursor_flex_t const * p = &g_flex[f];
    if (p->enabled)
    {
        input_update(i, flex_bend(f, raw), p->on_above, p->off_below);
    }
    else
    {
        input_update(i, 0U, 1U, 1U);     /* keeps the floating detector going; never pressed */
    }
}

/* New raw flex readings in: update each finger's median-of-5. */
static void flex_median_push (uint16_t const raw[CURSOR_FLEX_USED])
{
    for (uint32_t f = 0U; f < CURSOR_FLEX_USED; f++)
    {
        g_flex_hist[f][g_flex_hist_i] = raw[f];
        uint16_t v[CURSOR_FLEX_MEDIAN_N];
        memcpy(v, g_flex_hist[f], sizeof(v));
        for (uint32_t a = 1U; a < CURSOR_FLEX_MEDIAN_N; a++)      /* insertion sort, 5 values */
        {
            uint16_t x = v[a];
            uint32_t b = a;
            while ((b > 0U) && (v[b - 1U] > x))
            {
                v[b] = v[b - 1U];
                b--;
            }

            v[b] = x;
        }

        g_flex_med[f] = v[CURSOR_FLEX_MEDIAN_N / 2U];

        /* Kalman, random-walk model: predict P += Q, update with the median as the measurement (noise R). A jump
         * bigger than GATE counts restarts the estimate there (a real bend is followed at once, not smeared). */
        float const z = (float) g_flex_med[f];
        if ((0.0F == g_flex_kp[f]) || (fabsf(z - g_flex_kx[f]) > CURSOR_FLEX_KF_GATE))
        {
            g_flex_kx[f] = z;
            g_flex_kp[f] = CURSOR_FLEX_KF_R;
        }
        else
        {
            float const pp = g_flex_kp[f] + CURSOR_FLEX_KF_Q;
            float const k  = pp / (pp + CURSOR_FLEX_KF_R);
            g_flex_kx[f] += k * (z - g_flex_kx[f]);
            g_flex_kp[f]  = (1.0F - k) * pp;
        }

        float const kx = (g_flex_kx[f] < 0.0F) ? 0.0F : ((g_flex_kx[f] > 4095.0F) ? 4095.0F : g_flex_kx[f]);
        g_flex_val[f]  = g_flex_kf_on ? (uint16_t) lroundf(kx) : g_flex_med[f];
    }

    g_flex_hist_i = (uint8_t) ((g_flex_hist_i + 1U) % CURSOR_FLEX_MEDIAN_N);
}

/* Bent-window reading v of a finger whose straight average is st: a dropout (contact flapping) rather than a bend? */
static bool flex_cal_dropout (uint16_t v, uint16_t st)
{
    uint16_t d = (v > st) ? (uint16_t) (v - st) : (uint16_t) (st - v);

    return (d <= (CURSOR_FLEX_CAL_MIN_SPAN / 2U)) ||
           ((v <= CURSOR_FLEX_CAL_RAIL_LO) && (st > (CURSOR_FLEX_CAL_RAIL_LO + CURSOR_FLEX_CAL_MIN_SPAN))) ||
           ((v >= CURSOR_FLEX_CAL_RAIL_HI) && (st < (CURSOR_FLEX_CAL_RAIL_HI - CURSOR_FLEX_CAL_MIN_SPAN)));
}

/* End of a calibration phase: finger averages of the window, then a fresh window. */
static void flex_cal_window_end (bool bent_phase)
{
    for (uint32_t f = 0U; f < CURSOR_FLEX_USED; f++)
    {
        uint16_t avg = (0U != g_fcal.n_all) ? (uint16_t) ((g_fcal.sum[f] + (g_fcal.n_all / 2U)) / g_fcal.n_all) : 0U;
        if (!bent_phase)
        {
            g_fcal.straight[f] = avg;
        }
        else
        {
            cursor_flex_t * p = &g_flex[f];
            p->straight      = g_fcal.straight[f];
            p->bent          = avg;
            p->ok_pct        = (uint8_t) ((0U != g_fcal.n_all) ? (100U - ((100U * g_fcal.n_drop[f]) / g_fcal.n_all)) : 0U);
            p->calibrated    = true;
            p->invert        = (p->bent < p->straight);
            uint16_t lo      = p->invert ? (uint16_t) (4095U - p->straight) : p->straight;   /* in "bend" sense */
            uint16_t hi      = p->invert ? (uint16_t) (4095U - p->bent) : p->bent;
            uint16_t span    = (uint16_t) (hi - lo);
            p->enabled       = (span >= CURSOR_FLEX_CAL_MIN_SPAN) && (p->ok_pct >= CURSOR_FLEX_CAL_MIN_VALID);
            p->on_above      = (uint16_t) (lo + (uint16_t) lroundf(CURSOR_FLEX_ON_SHARE * (float) span));
            p->off_below     = (uint16_t) (lo + (uint16_t) lroundf(CURSOR_FLEX_OFF_SHARE * (float) span));
        }

        g_fcal.sum[f]    = 0U;
        g_fcal.n_drop[f] = 0U;
    }

    g_fcal.n_all = 0U;
}

/* One sample of a running flex calibration. */
static void flex_cal_step (cursor_in_t const * p_in)
{
    uint32_t const phase_n = CURSOR_FLEX_CAL_PHASE_MS / CURSOR_SAMPLE_MS;
    uint32_t const avg_n   = CURSOR_FLEX_CAL_AVG_MS / CURSOR_SAMPLE_MS;
    uint32_t const k       = (2U * phase_n) - g_fcal.left;      /* samples done, 0 .. 2 x phase - 1 */
    uint32_t const in_ph   = k % phase_n;

    if (p_in->analog_valid && (in_ph >= (phase_n - avg_n)))
    {
        bool const bent_phase = (k >= phase_n);
        g_fcal.n_all++;
        for (uint32_t f = 0U; f < CURSOR_FLEX_USED; f++)
        {
            uint16_t v = g_flex_med[f];          /* median, not the Kalman: same average, and flapping contacts still show */
            g_fcal.sum[f] += v;
            if (bent_phase && flex_cal_dropout(v, g_fcal.straight[f]))
            {
                g_fcal.n_drop[f]++;
            }
        }
    }

    if ((phase_n - 1U) == in_ph)
    {
        flex_cal_window_end(k >= phase_n);
    }

    if (0U == --g_fcal.left)
    {
        g_fcal.done = true;
    }
}

/* One scroll step when input i has just turned on, then one every CURSOR_SCROLL_REPEAT_MS while it stays on. */
static int8_t scroll_steps (bool on, uint32_t k, bool was_on)
{
    if (!on)
    {
        return 0;
    }

    if (!was_on)
    {
        s.scroll_ms[k] = 0U;

        return 1;
    }

    s.scroll_ms[k] = (uint16_t) (s.scroll_ms[k] + CURSOR_SAMPLE_MS);
    if (s.scroll_ms[k] >= CURSOR_SCROLL_REPEAT_MS)
    {
        s.scroll_ms[k] = 0U;

        return 1;
    }

    return 0;
}

/* ---- Pinch keys ------------------------------------------------------------------------------------------------ */

/* Rise needed before finger f counts as moved: above its rest jitter and a share of its swing. */
static float pinch_gate (uint32_t f)
{
    cursor_flex_t const * p = &g_flex[f];
    float const jit  = fmaxf(s.jit[f], CURSOR_PINCH_JIT_MIN) * CURSOR_PINCH_JIT_K;
    float const span = p->calibrated ? fabsf((float) p->bent - (float) p->straight) * CURSOR_PINCH_MIN_SHARE
                                     : CURSOR_PINCH_MIN_COUNTS;

    return fmaxf(jit, span);
}

/* Finger f's swing for comparing fingers (calibrated, else 1000 counts). */
static float pinch_swing (uint32_t f)
{
    cursor_flex_t const * p = &g_flex[f];

    return p->calibrated ? fmaxf(fabsf((float) p->bent - (float) p->straight), 1.0F) : 1000.0F;
}

/* Finger f usable: not switched off by calibration, not looking unconnected. */
static bool pinch_finger_ok (uint32_t f)
{
    return g_flex[f].enabled && (!CURSOR_FLOAT_GUARD || (0U == (g_floating & (1U << g_flex_in[f]))));
}

/* Pinch mode, one sample with fresh analog readings: rest levels, pinches, flex-alone scroll and back. */
static void pinch_step (cursor_in_t const * p_in, mouse_report_t * p_out)
{
    bool const thumb    = s.on[IN_THUMB];
    bool const touching = thumb || (p_in->fsr[CURSOR_FSR_LEFT] > CURSOR_PINCH_TOUCH);
    float      rise[CURSOR_FLEX_USED];
    float      gate[CURSOR_FLEX_USED];

    for (uint32_t f = 0U; f < CURSOR_FLEX_USED; f++)
    {
        float const v = (float) flex_bend(f, g_flex_val[f]);
        if (!s.rest_ok)
        {
            s.rest[f]   = v;
            s.jit[f]    = 2.0F * CURSOR_PINCH_JIT_MIN;
            s.prev_v[f] = v;
        }

        float const dv = fabsf(v - s.prev_v[f]);
        s.prev_v[f]    = v;

        gate[f] = pinch_gate(f);
        float const r = v - s.rest[f];
        if (!touching)
        {
            /* Follow a quiet finger (and one gone below its rest level) in 1.5 s, a held offset in 5 s. */
            float const tau = (r < -gate[f]) ? CURSOR_PINCH_REST_TAU_DOWN
                            : ((fabsf(r) < gate[f]) ? CURSOR_PINCH_REST_TAU : CURSOR_PINCH_REST_TAU_SLOW);
            s.rest[f] += r / tau;
            if (fabsf(r) < gate[f])
            {
                s.jit[f] += (dv - s.jit[f]) / CURSOR_PINCH_JIT_TAU;
            }
        }

        rise[f] = pinch_finger_ok(f) ? (v - s.rest[f]) : 0.0F;

        /* Swing state for the board's # SWING lines: on past the gate, off below half of it. */
        uint8_t const bit = (uint8_t) (1U << f);
        g_swing_now[f]    = rise[f] / pinch_swing(f);
        g_swing_gate[f]   = gate[f] / pinch_swing(f);
        if (rise[f] > gate[f])
        {
            g_swing_mask |= bit;
        }
        else if (rise[f] < (0.5F * gate[f]))
        {
            g_swing_mask &= (uint8_t) ~bit;
        }
        else
        {
            /* Keep. */
        }
    }

    s.rest_ok = true;

    if (thumb && !s.pinch_on)
    {
        /* New pinch: the finger that rose most (as a share of its swing) above its rest level decides the key. */
        uint32_t best   = CURSOR_PINCH_NO_FINGER;
        float    best_v = 0.0F;
        for (uint32_t f = 0U; f < CURSOR_FLEX_USED; f++)
        {
            float const sh = rise[f] / pinch_swing(f);
            g_pinch_rise[f] = sh;
            if ((rise[f] > gate[f]) && (sh > best_v))
            {
                best   = f;
                best_v = sh;
            }
        }

        uint8_t key     = g_pinch_key[best];
        s.pinch_on      = true;
        s.pinch_btn     = (CURSOR_PINCH_DOUBLE == key) ? 0U : key;
        if (CURSOR_PINCH_DOUBLE == key)
        {
            s.dbl_run = true;
            s.dbl_ms  = 0U;
        }

        g_pinch_finger = (uint8_t) best;
        g_pinch_share  = best_v;
        g_pinch_count++;
    }
    else if (!thumb)
    {
        s.pinch_on  = false;
        s.pinch_btn = 0U;
    }
    else
    {
        /* Pinch held. */
    }

    /* Flex alone (thumb off the FSR): a finger risen for CURSOR_PINCH_FLEX_HOLD_MS scrolls (index up, middle down)
     * or goes back (ring) until it falls back below half its gate. Risen while the thumb touches = part of a pinch:
     * blocked until the finger is back near rest. */
    bool act[CURSOR_FLEX_USED];
    for (uint32_t f = 0U; f < CURSOR_FLEX_USED; f++)
    {
        uint8_t const bit   = (uint8_t) (1U << f);
        bool const    risen = rise[f] > (((s.flex_act & bit) != 0U) ? (0.5F * gate[f]) : gate[f]);
        if (touching && risen)
        {
            s.flex_block |= bit;
        }
        else if (rise[f] < (0.5F * gate[f]))
        {
            s.flex_block &= (uint8_t) ~bit;
        }
        else
        {
            /* Keep. */
        }

        if (!risen || touching || (0U != (s.flex_block & bit)))
        {
            s.flex_hold_ms[f] = 0U;
            s.flex_act       &= (uint8_t) ~bit;
        }
        else if (s.flex_hold_ms[f] < CURSOR_PINCH_FLEX_HOLD_MS)
        {
            s.flex_hold_ms[f] = (uint16_t) (s.flex_hold_ms[f] + CURSOR_SAMPLE_MS);
        }
        else
        {
            s.flex_act |= bit;
        }

        act[f] = (0U != (s.flex_act & bit));
    }

    p_out->wheel = (int8_t) (scroll_steps(act[CURSOR_FLEX_INDEX], 0U, s.act_prev[0]) -
                             scroll_steps(act[CURSOR_FLEX_MIDDLE], 1U, s.act_prev[1]));
    s.act_prev[0] = act[CURSOR_FLEX_INDEX];
    s.act_prev[1] = act[CURSOR_FLEX_MIDDLE];
}

/* Pinch mode buttons this sample (also runs the double-click pattern, which ends by itself). */
static uint8_t pinch_buttons (void)
{
    uint8_t b = s.pinch_on ? s.pinch_btn : 0U;
    if (s.dbl_run)
    {
        uint32_t const step = s.dbl_ms / CURSOR_PINCH_DBL_STEP_MS;   /* 0 down, 1 up, 2 down, 3 done */
        if (step >= 3U)
        {
            s.dbl_run = false;
        }
        else
        {
            b       = (uint8_t) (b | (((0U == step) || (2U == step)) ? MOUSE_BTN_LEFT : 0U));
            s.dbl_ms = (uint8_t) (s.dbl_ms + CURSOR_SAMPLE_MS);
        }
    }

    /* Ring finger risen alone (held past the hold time, not part of a pinch) = back. */
    if (0U != (s.flex_act & (1U << CURSOR_FLEX_RING)))
    {
        b = (uint8_t) (b | MOUSE_BTN_BACK);
    }

    return b;
}

void cursor_set_flex_kalman (bool on)
{
    g_flex_kf_on = on;
}

bool cursor_flex_kalman (void)
{
    return g_flex_kf_on;
}

void cursor_set_press_mode (uint32_t mode)
{
    if ((CURSOR_PRESS_TWO_FSR == mode) || (CURSOR_PRESS_PINCH == mode))
    {
        s.pinch_on   = false;
        s.pinch_btn  = 0U;
        s.dbl_run    = false;
        s.flex_block = 0U;
        s.flex_act   = 0U;
        s.rest_ok    = false;
        memset(s.flex_hold_ms, 0, sizeof(s.flex_hold_ms));
        g_press_mode = (uint8_t) mode;
    }
}

uint32_t cursor_press_mode (void)
{
    return g_press_mode;
}

uint8_t cursor_pinch_key (uint32_t finger)
{
    return (finger <= CURSOR_PINCH_NO_FINGER) ? g_pinch_key[finger] : 0U;
}

uint32_t cursor_swing (float now[CURSOR_FLEX_USED], float gate[CURSOR_FLEX_USED])
{
    for (uint32_t f = 0U; f < CURSOR_FLEX_USED; f++)
    {
        now[f]  = g_swing_now[f];
        gate[f] = g_swing_gate[f];
    }

    return g_swing_mask;
}

void cursor_pinch_rises (float out[CURSOR_FLEX_USED])
{
    for (uint32_t f = 0U; f < CURSOR_FLEX_USED; f++)
    {
        out[f] = g_pinch_rise[f];
    }
}

uint32_t cursor_pinch_last (uint32_t * p_finger, float * p_share)
{
    *p_finger = g_pinch_finger;
    *p_share  = g_pinch_share;

    return g_pinch_count;
}

/* End of a range calibration: dead zone and full-speed tilt per direction from the extremes seen. */
static void range_apply (void)
{
    float const range[CURSOR_DIR_COUNT] = {-s.range_min[0], s.range_max[0], -s.range_min[1], s.range_max[1]};
    for (uint32_t d = 0U; d < CURSOR_DIR_COUNT; d++)
    {
        float r = range[d];
        if (r >= CURSOR_RANGE_MIN_DEG)
        {
            float dz = fminf(fmaxf(CURSOR_RANGE_DZ_FRAC * r, CURSOR_RANGE_DZ_MIN), CURSOR_RANGE_DZ_MAX);
            g_dz[d]   = dz;
            g_full[d] = fmaxf((CURSOR_RANGE_FULL * r) - dz, 5.0F);
        }
    }

    s.range_done = true;
}

/* ---- Interface ------------------------------------------------------------------------------------------------ */

void cursor_init (void)
{
    cursor_reset();
}

void cursor_reset (void)
{
    uint16_t range_left = s.range_left;      /* a range calibration asked for survives (it starts once the new
                                              * neutral pose is taken), e.g. when a gyro calibration ends */
    memset(&s, 0, sizeof(s));
    s.range_left = range_left;
}

void cursor_set_gains (float left, float right, float up, float down)
{
    float const v[CURSOR_DIR_COUNT] = {left, right, up, down};
    for (uint32_t i = 0U; i < CURSOR_DIR_COUNT; i++)
    {
        if ((v[i] >= 0.1F) && (v[i] <= 5.0F))
        {
            g_gain[i] = v[i];
        }
    }
}

void cursor_get_gains (float out[CURSOR_DIR_COUNT])
{
    for (uint32_t i = 0U; i < CURSOR_DIR_COUNT; i++)
    {
        out[i] = g_gain[i];
    }
}

bool cursor_get_neutral (float * p_pitch_deg, float * p_roll_deg)
{
    *p_pitch_deg = s.neutral_pitch_deg;
    *p_roll_deg  = s.neutral_roll_deg;

    return s.have_neutral;
}

void cursor_set_invert_y (bool invert)
{
    g_invert_y = invert;
}

bool cursor_invert_y (void)
{
    return g_invert_y;
}

bool cursor_safety_stopped (void)
{
    return s.safety_stop;
}

void cursor_set_analog (bool on)
{
    if (on && !g_analog_on)
    {
        /* Each input has to read steady (~0.3 s) before it can click, so turning this on with a pin floating
         * doesn't click at once. */
        for (uint32_t i = 0U; i < (uint32_t) IN_COUNT; i++)
        {
            g_noise[i] = 60.0F;
        }

        g_floating = (uint8_t) ((1U << IN_COUNT) - 1U);
    }

    g_analog_on = on;
}

bool cursor_analog_on (void)
{
    return g_analog_on;
}

uint32_t cursor_analog_floating (void)
{
    return g_floating;
}

void cursor_flex_cal_start (void)
{
    memset(&g_fcal, 0, sizeof(g_fcal));
    g_fcal.left = (uint16_t) ((2U * CURSOR_FLEX_CAL_PHASE_MS) / CURSOR_SAMPLE_MS);
}

int cursor_flex_cal_state (uint32_t * p_phase, uint32_t * p_left_ms)
{
    uint32_t const phase_n = CURSOR_FLEX_CAL_PHASE_MS / CURSOR_SAMPLE_MS;
    if (0U != g_fcal.left)
    {
        uint32_t k = (2U * phase_n) - g_fcal.left;
        *p_phase   = (k < phase_n) ? 1U : 2U;
        *p_left_ms = ((*p_phase * phase_n) - k) * CURSOR_SAMPLE_MS;

        return 1;
    }

    *p_phase   = 0U;
    *p_left_ms = 0U;
    if (g_fcal.done)
    {
        g_fcal.done = false;

        return 2;
    }

    return 0;
}

bool cursor_flex_get (uint32_t finger, cursor_flex_t * p_out)
{
    if (finger >= CURSOR_FLEX_USED)
    {
        return false;
    }

    *p_out = g_flex[finger];

    return true;
}

float cursor_get_yaw (void)
{
    return s.yaw_f_deg;
}

float cursor_get_side (void)
{
    return s.side_deg;
}

void cursor_set_zone (uint32_t dir, float dead_zone_deg, float full_tilt_deg)
{
    if (dir >= CURSOR_DIR_COUNT)
    {
        return;
    }

    if ((dead_zone_deg >= 0.0F) && (dead_zone_deg <= 45.0F))
    {
        g_dz[dir] = dead_zone_deg;
    }

    if ((full_tilt_deg >= 1.0F) && (full_tilt_deg <= 90.0F))
    {
        g_full[dir] = full_tilt_deg;
    }
}

void cursor_get_zones (float dz[CURSOR_DIR_COUNT], float full[CURSOR_DIR_COUNT])
{
    for (uint32_t d = 0U; d < CURSOR_DIR_COUNT; d++)
    {
        dz[d]   = g_dz[d];
        full[d] = g_full[d];
    }
}

void cursor_set_x_source (uint32_t src)
{
    if (src > CURSOR_X_BLEND)
    {
        return;
    }

    g_x_src        = (uint8_t) src;
    s.yaw_deg      = 0.0F;
    s.yaw_f_deg    = 0.0F;
    s.yaw_slow_deg = 0.0F;
}

void cursor_set_clutch (bool held)
{
    if (g_clutch && !held)
    {
        /* Released: the pose the hand is in now becomes the rest (next 0.3 s averaged, yaw from 0). Gains, zones and
         * modes are kept; only the movement state starts again. */
        s.have_neutral  = false;
        s.neutral_n     = 0U;
        s.sum_pitch_deg = 0.0F;
        s.sum_roll_deg  = 0.0F;
        s.rem_x         = 0.0F;
        s.rem_y         = 0.0F;
    }

    g_clutch = held;
}

bool cursor_clutch (void)
{
    return g_clutch;
}

void cursor_set_rest_follow (bool on)
{
    g_rest_follow = on;
}

bool cursor_rest_follow (void)
{
    return g_rest_follow;
}

void cursor_set_yaw_recentre (bool on)
{
    g_yaw_recentre = on;
}

bool cursor_yaw_recentre (void)
{
    return g_yaw_recentre;
}

void cursor_set_curve (uint32_t curve)
{
    if (curve <= CURSOR_CURVE_MIXED)
    {
        g_curve = (uint8_t) curve;
    }
}

uint32_t cursor_curve (void)
{
    return g_curve;
}

uint32_t cursor_x_source (void)
{
    return g_x_src;
}

bool cursor_x_is_yaw (void)
{
    return CURSOR_X_YAW == g_x_src;
}

void cursor_set_blend (float fade_s, float roll_share)
{
    if ((0.0F == fade_s) || ((fade_s >= 0.5F) && (fade_s <= 10.0F)))
    {
        g_blend_fade = fade_s;
    }

    if ((roll_share >= 0.0F) && (roll_share <= 1.0F))
    {
        g_blend_a = roll_share;
    }
}

void cursor_get_blend (float * p_fade_s, float * p_roll_share)
{
    *p_fade_s      = g_blend_fade;
    *p_roll_share  = g_blend_a;
}

void cursor_range_start (uint32_t seconds)
{
    s.range_left   = (uint16_t) ((seconds * 1000U) / CURSOR_SAMPLE_MS);
    s.range_done   = false;
    s.range_min[0] = 0.0F;
    s.range_min[1] = 0.0F;
    s.range_max[0] = 0.0F;
    s.range_max[1] = 0.0F;
}

int cursor_range_state (float range[CURSOR_DIR_COUNT])
{
    range[CURSOR_DIR_LEFT]  = -s.range_min[0];
    range[CURSOR_DIR_RIGHT] = s.range_max[0];
    range[CURSOR_DIR_UP]    = -s.range_min[1];
    range[CURSOR_DIR_DOWN]  = s.range_max[1];
    if (0U != s.range_left)
    {
        return 1;
    }

    if (s.range_done)
    {
        s.range_done = false;

        return 2;
    }

    return 0;
}

void cursor_set_tuning (float dead_zone_deg, float full_tilt_deg, float max_speed)
{
    for (uint32_t d = 0U; d < CURSOR_DIR_COUNT; d++)
    {
        cursor_set_zone(d, dead_zone_deg, full_tilt_deg);
    }

    if ((max_speed >= 10.0F) && (max_speed <= 5000.0F))
    {
        g_max_speed = max_speed;
    }
}

bool cursor_update (cursor_in_t const * p_in, mouse_report_t * p_out)
{
    p_out->buttons = 0U;
    p_out->dx      = 0;
    p_out->dy      = 0;
    p_out->wheel   = 0;

    float const dt = (float) CURSOR_SAMPLE_MS / 1000.0F;

    /* Movement */
    if (p_in->imu_valid)
    {
        /* Yaw: integrate the (drift-corrected) yaw rate and low-pass it. */
        float const a = dt / ((1.0F / (6.2831853F * CURSOR_YAW_LPF_HZ)) + dt);
        s.yaw_deg   += CURSOR_YAW_SIGN * p_in->yaw_rate_dps * dt;
        s.yaw_f_deg += a * (s.yaw_deg - s.yaw_f_deg);
        if (g_yaw_recentre && p_in->yaw_still && (fabsf(s.yaw_f_deg) < g_dz[(s.yaw_f_deg < 0.0F) ? CURSOR_DIR_LEFT : CURSOR_DIR_RIGHT]))
        {
            /* Back at rest inside the dead zone: the person means "centre", so the few degrees a turn and return
             * leave behind (gyro scale error, ~4-9 deg on the glove) are taken out (time constant 1 s). Only while
             * truly still, so a held or slow turn is never pulled back, and it changes nothing on screen (inside the
             * dead zone the cursor doesn't move anyway). */
            float k = dt / CURSOR_YAW_RECENTRE_S;
            s.yaw_deg   -= k * s.yaw_deg;
            s.yaw_f_deg -= k * s.yaw_f_deg;
        }

        if (CURSOR_NEUTRAL_AT_START && !s.have_neutral)
        {
            /* Average the first samples after start-up / calibration / recentre into the neutral pose; the
             * cursor stays still meanwhile. */
            s.sum_pitch_deg += p_in->pitch_deg;
            s.sum_roll_deg  += p_in->roll_deg;
            s.neutral_n++;
            if (s.neutral_n < CURSOR_NEUTRAL_SAMPLES)
            {
                goto buttons;
            }

            s.neutral_pitch_deg = s.sum_pitch_deg / (float) s.neutral_n;
            s.neutral_roll_deg  = s.sum_roll_deg / (float) s.neutral_n;
            s.have_neutral      = true;
            s.yaw_deg           = 0.0F;        /* yaw is measured from here */
            s.yaw_f_deg         = 0.0F;
            s.yaw_slow_deg      = 0.0F;
        }

        /* Tilt from neutral in cursor sense: x right +, y down + (tilt up = cursor up). */
        float const roll_t = p_in->roll_deg - s.neutral_roll_deg;
        float       tx     = (CURSOR_X_YAW == g_x_src) ? s.yaw_f_deg : roll_t;
        if (CURSOR_X_BLEND == g_x_src)
        {
            /* Quick part of yaw = yaw minus its slow follower. It is kept between 0 and the yaw itself, so turning
             * back after a held (faded) turn doesn't throw the cursor the other way. */
            float q = s.yaw_f_deg;
            if (g_blend_fade > 0.0F)
            {
                s.yaw_slow_deg += (s.yaw_f_deg - s.yaw_slow_deg) * (dt / g_blend_fade);
                q               = s.yaw_f_deg - s.yaw_slow_deg;
                q               = (s.yaw_f_deg >= 0.0F) ? fminf(fmaxf(q, 0.0F), s.yaw_f_deg)
                                                        : fmaxf(fminf(q, 0.0F), s.yaw_f_deg);
                s.yaw_slow_deg  = s.yaw_f_deg - q;
            }

            tx = ((1.0F - g_blend_a) * q) + (g_blend_a * roll_t);
        }

        float ty = -(p_in->pitch_deg - s.neutral_pitch_deg);
        if (CURSOR_INVERT_X)
        {
            tx = -tx;
        }

        s.side_deg = tx;

        if (g_invert_y)
        {
            ty = -ty;
        }

        if (0U != s.range_left)
        {
            /* Range calibration: record the extremes, don't move. */
            float const t[2] = {tx, ty};
            for (uint32_t i = 0U; i < 2U; i++)
            {
                s.range_min[i] = fminf(s.range_min[i], t[i]);
                s.range_max[i] = fmaxf(s.range_max[i], t[i]);
            }

            if (0U == --s.range_left)
            {
                range_apply();
            }

            goto buttons;
        }

        float vx;
        float vy;
        bool const outside = tilt_speed(tx, ty, &vx, &vy);
        if (g_rest_follow && !outside && p_in->yaw_still)
        {
            /* Rest follow: at rest inside the dead zone the rest pose eases to where the hand is now. */
            float const k = dt / CURSOR_REST_FOLLOW_S;
            s.neutral_pitch_deg += k * (p_in->pitch_deg - s.neutral_pitch_deg);
            s.neutral_roll_deg  += k * (p_in->roll_deg - s.neutral_roll_deg);
            s.yaw_deg           -= k * s.yaw_deg;
            s.yaw_f_deg         -= k * s.yaw_f_deg;
            s.yaw_slow_deg      -= k * s.yaw_slow_deg;
        }

        if (g_clutch)
        {
            vx = 0.0F;                                   /* clutch held: the cursor stays where it is */
            vy = 0.0F;
        }

        /* Safety stop (a runaway cursor takes the PC away from the person). */
        bool pinned = (CURSOR_X_ROLL != g_x_src) && (fabsf(s.yaw_deg) >= CURSOR_YAW_MAX_DEG);
        bool full   = (fabsf(vx) + fabsf(vy)) >= (0.99F * g_max_speed);
        s.yaw_pinned_ms = pinned ? (uint16_t) (s.yaw_pinned_ms + CURSOR_SAMPLE_MS) : 0U;
        s.full_ms       = full ? (uint16_t) (s.full_ms + CURSOR_SAMPLE_MS) : 0U;
        if ((s.yaw_pinned_ms >= CURSOR_SAFETY_YAW_MS) || (s.full_ms >= CURSOR_SAFETY_FULL_MS))
        {
            s.safety_stop   = true;
            s.yaw_pinned_ms = 0U;
            s.full_ms       = 0U;
        }

        if (s.safety_stop)
        {
            vx = 0.0F;
            vy = 0.0F;

            /* Resume by itself: the hand at rest for CURSOR_SAFETY_RESUME_MS -> recentre there (new rest pose,
             * yaw 0) and carry on. Before Dec 12 it needed c / a double press, and a stop after big movements
             * (e.g. a validation run) left the mouse silently dead. */
            s.stop_still_ms = p_in->yaw_still ? (uint16_t) (s.stop_still_ms + CURSOR_SAMPLE_MS) : 0U;
            if (s.stop_still_ms >= CURSOR_SAFETY_RESUME_MS)
            {
                cursor_reset();
            }
        }

        p_out->dx = whole_counts(&s.rem_x, vx * dt);
        p_out->dy = whole_counts(&s.rem_y, vy * dt);
    }

buttons:
    /* Buttons and scroll (keep the last state if the analog inputs weren't read this sample) */
    if (p_in->analog_valid)
    {
        flex_median_push(p_in->flex);
    }

    if (0U != g_fcal.left)
    {
        /* Flex calibration: record, cursor still, no clicks or scroll (making a fist mustn't click). */
        flex_cal_step(p_in);
        p_out->dx    = 0;
        p_out->dy    = 0;
        p_out->wheel = 0;
        for (uint32_t i = 0U; i < (uint32_t) IN_COUNT; i++)
        {
            s.on[i]        = false;
            s.settle_ms[i] = 0U;
        }

        s.pinch_on   = false;
        s.dbl_run    = false;
        s.flex_block = 0U;
        s.flex_act   = 0U;
        s.rest_ok    = false;
        memset(s.flex_hold_ms, 0, sizeof(s.flex_hold_ms));
    }
    else if (p_in->analog_valid)
    {
        bool up_was   = s.on[IN_SCROLL_UP];
        bool down_was = s.on[IN_SCROLL_DOWN];

        input_update(IN_FSR_LEFT, p_in->fsr[CURSOR_FSR_LEFT], CURSOR_FSR_PRESS, CURSOR_FSR_RELEASE);
        input_update(IN_FSR_RIGHT, p_in->fsr[CURSOR_FSR_RIGHT], CURSOR_FSR_PRESS, CURSOR_FSR_RELEASE);
        flex_update(IN_SCROLL_UP, CURSOR_FLEX_INDEX, g_flex_val[CURSOR_FLEX_INDEX]);
        flex_update(IN_SCROLL_DOWN, CURSOR_FLEX_MIDDLE, g_flex_val[CURSOR_FLEX_MIDDLE]);
        flex_update(IN_BACK, CURSOR_FLEX_RING, g_flex_val[CURSOR_FLEX_RING]);

        flex_update(IN_LITTLE, CURSOR_FLEX_LITTLE, g_flex_val[CURSOR_FLEX_LITTLE]);

        if (CURSOR_PRESS_PINCH == g_press_mode)
        {
            pinch_step(p_in, p_out);
        }
        else
        {
            p_out->wheel = (int8_t) (scroll_steps(s.on[IN_SCROLL_UP], 0U, up_was) -
                                     scroll_steps(s.on[IN_SCROLL_DOWN], 1U, down_was));
        }
    }

    if (CURSOR_PRESS_PINCH == g_press_mode)
    {
        p_out->buttons = pinch_buttons();
    }
    else
    {
        p_out->buttons = (uint8_t) ((s.on[IN_FSR_LEFT] ? MOUSE_BTN_LEFT : 0U) |
                                    (s.on[IN_FSR_RIGHT] ? MOUSE_BTN_RIGHT : 0U) |
                                    (s.on[IN_BACK] ? MOUSE_BTN_BACK : 0U));
    }

    bool changed = (0 != p_out->dx) || (0 != p_out->dy) || (0 != p_out->wheel) || (p_out->buttons != s.prev_buttons);
    s.prev_buttons = p_out->buttons;

    return changed;
}
