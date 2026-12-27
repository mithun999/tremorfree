/* Tremor filters for pitch/roll at 100 Hz: moving average, 2nd-order Butterworth, constant-velocity Kalman.
 * Pure C with no hardware access, so it builds on a PC too (tests/test_tremor_filter.c, tools/check_tremor_c.py).
 * Python reference with the same maths: tools/tremor_filters.py. Keep the defaults below equal to the ones there.
 *
 * Choose the method
 *   at compile time : TREMOR_DEFAULT_METHOD (e.g. add -DTREMOR_DEFAULT_METHOD=TREMOR_KF)
 *   at run time     : tremor_set_method(), on the board by typing 0/1/2/3/4 in J-Link RTT Viewer's terminal
 *                     (or python tools/imu_live.py --method kf), or by writing g_tremor_method_req in Live Watch.
 * Every filter starts settled at its first sample, so switching method never makes the cursor jump.
 */
#ifndef TREMOR_FILTER_H_
#define TREMOR_FILTER_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum e_tremor_method
{
    TREMOR_NONE = 0,                   /* pass-through */
    TREMOR_MA   = 1,                   /* moving average */
    TREMOR_BW   = 2,                   /* Butterworth 2nd order */
    TREMOR_KF   = 3,                   /* constant-velocity Kalman */
    TREMOR_WFLC = 4,                   /* WFLC adaptive tremor canceller + Kalman 8 Hz (Dec 10 study) */
    TREMOR_METHOD_COUNT
} tremor_method_t;

#ifndef TREMOR_DEFAULT_METHOD
#define TREMOR_DEFAULT_METHOD   (TREMOR_KF)   /* Dec 16: Kalman beat WFLC on real PADS tremor (analysis/pads-eval) */
#endif

/* Auto notch (Dec 16, docs/auto-notch.md): with the Kalman method, a notch in front of the Kalman that switches on
 * only while tremor is detected and follows the tremor frequency. On real PADS tremor: -15 dB instead of -4.3 dB for
 * Kalman alone; without tremor it stays off, so the movement delay stays the Kalman's (6 ms at 0.5 Hz).
 * The detector uses the rehab score's 2 s window numbers (src/ml_score.c, once a second): gyro RMS in 3.5-7.5 Hz
 * and that band's share of all gyro power. Thresholds tuned on PADS (tools/auto_notch_eval.py).
 * Modes: off / auto (default) / on (always on). RTT key N cycles, Bluetooth Control 16 m, ble_control.py notch. */
typedef enum e_tremor_notch_mode
{
    TREMOR_NOTCH_OFF  = 0,
    TREMOR_NOTCH_AUTO = 1,
    TREMOR_NOTCH_ON   = 2,
    TREMOR_NOTCH_MODE_COUNT
} tremor_notch_mode_t;

#ifndef TREMOR_NOTCH_DEFAULT_MODE
#define TREMOR_NOTCH_DEFAULT_MODE (TREMOR_NOTCH_AUTO)
#endif
#define TREMOR_NOTCH_Q          (1.0f)     /* -3 dB width = f / Q: 3.0-7.8 Hz at 4.8 Hz */
#define TREMOR_NOTCH_F_INIT_HZ  (4.8f)     /* PADS median tremor frequency, used until one is measured */
#define TREMOR_NOTCH_F_MIN_HZ   (3.5f)     /* measured frequency clamped to the detector's band */
#define TREMOR_NOTCH_F_MAX_HZ   (7.5f)
#define TREMOR_NOTCH_RETUNE_HZ  (0.1f)     /* new coefficients only when the frequency moves more than this */
#define TREMOR_NOTCH_RAMP       (0.02f)    /* fade in/out per sample: 0.5 s, so switching never jumps the cursor */
#define TREMOR_DET_ON_DPS       (8.0f)     /* on: tremor-band gyro RMS >= this ... */
#define TREMOR_DET_ON_SHARE     (0.30f)    /* ... and >= this share of all gyro power (one 2 s window) */
#define TREMOR_DET_OFF_DPS      (4.8f)     /* off: below this RMS (60 % of on) ... */
#define TREMOR_DET_OFF_SHARE    (0.20f)    /* ... or below this share ... */
#define TREMOR_DET_OFF_WINDOWS  (2U)       /* ... for this many windows in a row (hysteresis) */

#define TREMOR_FS_HZ            (100.0f)
#define TREMOR_DT_S             (0.01f)

/* Moving average: N samples. 11 -> -3 dB at 4.0 Hz, delay 50 ms at every frequency. */
#ifndef TREMOR_MA_N
#define TREMOR_MA_N             (11U)
#endif
#define TREMOR_MA_MAX_N         (16U)

/* Butterworth cut-off. 4 Hz -> -7.9 dB at 6 Hz, delay 59 ms at 1 Hz. */
#ifndef TREMOR_BW_FC_HZ
#define TREMOR_BW_FC_HZ         (4.0f)
#endif

/* Kalman: r = angle noise at rest (deg^2), q = process noise (deg^2/s^3). q/r = 250 -> -3 dB at 4.0 Hz,
 * -6.7 dB at 6 Hz, delay 18 ms at 0.5 Hz / 54 ms at 1 Hz. Bigger q = faster but less tremor cut. */
#ifndef TREMOR_KF_Q
#define TREMOR_KF_Q             (2.5f)
#endif
#ifndef TREMOR_KF_R
#define TREMOR_KF_R             (0.01f)
#endif

/* WFLC (weighted-frequency Fourier linear combiner) + Kalman 8 Hz. Same maths and defaults as tools/wflc.py
 * (WFLC_*) and tools/tremor_filters.py (KF8_Q); results in docs/dec10-wflc.md.
 *   1. WFLC on the 3-14 Hz band-passed angle tracks the tremor frequency w0 and amplitude (a, b).
 *   2. Canceller on the raw angle: out = x - (c sin + d cos) at the same phase = a 0.64 Hz-wide notch that follows
 *      the tremor. Runs only while a sine explains >= half of the band power and w0 > 3.45 Hz, else fades out
 *      (output = input exactly when there is no tremor). Correction limited to 1.5 x the WFLC amplitude.
 *   3. Kalman with q = TREMOR_KF8_Q (-3 dB at 8 Hz) for sensor noise: 8 ms tilt lag in the study. */
#define TREMOR_WFLC_F_INIT_HZ   (6.0f)
#define TREMOR_WFLC_F_MIN_HZ    (3.0f)
#define TREMOR_WFLC_F_MAX_HZ    (13.0f)
#define TREMOR_WFLC_MU_W        (0.02f)    /* amplitude step */
#define TREMOR_WFLC_MU_F        (0.0015f)  /* frequency step (power-normalised, rad/sample) */
#define TREMOR_WFLC_MU_C        (0.02f)    /* canceller step: notch width ~ mu_c * fs / pi = 0.64 Hz */
#define TREMOR_WFLC_GATE_DEG    (0.15f)    /* frequency frozen below this band RMS */
#define TREMOR_WFLC_FIT_RATIO   (0.5f)     /* canceller on while a sine explains this share of the band power */
#define TREMOR_WFLC_POW_ALPHA   (0.03f)    /* band / fit-error power averaging (~0.33 s) */
#define TREMOR_WFLC_FADE        (0.98f)    /* canceller fade per sample when off (~0.5 s) */
#define TREMOR_WFLC_BAND_LO_HZ  (3.0f)     /* two 2nd-order Butterworth high-pass sections */
#define TREMOR_WFLC_BAND_HI_HZ  (14.0f)    /* one 2nd-order Butterworth low-pass */
#define TREMOR_KF8_Q            (47.2483198f) /* tremor_filters.kalman_q_for_bandwidth(8, 0.01) */

/* ---- single-channel filters */
typedef struct st_tr_ma
{
    float    buf[TREMOR_MA_MAX_N];
    uint32_t n;
    uint32_t pos;
    bool     started;
} tr_ma_t;

typedef struct st_tr_bw
{
    float b0, b1, b2, a1, a2;
    float z1, z2;
    bool  started;
} tr_bw_t;

typedef struct st_tr_kf
{
    float q00, q01, q11, r, dt;
    float p0_00, p0_01, p0_11;         /* steady-state covariance, used as the start value */
    float pos, vel;
    float p00, p01, p11;
    bool  started;
} tr_kf_t;

/* generic biquad (TDF-II), starts settled at its first input */
typedef struct st_tr_bq
{
    float b0, b1, b2, a1, a2, dc;
    float z1, z2;
    bool  started;
} tr_bq_t;

typedef struct st_tr_wflc
{
    tr_bq_t lp;
    tr_bq_t hp[2];
    float   w0, wmin, wmax;            /* rad/sample */
    float   phi;                       /* phase, -pi..pi */
    float   a, b;                      /* WFLC weights (band-passed signal) */
    float   c, d;                      /* canceller weights (raw angle) */
    float   pow, err_pow;              /* band power and fit-error power (deg^2) */
    bool    active;                    /* canceller running (tremor detected) */
} tr_wflc_t;

void  tr_ma_init(tr_ma_t * p_f, uint32_t n);
float tr_ma_step(tr_ma_t * p_f, float x);

void  tr_bw_init(tr_bw_t * p_f, float fc_hz, float fs_hz);
float tr_bw_step(tr_bw_t * p_f, float x);

void  tr_kf_init(tr_kf_t * p_f, float q, float r, float dt);
float tr_kf_step(tr_kf_t * p_f, float z);

void  tr_wflc_init(tr_wflc_t * p_f);
float tr_wflc_step(tr_wflc_t * p_f, float x);   /* canceller output only (no Kalman) */
float tr_wflc_freq_hz(tr_wflc_t const * p_f);

/* ---- pitch + roll with one selectable method */
typedef struct st_tremor
{
    tremor_method_t method;
    tr_ma_t         ma[2];
    tr_bw_t         bw[2];
    tr_kf_t         kf[2];
    tr_wflc_t       wflc[2];
    tr_kf_t         kf8[2];            /* Kalman after the WFLC */
    tr_bq_t         notch[2];          /* auto notch in front of kf[] (TREMOR_KF only) */
    float           notch_f;           /* notch centre now (Hz) */
    float           notch_w;           /* fade 0 (off) .. 1 (fully on) */
    uint8_t         notch_mode;        /* tremor_notch_mode_t */
    bool            det_on;            /* detector: tremor present */
    uint8_t         det_off_cnt;       /* windows in a row below the off thresholds */
} tremor_t;

/* Set up all filters with the defaults above and select a method. */
void tremor_init(tremor_t * p_t, tremor_method_t method);

/* Forget the history (e.g. after re-calibration); the next sample restarts every filter settled. */
void tremor_reset(tremor_t * p_t);

/* Change method; the new filter starts settled at the next sample. Invalid values are ignored. */
void tremor_set_method(tremor_t * p_t, tremor_method_t method);

/* One 100 Hz step: in[0] = pitch, in[1] = roll (deg) -> out[0], out[1]. in and out may be the same array. */
void tremor_step(tremor_t * p_t, float const in[2], float out[2]);

/* Auto notch mode (tremor_notch_mode_t); invalid values are ignored. */
void tremor_set_notch_mode(tremor_t * p_t, tremor_notch_mode_t mode);

/* Once per detector window (2 s, every 1 s): tremor-band gyro RMS (deg/s), all-gyro RMS (deg/s) and the band's mean
 * frequency (Hz), as ml_score_last_window() gives them. Updates the detector and the notch frequency. */
void tremor_notch_window(tremor_t * p_t, float tremor_rms_dps, float gyro_rms_dps, float tremor_freq_hz);

/* Notch in use now (mode on, or auto with tremor detected) and its fade 0..1. */
bool  tremor_notch_active(tremor_t const * p_t);
float tremor_notch_weight(tremor_t const * p_t);

const char * tremor_notch_mode_name(tremor_notch_mode_t mode);   /* "off", "auto", "on" */

/* "none", "ma", "bw", "kf", "wflc" (same names as tools/tremor_filters.py). */
const char * tremor_method_name(tremor_method_t method);

#endif /* TREMOR_FILTER_H_ */
