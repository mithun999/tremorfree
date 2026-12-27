/* Rehab progress score on the RA6E2: one sample in at 100 Hz, P(healthy) out once per window.
 * Interface fixed by the spec: don't change it.
 * Implementation: ml_score.c. Numbers from Python: ml_score_params.h (written by rehab_score.py export).
 *
 * Windows match Python: WIN = 200 samples (2 s), a new one every HOP = 100 samples (1 s). After ml_score_reset(),
 * the first window ends on the 200th sample, then one ends on every 100th sample after that. */
#ifndef ML_SCORE_H
#define ML_SCORE_H

#include <stdbool.h>
#include <stdint.h>

/* Start of a session: clears all feature state and the session's running mean. */
void ml_score_reset(void);

/* One 100 Hz sample: acceleration in g, angular rate in deg/s with the gyro bias removed (same axes for both).
 * Returns true and sets *p_healthy (0..1) when a window ended on this sample; otherwise returns false and leaves
 * *p_healthy untouched. */
bool ml_score_step(float const acc_g[3], float const gyro_dps[3], float * p_healthy);

/* Windows scored since the last reset. */
uint16_t ml_score_windows(void);

/* Numbers of the window ml_score_step() scored last (for the session log, src/session_log.c). Not used by the
 * score itself. */
typedef struct st_ml_window_stats
{
    float p_healthy;
    float gyro_rms_dps;      /* hand rotation speed, RMS (low-pass 15 Hz) */
    float tremor_rms_dps;    /* rotation speed in the tremor band 3.5-7.5 Hz, RMS */
    float tremor_freq_hz;    /* mean frequency inside the tremor band */
    float ang_acc_dps2;      /* angular acceleration RMS: low = smooth movement */
} ml_window_stats_t;

void ml_score_last_window(ml_window_stats_t * p_out);

/* Session index 0..100: 100 x the mean of every p_healthy since the reset, rounded to the nearest whole number.
 * 0 before the first window. */
uint8_t ml_score_index(void);

#endif
