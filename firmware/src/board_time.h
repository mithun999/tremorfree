/* 1 ms time base from the Cortex-M SysTick timer (no RASC setup needed), plus the 100 Hz sample tick. */
#ifndef BOARD_TIME_H_
#define BOARD_TIME_H_

#include <stdint.h>

/* Sample period: every 10th millisecond is a 100 Hz sample tick. */
#define BOARD_SAMPLE_PERIOD_MS   (10U)

/* Start the 1 ms tick. Call once at the start of hal_entry(). */
void board_time_init(void);

/* Milliseconds since board_time_init(). Wraps after about 49 days. */
uint32_t board_millis(void);

/* From now on SysTick pends the PendSV interrupt every 10 ms; its handler (hal_entry.c) does the 100 Hz work. */
void board_tick_enable(void);

/* Number of 100 Hz ticks since the last call (normally 0 or 1; more means the main loop fell behind),
 * and the current time in *p_now_ms. Resets the count. */
uint32_t board_take_ticks(uint32_t * p_now_ms);

#endif /* BOARD_TIME_H_ */
