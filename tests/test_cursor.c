/* PC test for firmware/src/cursor.c (the real cursor mapping, not cursor_stub.c).
 *   cc -std=c11 -Wall -Wextra -O2 -I firmware/src tests/test_cursor.c firmware/src/cursor.c -lm -o /tmp/test_cursor && /tmp/test_cursor
 * The expected numbers follow the tunables at the top of firmware/src/cursor.c (dead zone 3 deg, full speed 1200 counts/s
 * at 30 deg past the dead zone, curve 1.5, FSR 500 / 300, flex 2500 / 2200, debounce 30 ms, scroll 100 ms).
 * Change a tunable and some of these numbers change with it. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "cursor.h"

static int failures = 0;
static int checks   = 0;

#define CHECK(cond, ...)                                     \
    do {                                                     \
        checks++;                                            \
        if (!(cond)) {                                       \
            failures++;                                      \
            printf("FAIL line %d: ", __LINE__);              \
            printf(__VA_ARGS__);                             \
            printf("\n");                                    \
        }                                                    \
    } while (0)

#define NEUTRAL_N    (30)    /* samples cursor.c averages into the neutral pose (CURSOR_NEUTRAL_SAMPLES) */

/* A sample at pitch / roll with fingers straight and nothing pressed. */
static cursor_in_t at (float pitch, float roll)
{
    cursor_in_t in = {0};
    in.imu_valid    = true;
    in.pitch_deg    = pitch;
    in.roll_deg     = roll;
    in.analog_valid = true;

    return in;
}

/* Run n samples of in; return the total movement and the last report. */
static void run (cursor_in_t in, int n, int * p_sx, int * p_sy, int * p_sw, mouse_report_t * p_last)
{
    int sx = 0, sy = 0, sw = 0;
    mouse_report_t r = {0};
    for (int i = 0; i < n; i++)
    {
        (void) cursor_update(&in, &r);
        sx += r.dx;
        sy += r.dy;
        sw += r.wheel;
    }

    if (p_sx) *p_sx = sx;
    if (p_sy) *p_sy = sy;
    if (p_sw) *p_sw = sw;
    if (p_last) *p_last = r;
}

/* Expected counts per second for a tilt past neutral (same formula as cursor.c). */
static float speed (float tilt)
{
    float e = fabsf(tilt) - 3.0F;
    if (e <= 0.0F) return 0.0F;
    float f = e / 30.0F;
    if (f > 1.0F) f = 1.0F;
    return 1200.0F * powf(f, 1.5F);
}

int main (void)
{
    mouse_report_t r;
    int sx, sy, sw;

    /* Checks 1-19 were written for the original tuning: dead zone 3, full tilt 30, no cross-axis zone. */
    cursor_set_tuning(3.0F, 30.0F, 1200.0F);
    cursor_set_x_source(false);         /* written for roll (the default again since Dec 16) */
    CHECK(cursor_invert_y(), "up/down inverted by default (glove: hand up = negative pitch)");
    cursor_set_invert_y(false);         /* written for pitch + = up */
    CHECK(cursor_analog_on(), "clicks/scroll from FSR+flex on at start-up (Dec 18)");
    cursor_set_analog(true);            /* checks 9-15 test the analog inputs */
    CHECK(CURSOR_PRESS_PINCH == cursor_press_mode(), "branch pinch-key-presses starts in pinch mode");
    cursor_set_press_mode(CURSOR_PRESS_TWO_FSR);   /* the checks below were written for two FSR clicks */
    CHECK(cursor_flex_kalman(), "flex Kalman on at start-up");
    cursor_set_flex_kalman(false);                 /* ... and for the median alone (timings in samples) */

    /* 1. The first 0.3 s set neutral: holding that pose doesn't move, even if it's tilted. */
    cursor_init();
    {
        cursor_in_t in = at(10.0F, -5.0F);
        bool send = cursor_update(&in, &r);
        CHECK(!send && r.dx == 0 && r.dy == 0, "neutral pose: want no report, got send=%d dx=%d dy=%d", send, r.dx, r.dy);
        run(in, 100, &sx, &sy, NULL, NULL);
        CHECK(sx == 0 && sy == 0, "holding neutral for 1 s: want 0,0 got %d,%d", sx, sy);
    }

    /* 2. Inside the dead zone: nothing. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    run(at(2.9F, 0.0F), 100, &sx, &sy, NULL, NULL);
    CHECK(sx == 0 && sy == 0, "2.9 deg (dead zone 3): want 0,0 got %d,%d", sx, sy);
    run(at(2.0F, -2.0F), 100, &sx, &sy, NULL, NULL);     /* 2.8 deg diagonal: inside the round zone */
    CHECK(sx == 0 && sy == 0, "2.8 deg diagonal (dead zone 3): want 0,0 got %d,%d", sx, sy);

    /* 3. Full speed right: roll +33 deg = 30 past the dead zone = 1200/s = 12 per sample. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 33.0F);
        bool send = cursor_update(&in, &r);
        CHECK(send && r.dx == 12 && r.dy == 0, "roll +33: want send dx=12 dy=0, got send=%d dx=%d dy=%d", send, r.dx, r.dy);
    }

    /* 4. Left, and the cap: roll -60 is still 12 per sample. */
    run(at(0.0F, -60.0F), 1, NULL, NULL, NULL, &r);
    CHECK(r.dx == -12, "roll -60 (capped): want dx=-12 got %d", r.dx);

    /* 5. Tilt up = cursor up (dy < 0); tilt down = cursor down. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    run(at(33.0F, 0.0F), 1, NULL, NULL, NULL, &r);
    CHECK(r.dy == -12 && r.dx == 0, "pitch +33: want dy=-12 dx=0 got dy=%d dx=%d", r.dy, r.dx);
    run(at(-33.0F, 0.0F), 1, NULL, NULL, NULL, &r);
    CHECK(r.dy == 12, "pitch -33: want dy=12 got %d", r.dy);

    /* 6. Slow tilts still move: fractions carry over. 1 s at 6 deg = about speed(6) counts. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    run(at(0.0F, 6.0F), 100, &sx, NULL, NULL, NULL);
    CHECK(abs(sx - (int) speed(6.0F)) <= 1, "1 s at roll 6: want about %d got %d", (int) speed(6.0F), sx);

    /* 7. The curve: half tilt is less than half speed (1.5 power). 1 s at 18 deg (15 past) = about 424. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    run(at(0.0F, 18.0F), 100, &sx, NULL, NULL, NULL);
    CHECK(abs(sx - (int) speed(18.0F)) <= 1 && sx < 600, "1 s at roll 18: want about %d (< 600) got %d", (int) speed(18.0F), sx);

    /* 8. No valid angles: no movement. */
    {
        cursor_in_t in = at(0.0F, 40.0F);
        in.imu_valid = false;
        run(in, 10, &sx, &sy, NULL, NULL);
        CHECK(sx == 0 && sy == 0, "imu_valid false: want 0,0 got %d,%d", sx, sy);
    }

    /* 9. Left click after the 30 ms debounce (3rd sample), and the report says so. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 0.0F);
        in.fsr[CURSOR_FSR_LEFT] = 3000U;
        bool s1 = cursor_update(&in, &r);
        bool s2 = cursor_update(&in, &r);
        CHECK(!s1 && !s2 && r.buttons == 0U, "left FSR, first 20 ms: want not pressed yet, got buttons=0x%02X", r.buttons);
        bool s3 = cursor_update(&in, &r);
        CHECK(s3 && r.buttons == MOUSE_BTN_LEFT, "left FSR at 30 ms: want send + LEFT, got send=%d buttons=0x%02X", s3, r.buttons);
        bool s4 = cursor_update(&in, &r);
        CHECK(!s4 && r.buttons == MOUSE_BTN_LEFT, "left held: want no new report, still LEFT; got send=%d buttons=0x%02X", s4, r.buttons);

        /* 10. Hysteresis: 400 (between 300 and 500) stays pressed; below 300 for 30 ms releases. */
        in.fsr[CURSOR_FSR_LEFT] = 400U;
        run(in, 20, NULL, NULL, NULL, &r);
        CHECK(r.buttons == MOUSE_BTN_LEFT, "FSR 400 after a press: want still LEFT got 0x%02X", r.buttons);
        in.fsr[CURSOR_FSR_LEFT] = 50U;
        run(in, 2, NULL, NULL, NULL, &r);
        CHECK(r.buttons == MOUSE_BTN_LEFT, "FSR 200 for 20 ms: want still LEFT (debounce) got 0x%02X", r.buttons);
        bool rel = cursor_update(&in, &r);
        CHECK(rel && r.buttons == 0U, "FSR 200 for 30 ms: want send + released, got send=%d buttons=0x%02X", rel, r.buttons);
    }

    /* 11. A 20 ms spike is ignored. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 0.0F);
        in.fsr[CURSOR_FSR_RIGHT] = 4000U;
        run(in, 2, NULL, NULL, NULL, NULL);
        in.fsr[CURSOR_FSR_RIGHT] = 0U;
        run(in, 10, NULL, NULL, NULL, &r);
        CHECK(r.buttons == 0U, "20 ms spike on right FSR: want no click got 0x%02X", r.buttons);

        /* 12. Right click, and drag: left + right... just right here, with movement. */
        in = at(0.0F, 33.0F);
        in.fsr[CURSOR_FSR_RIGHT] = 3000U;
        run(in, 3, NULL, NULL, NULL, &r);
        CHECK(r.buttons == MOUSE_BTN_RIGHT && r.dx == 12, "right FSR while tilted: want RIGHT + dx 12, got 0x%02X dx=%d", r.buttons, r.dx);
    }

    /* 13. Scroll up: one step when the index finger bends (after the median of 5, 20 ms, and the 30 ms debounce),
     * then one per 100 ms. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 0.0F);
        in.flex[CURSOR_FLEX_INDEX] = 3000U;
        run(in, 4, NULL, NULL, &sw, &r);
        CHECK(sw == 0, "index bent 40 ms: want no step yet (median + debounce), got %d", sw);
        run(in, 1, NULL, NULL, &sw, &r);
        CHECK(sw == 1 && r.wheel == 1, "index bent 50 ms: want 1 step up, got %d (last %d)", sw, r.wheel);
        run(in, 9, NULL, NULL, &sw, NULL);
        CHECK(sw == 0, "next 90 ms: want no step, got %d", sw);
        run(in, 1, NULL, NULL, &sw, NULL);
        CHECK(sw == 1, "at 100 ms: want 1 more step, got %d", sw);
        in.flex[CURSOR_FLEX_INDEX] = 1000U;
        run(in, 30, NULL, NULL, &sw, NULL);
        CHECK(sw == 0, "finger straight: want no steps, got %d", sw);
    }

    /* 14. Scroll down with the middle finger; 1 s bent = 1 + 9 = 10 steps down (first at 30 ms). */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 0.0F);
        in.flex[CURSOR_FLEX_MIDDLE] = 3000U;
        run(in, 100, NULL, NULL, &sw, NULL);
        CHECK(sw == -10, "middle bent 1 s: want -10 got %d", sw);
    }

    /* 15. Back = ring finger, held while bent; the 4th flex does nothing. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 0.0F);
        in.flex[CURSOR_FLEX_4TH] = 4000U;
        run(in, 10, NULL, NULL, &sw, &r);
        CHECK(r.buttons == 0U && sw == 0, "4th flex bent: want nothing, got 0x%02X wheel %d", r.buttons, sw);
        in.flex[CURSOR_FLEX_RING] = 3000U;
        run(in, 5, NULL, NULL, NULL, &r);
        CHECK(r.buttons == MOUSE_BTN_BACK, "ring bent: want BACK got 0x%02X", r.buttons);

        /* 16. Analog not read this sample: keep the held buttons. */
        in.analog_valid = false;
        in.flex[CURSOR_FLEX_RING] = 0U;
        run(in, 5, NULL, NULL, NULL, &r);
        CHECK(r.buttons == MOUSE_BTN_BACK, "analog_valid false: want BACK kept got 0x%02X", r.buttons);
    }

    /* 17. cursor_reset forgets buttons and neutral: the next pose becomes neutral. */
    cursor_reset();
    {
        cursor_in_t in = at(20.0F, 20.0F);
        run(in, NEUTRAL_N - 1, NULL, NULL, NULL, NULL);
        bool send = cursor_update(&in, &r);
        CHECK(!send && r.buttons == 0U && r.dx == 0 && r.dy == 0, "after reset: want new neutral, nothing held; got send=%d 0x%02X %d %d",
              send, r.buttons, r.dx, r.dy);
    }

    /* 18. Neutral is the average of the first NEUTRAL_N samples, and the cursor is still meanwhile. */
    cursor_init();
    {
        float np, nr;
        run(at(0.0F, -12.0F), NEUTRAL_N / 2, &sx, &sy, NULL, NULL);
        CHECK(!cursor_get_neutral(&np, &nr) && sx == 0 && sy == 0, "neutral still being taken: no movement");
        run(at(0.0F, -8.0F), NEUTRAL_N / 2, &sx, &sy, NULL, NULL);
        CHECK(cursor_get_neutral(&np, &nr) && fabsf(nr + 10.0F) < 0.01F && sx == 0, "neutral roll = average -10, got %.2f",
              (double) nr);
    }

    /* 19. Per-direction gain: left 2x, right 1x (default symmetric). roll +-33 past neutral 0 = 12 per sample. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    cursor_set_gains(2.0F, -1.0F, -1.0F, 0.5F);
    run(at(0.0F, 33.0F), 10, &sx, NULL, NULL, NULL);
    CHECK(sx == 120, "right gain 1: want 120 got %d", sx);
    run(at(0.0F, -33.0F), 10, &sx, NULL, NULL, NULL);
    CHECK(sx <= -235 && sx >= -254, "left gain 2: want about -240 (capped at -127/sample) got %d", sx);
    run(at(-33.0F, 0.0F), 10, NULL, &sy, NULL, NULL);
    CHECK(sy == 60, "down gain 0.5: want 60 got %d", sy);
    {
        float g[CURSOR_DIR_COUNT];
        cursor_set_gains(9.0F, 0.0F, -1.0F, -1.0F);     /* out of range: ignored */
        cursor_get_gains(g);
        CHECK(g[0] == 2.0F && g[1] == 1.0F && g[2] == 1.0F && g[3] == 0.5F, "gains kept when out of range");
        cursor_set_gains(1.0F, 1.0F, 1.0F, 1.0F);
    }

    /* 20. Per-direction dead zone: right 15, left 10 (full tilt 25). Roll +14: nothing; roll -14: moves left. */
    cursor_set_tuning(15.0F, 25.0F, 1200.0F);
    cursor_set_zone(CURSOR_DIR_LEFT, 10.0F, -1.0F);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    run(at(0.0F, 14.0F), 100, &sx, NULL, NULL, NULL);
    CHECK(sx == 0, "roll +14 inside right dead zone 15: want 0 got %d", sx);
    run(at(0.0F, -14.0F), 100, &sx, NULL, NULL, NULL);
    CHECK(sx < -20, "roll -14 past left dead zone 10: want left movement, got %d", sx);

    /* 21. Diagonals: dead zone is an ellipse over both tilts, travel follows the tilt direction. */
    cursor_set_tuning(15.0F, 25.0F, 1200.0F);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    run(at(10.0F, 10.0F), 100, &sx, &sy, NULL, NULL);       /* 14 deg diagonal, inside the 15 deg circle */
    CHECK(sx == 0 && sy == 0, "diagonal inside the zone: want still, got %d,%d", sx, sy);
    run(at(25.0F, 25.0F), 100, &sx, &sy, NULL, NULL);       /* up-right 45 deg: both axes, equal speed */
    CHECK(sx > 50 && sy < -50 && abs(sx + sy) <= 2, "diagonal up-right: want equal x and -y, got %d,%d", sx, sy);
    run(at(-30.0F, 15.0F), 100, &sx, &sy, NULL, NULL);      /* down + some right: mostly down */
    CHECK(sx > 0 && sy > (19 * sx) / 10, "down-right: want both, mostly down, got %d,%d", sx, sy);
    run(at(0.0F, 30.0F), 100, &sx, NULL, NULL, NULL);       /* straight: same as the per-axis formula */
    CHECK(abs(sx - (int) (1200.0F * powf(15.0F / 25.0F, 1.5F))) <= 2, "straight right 30: got %d", sx);

    /* 22. Yaw as left/right: turning the hand clockwise (gyro Z negative) moves right; roll ignored. */
    cursor_set_tuning(15.0F, 25.0F, 1200.0F);
    cursor_set_x_source(true);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 30.0F);               /* big roll: ignored in yaw mode */
        run(in, 50, &sx, NULL, NULL, NULL);
        CHECK(sx == 0, "yaw mode ignores roll, got %d", sx);
        in.yaw_rate_dps = -60.0F;                       /* 0.5 s at 60 deg/s clockwise = 30 deg */
        run(in, 50, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = 0.0F;
        run(in, 100, &sx, NULL, NULL, NULL);
        CHECK(sx > 300, "yaw 30 right held 1 s: want > 300 got %d", sx);
        /* A held turn inside the dead zone (10 deg) stays at 10 deg for 60 s: no pull-back to neutral (the drift is
         * corrected before the cursor, in imu_yaw_rate). */
        cursor_init();
        run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
        in = at(0.0F, 0.0F);
        in.yaw_rate_dps = -20.0F;
        run(in, 50, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = 0.0F;
        run(in, 6000, &sx, NULL, NULL, NULL);
        CHECK(sx == 0 && fabsf(cursor_get_yaw() - 10.0F) < 0.1F, "held 10 deg turn: moved %d, yaw %f", sx,
              (double) cursor_get_yaw());
    }
    cursor_set_x_source(false);

    /* 23. Range calibration: tilting 40 right, 20 left, 30 up, 10 down sets right dz 16 / full 18, left dz 10 /
     * full 7, up dz 12 / full 13.5, down unchanged (range below 12). */
    cursor_set_tuning(15.0F, 25.0F, 1200.0F);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    cursor_range_start(2U);
    {
        float rg[CURSOR_DIR_COUNT], dz[CURSOR_DIR_COUNT], fl[CURSOR_DIR_COUNT];
        run(at(0.0F, 40.0F), 50, &sx, NULL, NULL, NULL);
        CHECK(sx == 0 && cursor_range_state(rg) == 1, "range running: no movement");
        run(at(0.0F, -20.0F), 50, NULL, NULL, NULL, NULL);
        run(at(30.0F, 0.0F), 50, NULL, NULL, NULL, NULL);
        run(at(-10.0F, 0.0F), 50, NULL, NULL, NULL, NULL);
        CHECK(cursor_range_state(rg) == 2 && rg[CURSOR_DIR_RIGHT] == 40.0F && rg[CURSOR_DIR_UP] == 30.0F,
              "range result r=%.1f u=%.1f", (double) rg[CURSOR_DIR_RIGHT], (double) rg[CURSOR_DIR_UP]);
        cursor_get_zones(dz, fl);
        CHECK(fabsf(dz[CURSOR_DIR_RIGHT] - 16.0F) < 0.01F && fabsf(fl[CURSOR_DIR_RIGHT] - 18.0F) < 0.01F &&
              fabsf(dz[CURSOR_DIR_LEFT] - 10.0F) < 0.01F && fabsf(dz[CURSOR_DIR_UP] - 12.0F) < 0.01F &&
              dz[CURSOR_DIR_DOWN] == 15.0F, "zones r %.1f/%.1f l %.1f u %.1f d %.1f", (double) dz[1], (double) fl[1],
              (double) dz[0], (double) dz[2], (double) dz[3]);
        CHECK(cursor_range_state(rg) == 0, "range result reported once");
    }

    /* 24. Analog switched off: a held FSR / bent finger does nothing. */
    cursor_set_analog(false);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 0.0F);
        in.fsr[CURSOR_FSR_LEFT]    = 3000U;
        in.flex[CURSOR_FLEX_INDEX] = 3000U;
        run(in, 50, NULL, NULL, &sw, &r);
        CHECK(r.buttons == 0U && sw == 0, "analog off: want nothing, got 0x%02X wheel %d", r.buttons, sw);
    }

    /* 25. Floating pin (random 900..3300 every sample) is ignored; once it reads steady a real press works.
     * Since Dec 16 (ramps count a quarter, so fast double clicks work) a pin that comes loose may give one short
     * click in its first ~0.1 s, the same as a real press would; after that it must be ignored. */
    cursor_set_analog(true);                             /* re-arms the detector: untrusted until steady */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in     = at(0.0F, 0.0F);
        unsigned    lcg    = 1U;
        int         clicks = 0;
        for (int i = 0; i < 1000; i++)
        {
            lcg = (lcg * 1103515245U) + 12345U;
            in.fsr[CURSOR_FSR_RIGHT] = (uint16_t) (900U + ((lcg >> 16) % 2400U));
            (void) cursor_update(&in, &r);
            clicks += (i >= 20) && (0U != (r.buttons & MOUSE_BTN_RIGHT));
        }
        CHECK(clicks == 0 && (cursor_analog_floating() & 2U), "floating right FSR: want ignored after 0.2 s, got %d pressed samples",
              clicks);
        in.fsr[CURSOR_FSR_RIGHT] = 500U;
        run(in, 200, NULL, NULL, NULL, NULL);
        CHECK(0U == (cursor_analog_floating() & 2U), "steady right FSR: want trusted again");
        in.fsr[CURSOR_FSR_RIGHT] = 3000U;
        run(in, 5, NULL, NULL, NULL, &r);
        CHECK(r.buttons == MOUSE_BTN_RIGHT, "real press after: want RIGHT got 0x%02X", r.buttons);
    }

    /* 26. Safety stop: yaw running away to its 90 deg limit for 1 s stops movement until recentre. */
    cursor_set_x_source(true);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 0.0F);
        in.yaw_rate_dps = -300.0F;                      /* runaway: 300 deg/s for 2 s */
        run(in, 200, NULL, NULL, NULL, NULL);
        CHECK(cursor_safety_stopped(), "yaw pinned 1+ s: want safety stop");
        run(in, 50, &sx, NULL, NULL, NULL);
        CHECK(sx == 0, "after safety stop: want no movement, got %d", sx);
        in.yaw_rate_dps = 0.0F;
        in.yaw_still    = true;                          /* hand at rest 2 s: resumes by itself */
        run(in, 190, NULL, NULL, NULL, NULL);
        CHECK(cursor_safety_stopped(), "1.9 s at rest: still stopped");
        run(in, 15, NULL, NULL, NULL, NULL);
        CHECK(!cursor_safety_stopped() && fabsf(cursor_get_yaw()) < 0.1F, "2 s at rest: resumed, yaw %f",
              (double) cursor_get_yaw());
        in.yaw_still = false;
        in.yaw_rate_dps = 0.0F;
        run(in, NEUTRAL_N, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = -60.0F;                       /* a real 30 deg turn still works */
        run(in, 50, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = 0.0F;
        run(in, 100, &sx, NULL, NULL, NULL);
        CHECK(sx > 300 && !cursor_safety_stopped(), "turn after recentre: got %d", sx);
    }
    cursor_set_x_source(false);

    /* 27. Turn and return leaves 8 deg (gyro scale error): with recentre on, at rest inside the dead zone it eases
     * back to 0, so the next turn starts from the centre; while moving (not still) it is left alone. Off by default
     * (Dec 14): then the 8 deg stay. */
    CHECK(!cursor_yaw_recentre(), "yaw recentre off by default");
    cursor_set_x_source(true);
    cursor_set_tuning(15.0F, 25.0F, 1200.0F);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 0.0F);
        in.yaw_rate_dps = -16.0F;
        run(in, 50, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = 0.0F;
        in.yaw_still = true;
        run(in, 500, NULL, NULL, NULL, NULL);
        CHECK(fabsf(cursor_get_yaw() - 8.0F) < 0.2F, "recentre off: yaw kept at %f", (double) cursor_get_yaw());
    }
    cursor_set_yaw_recentre(true);
    cursor_set_tuning(15.0F, 25.0F, 1200.0F);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 0.0F);
        in.yaw_rate_dps = -16.0F;                       /* 8 deg right */
        run(in, 50, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = 0.0F;
        run(in, 100, NULL, NULL, NULL, NULL);
        CHECK(fabsf(cursor_get_yaw() - 8.0F) < 0.2F, "not still: yaw kept at %f", (double) cursor_get_yaw());
        in.yaw_still = true;
        run(in, 500, &sx, NULL, NULL, NULL);
        CHECK(fabsf(cursor_get_yaw()) < 0.1F && sx == 0, "still: yaw re-centred to %f, moved %d", (double) cursor_get_yaw(), sx);
        in.yaw_still = false;                           /* held turn outside the zone (20 deg) is not touched */
        in.yaw_rate_dps = -40.0F;
        run(in, 50, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = 0.0F;
        in.yaw_still = true;
        run(in, 300, NULL, NULL, NULL, NULL);
        CHECK(fabsf(cursor_get_yaw() - 20.0F) < 0.3F, "held 20 deg turn: kept %f", (double) cursor_get_yaw());
    }
    cursor_set_yaw_recentre(false);
    cursor_set_x_source(false);

    /* 28. Blend (a x roll + (1 - a) x yaw), checked at a = 0.5 with a 5 deg zone: each alone moves; 10 + 10 (each 5
     * after weighting, inside the zone alone) moves together; a held turn fades out (2 s) and turning back afterwards
     * doesn't throw the cursor the other way; fade 0 = plain mix. Default a = 0.85. */
    {
        float fd, a;
        cursor_get_blend(&fd, &a);
        CHECK(fabsf(a - 0.85F) < 1e-6F && fabsf(fd - 2.0F) < 1e-6F, "blend defaults a 0.85 fade 2, got %f %f", (double) a, (double) fd);
    }
    cursor_set_x_source(CURSOR_X_BLEND);
    CHECK(cursor_x_source() == CURSOR_X_BLEND && !cursor_x_is_yaw(), "blend mode selected");
    cursor_set_x_source(7U);
    CHECK(cursor_x_source() == CURSOR_X_BLEND, "bad source ignored");
    cursor_set_tuning(5.0F, 25.0F, 1200.0F);
    cursor_set_blend(2.0F, 0.5F);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        run(at(0.0F, 30.0F), 100, &sx, NULL, NULL, NULL);
        CHECK(sx > 300, "blend: roll 30 alone moves right, got %d", sx);
        run(at(0.0F, 8.0F), 100, &sx, NULL, NULL, NULL);
        CHECK(sx == 0, "blend: roll 8 alone stays inside the zone, got %d", sx);
        cursor_in_t in = at(0.0F, 10.0F);
        in.yaw_rate_dps = -40.0F;                       /* + 10 deg turn right: 20 together */
        run(in, 25, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = 0.0F;
        run(in, 20, &sx, NULL, NULL, NULL);
        CHECK(sx > 0, "blend: roll 10 + turn 10 moves right, got %d", sx);

        cursor_init();
        run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
        in = at(0.0F, 0.0F);
        in.yaw_rate_dps = -120.0F;                      /* quick 30 deg turn right */
        run(in, 25, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = 0.0F;
        run(in, 50, &sx, NULL, NULL, NULL);
        CHECK(sx > 50, "blend: quick turn moves at once, got %d", sx);
        run(in, 1000, NULL, NULL, NULL, NULL);          /* held 10 s */
        run(in, 100, &sx, NULL, NULL, NULL);
        CHECK(sx == 0, "blend: held turn has faded, got %d", sx);
        in.yaw_rate_dps = 120.0F;                       /* back to the start */
        run(in, 25, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = 0.0F;
        run(in, 200, &sx, NULL, NULL, NULL);
        CHECK(sx == 0, "blend: turning back doesn't move left, got %d", sx);

        cursor_set_blend(0.0F, 0.5F);                   /* no fade: held turn keeps going */
        cursor_init();
        run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = -120.0F;
        run(in, 25, NULL, NULL, NULL, NULL);
        in.yaw_rate_dps = 0.0F;
        run(in, 1000, NULL, NULL, NULL, NULL);
        run(in, 100, &sx, NULL, NULL, NULL);
        CHECK(sx > 300, "blend fade 0: held turn still moves, got %d", sx);
        cursor_set_blend(0.2F, 9.0F);                   /* out of range: ignored */
        float fd, rw;
        cursor_get_blend(&fd, &rw);
        CHECK(fd == 0.0F && rw == 0.5F, "blend settings out of range ignored, got %f %f", (double) fd, (double) rw);
        cursor_set_blend(2.0F, 0.85F);
    }
    cursor_set_x_source(CURSOR_X_ROLL);

    /* 29. Speed curve: straight right, half way past the dead zone (15 + 12.5 deg): linear 600, power 1.5 424,
     * squared 300, mix 450 counts/s; left mirrors right; full tilt is max speed in every curve. */
    CHECK(cursor_curve() == CURSOR_CURVE_POW15, "power 1.5 curve by default");
    cursor_set_tuning(15.0F, 25.0F, 1200.0F);
    {
        int const want[4] = {600, 424, 300, 450};
        for (uint32_t c = 0U; c < 4U; c++)
        {
            int sl;
            cursor_set_curve(c);
            cursor_init();
            run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
            run(at(0.0F, 27.5F), 100, &sx, NULL, NULL, NULL);
            run(at(0.0F, -27.5F), 100, &sl, NULL, NULL, NULL);
            CHECK(abs(sx - want[c]) <= 2 && sl == -sx, "curve %u half tilt: want %d, got %d / %d", (unsigned) c, want[c], sx, sl);
            run(at(0.0F, 0.0F), 1, NULL, NULL, NULL, NULL);
            run(at(0.0F, 40.0F), 100, &sx, NULL, NULL, NULL);
            CHECK(abs(sx - 1200) <= 2, "curve %u full tilt: got %d", (unsigned) c, sx);
        }
        cursor_set_curve(9U);
        CHECK(cursor_curve() == CURSOR_CURVE_MIXED, "bad curve ignored");
        cursor_set_curve(CURSOR_CURVE_POW15);
    }

    /* 30. Clutch: held = no movement while the hand tilts; released at 20 deg = that is the new rest (no movement
     * there), and tilting 30 more from it moves. Rest follow: a still hand inside the dead zone (8 deg) moves the
     * rest to it; a held tilt outside (25 deg) never does. */
    cursor_set_x_source(CURSOR_X_ROLL);
    cursor_set_tuning(15.0F, 25.0F, 1200.0F);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        cursor_set_clutch(true);
        run(at(0.0F, 20.0F), 100, &sx, NULL, NULL, NULL);
        CHECK(sx == 0 && cursor_clutch(), "clutch held: still, got %d", sx);
        cursor_set_clutch(false);
        run(at(0.0F, 20.0F), 200, &sx, NULL, NULL, NULL);
        float np, nr;
        (void) cursor_get_neutral(&np, &nr);
        CHECK(sx == 0 && fabsf(nr - 20.0F) < 0.1F, "clutch released: new rest 20, got %f, moved %d", (double) nr, sx);
        run(at(0.0F, 50.0F), 100, &sx, NULL, NULL, NULL);
        CHECK(sx > 300, "tilt from the new rest moves, got %d", sx);

        CHECK(!cursor_rest_follow(), "rest follow off by default");
        cursor_set_rest_follow(true);
        cursor_in_t in = at(0.0F, 28.0F);              /* 8 deg from the rest, inside the zone, still */
        in.yaw_still = true;
        run(in, 1500, &sx, NULL, NULL, NULL);
        (void) cursor_get_neutral(&np, &nr);
        CHECK(sx == 0 && fabsf(nr - 28.0F) < 0.2F, "rest follow inside the zone: rest %f", (double) nr);
        in = at(0.0F, 53.0F);                          /* held 25 deg tilt, still: moves, rest stays */
        in.yaw_still = true;
        run(in, 300, &sx, NULL, NULL, NULL);
        (void) cursor_get_neutral(&np, &nr);
        CHECK(sx > 300 && fabsf(nr - 28.0F) < 0.3F, "held tilt keeps the rest: %f, moved %d", (double) nr, sx);
        cursor_set_rest_follow(false);
    }

    /* 31. Full speed is allowed for up to 10 s (Dec 14; was 4): 6 s at full tilt keeps moving, 11 s stops. */
    cursor_set_x_source(CURSOR_X_ROLL);
    cursor_set_tuning(15.0F, 25.0F, 1200.0F);
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    run(at(0.0F, 60.0F), 600, &sx, NULL, NULL, NULL);
    CHECK(!cursor_safety_stopped() && sx > 7000, "6 s full speed: still moving, %d", sx);
    run(at(0.0F, 60.0F), 500, NULL, NULL, NULL, NULL);
    CHECK(cursor_safety_stopped(), "11 s full speed: safety stop");
    cursor_init();

    /* 32. Fast double / triple click (Dec 16): presses that ramp 0 -> 3000 over 50 ms, held 60 ms, 60 ms apart, must
     * all come through as separate left clicks (the floating-pin guard used to drop the 2nd / 3rd press). */
    cursor_init();
    run(at(0.0F, 0.0F), 100, NULL, NULL, NULL, NULL);    /* inputs read steady: trusted */
    {
        cursor_in_t in    = at(0.0F, 0.0F);
        int         downs = 0;
        bool        was   = false;
        for (int k = 0; k < 3; k++)
        {
            static const uint16_t ramp[] = {600U, 1200U, 1800U, 2400U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U,
                                            2400U, 1800U, 1200U, 600U, 5U, 5U, 5U, 5U, 5U, 5U};
            for (unsigned j = 0U; j < sizeof(ramp) / sizeof(ramp[0]); j++)
            {
                in.fsr[CURSOR_FSR_LEFT] = ramp[j];
                (void) cursor_update(&in, &r);
                bool now = (0U != (r.buttons & MOUSE_BTN_LEFT));
                downs   += (now && !was);
                was      = now;
            }
        }

        CHECK(downs == 3, "triple click with 50 ms ramps: want 3 presses, got %d", downs);
    }

    /* 33. Flex calibration (Dec 16): index rises 1700 -> 2400 with a 0 every 10th sample (removed by the median), middle
     * falls 2400 -> 1700, ring doesn't change (dead sensor). Cursor still and no clicks while it runs. */
    cursor_set_analog(true);
    cursor_init();
    run(at(0.0F, 0.0F), 100, NULL, NULL, NULL, NULL);
    {
        cursor_flex_t fx;
        CHECK(cursor_flex_get(0U, &fx) && !fx.calibrated && fx.enabled && fx.on_above == 2500U,
              "flex defaults before calibration");
        cursor_flex_cal_start();
        uint32_t ph = 0U, left = 0U;
        int      moved = 0, pressed = 0, st1 = 0, st2 = 0;
        for (int i = 0; i < 600; i++)
        {
            bool        bent = (i >= 300);
            cursor_in_t in   = at(0.0F, 40.0F);             /* hand tilted: would move the cursor if not held */
            in.flex[CURSOR_FLEX_INDEX]  = (0 == (i % 10)) ? 0U : (bent ? 2400U : 1700U);
            in.flex[CURSOR_FLEX_MIDDLE] = bent ? 1700U : 2400U;
            in.flex[CURSOR_FLEX_RING]   = 1000U;
            in.fsr[CURSOR_FSR_LEFT]     = bent ? 3000U : 0U; /* a fist presses the FSR too */
            (void) cursor_update(&in, &r);
            moved   += (0 != r.dx) || (0 != r.dy) || (0 != r.wheel);
            pressed += (0U != r.buttons);
            int st  = cursor_flex_cal_state(&ph, &left);
            st1    += (1 == st);
            st2    += (2 == st);
            if (150 == i)
            {
                CHECK(1U == ph && 1490U == left, "flex cal at 1.5 s: want phase 1, 1490 ms left, got %lu %lu",
                      (unsigned long) ph, (unsigned long) left);
            }
        }

        CHECK(0 == moved && 0 == pressed, "flex cal: want cursor still and no clicks, got %d moved %d pressed", moved,
              pressed);
        CHECK(599 == st1, "flex cal: running for 599 samples after the start, got %d", st1);
        CHECK(1 == st2 && 0 == cursor_flex_cal_state(&ph, &left), "flex cal: reports done once, got %d", st2);

        CHECK(cursor_flex_get(0U, &fx) && fx.calibrated && fx.enabled && !fx.invert && fx.straight == 1700U &&
              fx.bent == 2400U && fx.on_above == 2120U && fx.off_below == 1980U && fx.ok_pct == 100U,
              "index: want 1700/2400 -> on 2120 off 1980, 100 %% steady (median removes the 0s); got %u/%u -> %u %u en %d inv %d ok %u", fx.straight,
              fx.bent, fx.on_above, fx.off_below, fx.enabled, fx.invert, fx.ok_pct);
        CHECK(cursor_flex_get(1U, &fx) && fx.enabled && fx.invert && fx.straight == 2400U && fx.bent == 1700U &&
              fx.on_above == (uint16_t) (4095U - 1980U) && fx.off_below == (uint16_t) (4095U - 2120U),
              "middle (falls on bending): want inverted thresholds, got %u %u inv %d", fx.on_above, fx.off_below,
              fx.invert);
        CHECK(cursor_flex_get(2U, &fx) && !fx.enabled, "ring (no swing): want left off");

        /* Calibrated thresholds in use: index at 2200 (> 2120) scrolls up, middle at 1800 (bent for it) scrolls
         * down, ring stays off whatever it reads. */
        cursor_in_t in = at(0.0F, 0.0F);
        in.flex[CURSOR_FLEX_INDEX]  = 1700U;
        in.flex[CURSOR_FLEX_MIDDLE] = 2400U;
        in.flex[CURSOR_FLEX_RING]   = 1000U;
        run(in, 50, NULL, NULL, NULL, NULL);                /* straight: trusted, nothing on */
        in.flex[CURSOR_FLEX_INDEX] = 2200U;
        run(in, 5, NULL, NULL, &sw, NULL);
        CHECK(sw == 1, "index bent past its calibrated threshold: want 1 scroll up, got %d", sw);
        in.flex[CURSOR_FLEX_INDEX] = 1700U;
        run(in, 50, NULL, NULL, NULL, NULL);
        in.flex[CURSOR_FLEX_MIDDLE] = 1800U;
        run(in, 5, NULL, NULL, &sw, NULL);
        CHECK(sw == -1, "middle bent (reading down): want 1 scroll down, got %d", sw);
        in.flex[CURSOR_FLEX_MIDDLE] = 2400U;
        in.flex[CURSOR_FLEX_RING]   = 4000U;
        run(in, 50, NULL, NULL, NULL, &r);
        CHECK(0U == (r.buttons & MOUSE_BTN_BACK), "ring left off: want no back button");
    }

    /* 34. The Dec 16 glove (10k resistor): index 0..10 straight, 40..80 bent with a 0 now and then -> accepted, a
     * small but steady swing. Middle flaps: bent for 40 ms, back at straight for 40 ms (a loose contact) -> off. */
    cursor_init();
    run(at(0.0F, 0.0F), 100, NULL, NULL, NULL, NULL);
    {
        unsigned lcg = 7U;
        cursor_flex_cal_start();
        for (int i = 0; i < 600; i++)
        {
            bool        bent = (i >= 300);
            cursor_in_t in   = at(0.0F, 0.0F);
            lcg = (lcg * 1103515245U) + 12345U;
            unsigned rnd = (lcg >> 16) & 0x7FFFU;
            in.flex[CURSOR_FLEX_INDEX]  = bent ? ((0U == (rnd % 8U)) ? 0U : (uint16_t) (40U + (rnd % 41U)))
                                               : (uint16_t) (rnd % 11U);
            in.flex[CURSOR_FLEX_MIDDLE] = (bent && (0 == ((i / 4) % 2))) ? 2400U : 1700U;
            in.flex[CURSOR_FLEX_RING]   = 1000U;
            (void) cursor_update(&in, &r);
        }

        cursor_flex_t fx;
        (void) cursor_flex_get(0U, &fx);
        CHECK(fx.enabled && !fx.invert && fx.straight <= 10U && fx.bent >= 50U && fx.bent <= 70U && fx.ok_pct >= 90U &&
              fx.on_above > fx.off_below && fx.off_below > fx.straight + 10U && fx.on_above < fx.bent - 10U,
              "low-swing index: want accepted, got straight %u bent %u on %u off %u en %d ok %u", fx.straight, fx.bent,
              fx.on_above, fx.off_below, fx.enabled, fx.ok_pct);
        (void) cursor_flex_get(1U, &fx);
        CHECK(!fx.enabled && fx.ok_pct < 70U, "flapping middle: want off, got en %d ok %u", fx.enabled, fx.ok_pct);

        /* And it scrolls: 60 bent (with an odd 0), 5 straight. */
        cursor_in_t in = at(0.0F, 0.0F);
        in.flex[CURSOR_FLEX_MIDDLE] = 1700U;
        in.flex[CURSOR_FLEX_RING]   = 1000U;
        in.flex[CURSOR_FLEX_INDEX]  = 5U;
        run(in, 50, NULL, NULL, NULL, NULL);
        int steps = 0;
        for (int i = 0; i < 100; i++)
        {
            in.flex[CURSOR_FLEX_INDEX] = (0 == (i % 7)) ? 0U : 60U;
            (void) cursor_update(&in, &r);
            steps += r.wheel;
        }
        CHECK(steps == 10, "low-swing index bent 1 s with dropouts: want 10 scroll steps, got %d", steps);
        in.flex[CURSOR_FLEX_INDEX] = 5U;
        run(in, 50, NULL, NULL, &sw, NULL);
        CHECK(sw <= 1, "low-swing index straight again: want scrolling to stop, got %d more", sw);
    }

    /* Flex Kalman (on from here): a bend reaches the bent threshold ~2 samples later than with the median alone,
     * and noise on a straight finger never scrolls. Defaults: bent > 2500, straight < 2200. */
    cursor_init();
    run(at(0.0F, 0.0F), NEUTRAL_N, NULL, NULL, NULL, NULL);
    {
        /* Fresh index calibration (earlier checks left odd thresholds): 1000 straight, 3000 bent -> on 2200, off 1800. */
        cursor_set_flex_kalman(false);
        cursor_in_t ci = at(0.0F, 0.0F);
        cursor_flex_cal_start();
        for (int i = 0; i < 600; i++)
        {
            for (int f = 0; f < 4; f++) ci.flex[f] = (i >= 300) ? 3000U : 1000U;
            (void) cursor_update(&ci, &r);
        }
        for (int f = 0; f < 4; f++) ci.flex[f] = 1000U;
        run(ci, 60, NULL, NULL, NULL, NULL);
        int first[2] = {-1, -1};
        for (int kf = 0; kf < 2; kf++)
        {
            cursor_set_flex_kalman(0 != kf);
            cursor_in_t in = at(0.0F, 0.0F);
            in.flex[CURSOR_FLEX_INDEX] = 1000U;
            run(in, 60, NULL, NULL, NULL, NULL);
            in.flex[CURSOR_FLEX_INDEX] = 4000U;
            for (int i = 0; i < 20 && first[kf] < 0; i++)
            {
                (void) cursor_update(&in, &r);
                if (r.wheel > 0) first[kf] = i;
            }
            in.flex[CURSOR_FLEX_INDEX] = 1000U;
            run(in, 60, NULL, NULL, NULL, NULL);
        }
        printf("flex step 1000 -> 4000: first scroll at sample %d (median) / %d (median + Kalman)\n", first[0], first[1]);
        CHECK(first[0] >= 0 && first[1] >= first[0] + 1 && first[1] <= first[0] + 3,
              "Kalman delay: want 1-3 samples more than the median alone, got %d vs %d", first[1], first[0]);

        /* Wide steady noise (+-400 counts, what a high-impedance divider picks up): with the median alone the
         * floating-pin guard decides the finger is unconnected and ignores it; with the Kalman the finger stays in
         * use, rests without false scrolls, and a real bend still scrolls. */
        uint32_t fl[2] = {0U, 0U};
        int steps[2] = {0, 0}, bent_steps = 0;
        for (int kf = 0; kf < 2; kf++)
        {
            cursor_set_flex_kalman(0 != kf);
            cursor_in_t in = at(0.0F, 0.0F);
            for (int f = 0; f < 4; f++) in.flex[f] = 1000U;
            unsigned lcg = 7U;
            for (int i = 0; i < 1300; i++)
            {
                lcg = lcg * 1103515245U + 12345U;
                unsigned const base = (kf && (i >= 1000)) ? 3000U : 1400U;   /* Kalman run: bend for the last 3 s */
                in.flex[CURSOR_FLEX_INDEX] = (uint16_t) (base + ((lcg >> 16) % 801U) - 400U);
                (void) cursor_update(&in, &r);
                if (i < 1000) steps[kf] += r.wheel; else bent_steps += r.wheel;
                if (999 == i) fl[kf] = cursor_analog_floating() & 4U;
            }
        }
        printf("index at 1400 +-400 noise: median alone -> %s; median + Kalman -> %s, %d false scrolls in 10 s, "
               "%d scroll steps in a 3 s bend\n", fl[0] ? "ignored as unconnected" : "in use",
               fl[1] ? "ignored as unconnected" : "in use", steps[1], bent_steps);
        CHECK(fl[0] && !fl[1] && 0 == steps[1] && bent_steps >= 20,
              "noisy finger: want median ignored, Kalman in use with no false scroll and scrolling when bent");
    }

    /* Pinch keys: one thumb FSR (FSR-left input) + which flex finger is bent. Calibrate all 4 fingers 1000 -> 3000. */
    cursor_set_press_mode(CURSOR_PRESS_PINCH);
    cursor_init();
    run(at(0.0F, 0.0F), 100, NULL, NULL, NULL, NULL);
    {
        cursor_in_t in = at(0.0F, 0.0F);
        for (int f = 0; f < 4; f++) in.flex[f] = 1000U;
        run(in, 50, NULL, NULL, NULL, NULL);
        cursor_flex_cal_start();
        for (int i = 0; i < 600; i++)
        {
            for (int f = 0; f < 4; f++) in.flex[f] = (i >= 300) ? 3000U : 1000U;
            (void) cursor_update(&in, &r);
        }
        cursor_flex_t fx;
        CHECK(cursor_flex_get(CURSOR_FLEX_LITTLE, &fx) && fx.enabled && fx.bent == 3000U, "little finger calibrated");
        for (int f = 0; f < 4; f++) in.flex[f] = 1000U;
        run(in, 50, NULL, NULL, NULL, NULL);
        uint32_t pf; float ps;
        uint32_t n0 = cursor_pinch_last(&pf, &ps);

        /* Thumb to middle: middle bends (index a little) 100 ms before the thumb press -> right click, no scroll. */
        in.flex[CURSOR_FLEX_MIDDLE] = 2200U;
        in.flex[CURSOR_FLEX_INDEX]  = 1400U;
        run(in, 10, NULL, NULL, &sw, NULL);
        int w1 = sw;
        in.fsr[CURSOR_FSR_LEFT] = 3000U;
        run(in, 30, NULL, NULL, &sw, &r);
        CHECK(0 == w1 + sw && MOUSE_BTN_RIGHT == r.buttons, "thumb+middle: want right held, no scroll; got btn %u wheel %d",
              r.buttons, w1 + sw);
        CHECK(n0 + 1U == cursor_pinch_last(&pf, &ps) && CURSOR_FLEX_MIDDLE == pf, "pinch logged as middle (got %lu)",
              (unsigned long) pf);
        /* Release the thumb, middle stays bent 1 s: blocked, no scroll. */
        in.fsr[CURSOR_FSR_LEFT] = 0U;
        in.flex[CURSOR_FLEX_MIDDLE] = 2800U;
        run(in, 100, NULL, NULL, &sw, &r);
        CHECK(0 == sw && 0U == r.buttons, "middle still bent after a pinch: want nothing, got wheel %d btn %u", sw, r.buttons);
        for (int f = 0; f < 4; f++) in.flex[f] = 1000U;
        run(in, 30, NULL, NULL, NULL, NULL);

        /* Index bent alone 1 s: scroll up starts after the 300 ms hold. */
        in.flex[CURSOR_FLEX_INDEX] = 2800U;
        run(in, 55, NULL, NULL, &sw, NULL);
        CHECK(0 == sw, "index alone, first 0.55 s: want no scroll yet, got %d", sw);
        run(in, 70, NULL, NULL, &sw, NULL);
        CHECK(sw >= 5 && sw <= 8, "index alone, next 0.7 s: want ~6 scroll-up steps, got %d", sw);
        in.flex[CURSOR_FLEX_INDEX] = 1000U;
        run(in, 30, NULL, NULL, NULL, NULL);

        /* Ring bent alone held = back; ring pinch = middle click. */
        in.flex[CURSOR_FLEX_RING] = 2800U;
        run(in, 80, NULL, NULL, NULL, &r);
        CHECK(MOUSE_BTN_BACK == r.buttons, "ring alone 0.8 s: want back, got %u", r.buttons);
        in.flex[CURSOR_FLEX_RING] = 1000U;
        run(in, 60, NULL, NULL, NULL, NULL);
        in.flex[CURSOR_FLEX_RING] = 2000U;
        run(in, 5, NULL, NULL, NULL, NULL);
        in.fsr[CURSOR_FSR_LEFT] = 3000U;
        run(in, 20, NULL, NULL, NULL, &r);
        CHECK(MOUSE_BTN_MIDDLE == r.buttons, "thumb+ring: want middle click, got %u", r.buttons);
        in.fsr[CURSOR_FSR_LEFT] = 0U;
        in.flex[CURSOR_FLEX_RING] = 1000U;
        run(in, 30, NULL, NULL, NULL, &r);
        CHECK(0U == r.buttons, "after ring pinch: want nothing held, got %u", r.buttons);

        /* Thumb to little finger: one double click (down, up, down, up), even if the thumb stays pressed. */
        in.flex[CURSOR_FLEX_LITTLE] = 2200U;
        run(in, 5, NULL, NULL, NULL, NULL);
        in.fsr[CURSOR_FSR_LEFT] = 3000U;
        int edges = 0, downs = 0;
        uint8_t prev = 0U;
        for (int i = 0; i < 50; i++)
        {
            (void) cursor_update(&in, &r);
            edges += (r.buttons != prev);
            downs += ((r.buttons & MOUSE_BTN_LEFT) && !(prev & MOUSE_BTN_LEFT));
            prev = r.buttons;
        }
        CHECK(4 == edges && 2 == downs && 0U == r.buttons, "thumb+little: want one double click, got %d edges %d downs",
              edges, downs);
        in.fsr[CURSOR_FSR_LEFT] = 0U;
        in.flex[CURSOR_FLEX_LITTLE] = 1000U;
        run(in, 30, NULL, NULL, NULL, NULL);

        /* Thumb with no finger bent: left (drag still works), index pinch: left. */
        in.fsr[CURSOR_FSR_LEFT] = 3000U;
        run(in, 20, NULL, NULL, NULL, &r);
        CHECK(MOUSE_BTN_LEFT == r.buttons && CURSOR_PINCH_NO_FINGER == (cursor_pinch_last(&pf, &ps), pf),
              "thumb alone: want left, got %u (finger %lu)", r.buttons, (unsigned long) pf);
        in.fsr[CURSOR_FSR_LEFT] = 0U;
        run(in, 10, NULL, NULL, NULL, NULL);
        in.flex[CURSOR_FLEX_INDEX] = 1900U;
        run(in, 5, NULL, NULL, NULL, NULL);
        in.fsr[CURSOR_FSR_LEFT] = 3000U;
        in.fsr[CURSOR_FSR_RIGHT] = 3000U;                 /* ignored in pinch mode */
        run(in, 20, NULL, NULL, NULL, &r);
        CHECK(MOUSE_BTN_LEFT == r.buttons, "thumb+index: want left only, got %u", r.buttons);

        /* Dec 17 glove: every finger rests at ~40 % of its swing (1800 of 1000..3000) with +-30 jitter, and fingers
         * move together. Pinch = finger rises ~500 over 0.3 s (others follow by ~150), then the thumb presses slowly. */
        cursor_set_flex_kalman(true);
        in.fsr[CURSOR_FSR_LEFT] = 0U;
        in.fsr[CURSOR_FSR_RIGHT] = 0U;
        unsigned lcg = 3U;
        int wrong = 0, scroll_total = 0, back_seen = 0, n_pinch = 0;
        static const uint8_t want_btn[4] = {MOUSE_BTN_LEFT, MOUSE_BTN_RIGHT, MOUSE_BTN_MIDDLE, 0U};
        float lvl[4] = {1800.0F, 1750.0F, 1850.0F, 1820.0F};
        for (int i = 0; i < 800; i++)                   /* the glove settles at its new rest (8 s) */
        {
            for (int f = 0; f < 4; f++)
            {
                lcg = lcg * 1103515245U + 12345U;
                in.flex[f] = (uint16_t) (lvl[f] + (float) ((lcg >> 16) % 61U) - 30.0F);
            }
            (void) cursor_update(&in, &r);
        }
        for (int rep = 0; rep < 12; rep++)
        {
            int const target = rep % 3;                 /* index, middle, ring */
            for (int i = 0; i < 300; i++)               /* 3 s at rest (rest level settles) */
            {
                for (int f = 0; f < 4; f++)
                {
                    lcg = lcg * 1103515245U + 12345U;
                    in.flex[f] = (uint16_t) (lvl[f] + (float) ((lcg >> 16) % 61U) - 30.0F);
                }
                (void) cursor_update(&in, &r);
                scroll_total += r.wheel;
                back_seen |= (0U != (r.buttons & MOUSE_BTN_BACK));
            }
            uint8_t held = 0U;
            for (int i = 0; i < 70; i++)                /* bend 0.3 s, thumb ramps up over 0.2 s, hold 0.2 s */
            {
                float const k = (i < 30) ? ((float) i / 30.0F) : 1.0F;
                for (int f = 0; f < 4; f++)
                {
                    lcg = lcg * 1103515245U + 12345U;
                    float const rise = (f == target) ? 500.0F : 150.0F;
                    in.flex[f] = (uint16_t) (lvl[f] + (k * rise) + (float) ((lcg >> 16) % 61U) - 30.0F);
                }
                in.fsr[CURSOR_FSR_LEFT] = (uint16_t) ((i < 30) ? 0 : ((i < 50) ? (100 * (i - 30)) : 2000));
                (void) cursor_update(&in, &r);
                scroll_total += r.wheel;
                back_seen |= (0U != (r.buttons & MOUSE_BTN_BACK));
                if (i == 65) held = r.buttons;
            }
            n_pinch++;
            wrong += (held != want_btn[target]);
            in.fsr[CURSOR_FSR_LEFT] = 0U;
            for (int f = 0; f < 4; f++) lvl[f] += (float) ((int) (lcg % 41U) - 20);   /* rest drifts a little */
        }
        printf("pinch by movement, fingers resting at ~40 %%: %d of %d wrong, %d scroll steps, back %s\n", wrong, n_pinch,
               scroll_total, back_seen ? "seen" : "never");
        CHECK(0 == wrong && 0 == scroll_total && !back_seen, "pinch by movement: want all right, no scroll / back");

        /* Back to two FSRs: same inputs = left + right. */
        for (int f = 0; f < 4; f++) in.flex[f] = 1000U;
        in.fsr[CURSOR_FSR_LEFT] = 3000U;
        in.fsr[CURSOR_FSR_RIGHT] = 3000U;
        cursor_set_press_mode(CURSOR_PRESS_TWO_FSR);
        run(in, 10, NULL, NULL, NULL, &r);
        CHECK((MOUSE_BTN_LEFT | MOUSE_BTN_RIGHT) == r.buttons, "two-FSR mode: want left+right, got %u", r.buttons);
    }

    printf("%d checks, %d failed\n", checks, failures);

    return failures ? 1 : 0;
}
