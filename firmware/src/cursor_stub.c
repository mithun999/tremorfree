/* PLACEHOLDER cursor mapping, only so the pipeline can be tested end to end before the real one arrives.
 * The teammate's src/cursor.c replaces it: these functions are weak, so a cursor.c that defines
 * cursor_init / cursor_reset / cursor_update wins and this file then does nothing. See cursor.h.
 *
 * What it does (deliberately minimal): pitch/roll outside a 6 deg dead zone move the cursor at a speed
 * proportional to the extra angle; FSR above a threshold = left/right button held. No scroll, no back,
 * no debounce, no drag logic - those are in the real cursor.c. */
#include "cursor.h"

#define STUB_DEAD_ZONE_DEG   (6.0f)
#define STUB_GAIN            (0.5f)    /* counts per 10 ms per degree beyond the dead zone */
#define STUB_FSR_PRESS       (500U)    /* raw ADC */

static float g_rem_x = 0.0f;
static float g_rem_y = 0.0f;

static float stub_axis (float deg)
{
    if (deg > STUB_DEAD_ZONE_DEG)
    {
        return (deg - STUB_DEAD_ZONE_DEG) * STUB_GAIN;
    }

    if (deg < -STUB_DEAD_ZONE_DEG)
    {
        return (deg + STUB_DEAD_ZONE_DEG) * STUB_GAIN;
    }

    return 0.0f;
}

static int8_t stub_take (float * p_rem, float v)
{
    float t = *p_rem + v;
    if (t > 127.0f)
    {
        t = 127.0f;
    }

    if (t < -127.0f)
    {
        t = -127.0f;
    }

    int8_t n = (int8_t) t;             /* truncates towards 0; the rest carries to the next sample */
    *p_rem = t - (float) n;

    return n;
}

__attribute__((weak)) void cursor_init (void)
{
    cursor_reset();
}

__attribute__((weak)) void cursor_reset (void)
{
    g_rem_x = 0.0f;
    g_rem_y = 0.0f;
}

__attribute__((weak)) bool cursor_update (cursor_in_t const * p_in, mouse_report_t * p_out)
{
    static uint8_t prev_buttons = 0U;

    p_out->buttons = 0U;
    p_out->dx      = 0;
    p_out->dy      = 0;
    p_out->wheel   = 0;

    if (p_in->imu_valid)
    {
        p_out->dx = stub_take(&g_rem_x, stub_axis(p_in->roll_deg));
        p_out->dy = stub_take(&g_rem_y, -stub_axis(p_in->pitch_deg));   /* tilt up = cursor up */
    }

    if (p_in->analog_valid)
    {
        if (p_in->fsr[CURSOR_FSR_LEFT] > STUB_FSR_PRESS)
        {
            p_out->buttons |= MOUSE_BTN_LEFT;
        }

        if (p_in->fsr[CURSOR_FSR_RIGHT] > STUB_FSR_PRESS)
        {
            p_out->buttons |= MOUSE_BTN_RIGHT;
        }
    }

    bool changed = (0 != p_out->dx) || (0 != p_out->dy) || (p_out->buttons != prev_buttons);
    prev_buttons = p_out->buttons;

    return changed;
}

/* The placeholder has fixed settings. */
__attribute__((weak)) void cursor_set_tuning (float dead_zone_deg, float full_tilt_deg, float max_speed)
{
    (void) dead_zone_deg;
    (void) full_tilt_deg;
    (void) max_speed;
}

__attribute__((weak)) void cursor_set_gains (float left, float right, float up, float down)
{
    (void) left;
    (void) right;
    (void) up;
    (void) down;
}

__attribute__((weak)) void cursor_get_gains (float out[CURSOR_DIR_COUNT])
{
    for (uint32_t i = 0U; i < CURSOR_DIR_COUNT; i++)
    {
        out[i] = 1.0f;
    }
}

__attribute__((weak)) bool cursor_get_neutral (float * p_pitch_deg, float * p_roll_deg)
{
    *p_pitch_deg = 0.0f;
    *p_roll_deg  = 0.0f;

    return true;
}

__attribute__((weak)) float cursor_get_yaw (void)
{
    return 0.0f;
}

__attribute__((weak)) void cursor_set_zone (uint32_t dir, float dead_zone_deg, float full_tilt_deg)
{
    (void) dir;
    (void) dead_zone_deg;
    (void) full_tilt_deg;
}

__attribute__((weak)) void cursor_get_zones (float dz[CURSOR_DIR_COUNT], float full[CURSOR_DIR_COUNT])
{
    for (uint32_t i = 0U; i < CURSOR_DIR_COUNT; i++)
    {
        dz[i]   = STUB_DEAD_ZONE_DEG;
        full[i] = 0.0f;
    }
}

__attribute__((weak)) void cursor_set_x_source (uint32_t src)
{
    (void) src;
}

__attribute__((weak)) float cursor_get_side (void)
{
    return 0.0f;
}

__attribute__((weak)) void cursor_set_clutch (bool held)
{
    (void) held;
}

__attribute__((weak)) bool cursor_clutch (void)
{
    return false;
}

__attribute__((weak)) void cursor_set_rest_follow (bool on)
{
    (void) on;
}

__attribute__((weak)) bool cursor_rest_follow (void)
{
    return false;
}

__attribute__((weak)) void cursor_set_yaw_recentre (bool on)
{
    (void) on;
}

__attribute__((weak)) bool cursor_yaw_recentre (void)
{
    return false;
}

__attribute__((weak)) void cursor_set_curve (uint32_t curve)
{
    (void) curve;
}

__attribute__((weak)) uint32_t cursor_curve (void)
{
    return CURSOR_CURVE_POW15;
}

__attribute__((weak)) uint32_t cursor_x_source (void)
{
    return CURSOR_X_ROLL;
}

__attribute__((weak)) void cursor_set_blend (float fade_s, float roll_weight)
{
    (void) fade_s;
    (void) roll_weight;
}

__attribute__((weak)) void cursor_get_blend (float * p_fade_s, float * p_roll_weight)
{
    *p_fade_s      = 0.0f;
    *p_roll_weight = 0.0f;
}

__attribute__((weak)) void cursor_set_invert_y (bool invert)
{
    (void) invert;
}

__attribute__((weak)) bool cursor_invert_y (void)
{
    return false;
}

__attribute__((weak)) bool cursor_safety_stopped (void)
{
    return false;
}

__attribute__((weak)) void cursor_set_analog (bool on)
{
    (void) on;
}

__attribute__((weak)) bool cursor_analog_on (void)
{
    return false;
}

__attribute__((weak)) uint32_t cursor_analog_floating (void)
{
    return 0U;
}

__attribute__((weak)) bool cursor_x_is_yaw (void)
{
    return false;
}

__attribute__((weak)) void cursor_range_start (uint32_t seconds)
{
    (void) seconds;
}

__attribute__((weak)) int cursor_range_state (float range[CURSOR_DIR_COUNT])
{
    for (uint32_t i = 0U; i < CURSOR_DIR_COUNT; i++)
    {
        range[i] = 0.0f;
    }

    return 0;
}
