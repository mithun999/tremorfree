/* PC checks for firmware/src/battery.c (like check50). From the repo root:
 *   cc -std=c11 -Wall -Wextra -O2 -I firmware/src tests/test_battery.c firmware/src/battery.c -lm -o /tmp/tb && /tmp/tb
 * A = battery_cell_mv, B = battery_percent, C = battery_update (needs B). */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "analog.h"
#include "battery.h"

static int g_checks = 0;
static int g_failed = 0;

static bool check (bool ok, const char * name, const char * detail)
{
    g_checks++;
    if (ok)
    {
        printf(":) %s\n", name);
    }
    else
    {
        g_failed++;
        printf(":( %s\n     %s\n", name, detail);
    }

    return ok;
}

/* ---- A: cell voltage ------------------------------------------------------------------------------------- */

/* The ADC: a pin at pin_mv reads (pin / rail) of 4095. */
static uint16_t adc_counts (double pin_mv, double rail_mv)
{
    long c = lround(pin_mv / rail_mv * 4095.0);

    return (uint16_t) ((c > 4095) ? 4095 : ((c < 0) ? 0 : c));
}

/* One scan of a cell at cell_mv while the 3.3 V rail is really at rail_mv. */
static uint16_t scan (double cell_mv, double rail_mv)
{
    double pin_mv = cell_mv * (double) ANALOG_BATT_DIVIDER_DEN / (double) ANALOG_BATT_DIVIDER_NUM;

    return battery_cell_mv(adc_counts(pin_mv, rail_mv), adc_counts((double) BATTERY_VREF_INT_MV, rail_mv));
}

static bool part_a (void)
{
    char d[200];
    bool all = true;

    if (0U == BATTERY_VREF_INT_MV)
    {
        return check(false, "A0 BATTERY_VREF_INT_MV is filled in (battery.h)",
                     "want the datasheet value in mV, got 0 (part A skipped)");
    }

    static const struct
    {
        double       cell_mv;
        double       rail_mv;
        const char * name;
    } cases[] =
    {
        {4200.0, 3300.0, "A1 full cell (4.20 V), rail 3.30 V"},
        {3700.0, 3300.0, "A1 3.70 V cell, rail 3.30 V"},
        {3500.0, 3150.0, "A2 3.50 V cell, rail sagged to 3.15 V"},
        {3300.0, 2950.0, "A2 3.30 V cell, rail 2.95 V"},
        {3750.0, 3300.0, "A3 3.75 V cell, rail 3.30 V (battery pin reads 2327)"},
        {3070.0, 2700.0, "A3 3.07 V cell, rail 2.70 V (battery pin reads 2328: must not look like 3.75 V)"},
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        uint16_t got = scan(cases[i].cell_mv, cases[i].rail_mv);
        snprintf(d, sizeof(d), "want %.0f mV (+-6), got %u mV", cases[i].cell_mv, (unsigned) got);
        all &= check(fabs((double) got - cases[i].cell_mv) <= 6.0, cases[i].name, d);
    }

    if (!all)
    {
        printf(":| A4 (bad scans) skipped until A1-A3 pass\n");

        return false;
    }

    static const struct
    {
        uint16_t     batt;
        uint16_t     ref;
        const char * name;
    } bad[] =
    {
        {2300U, 0U,    "A4 no reference reading (ref 0 counts) -> 0"},
        {4095U, 1500U, "A4 battery reading clipped at 4095 -> 0"},
        {2000U, 3U,    "A4 nonsense result (ref 3 counts, would be far above 5 V) -> 0"},
    };

    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
    {
        uint16_t got = battery_cell_mv(bad[i].batt, bad[i].ref);
        snprintf(d, sizeof(d), "want 0, got %u", (unsigned) got);
        all &= check(0U == got, bad[i].name, d);
    }

    return all;
}

/* ---- B: voltage -> % ----------------------------------------------------------------------------------- */

static bool part_b (void)
{
    char d[200];
    bool all = true;

    if ((0U == BATTERY_EMPTY_MV) || (0U == BATTERY_FULL_MV))
    {
        return check(false, "B0 BATTERY_EMPTY_MV and BATTERY_FULL_MV are filled in (battery.h)",
                     "want your 0 % and 100 % voltages in mV, got 0 (parts B and C skipped)");
    }

    snprintf(d, sizeof(d), "want empty 2900..3300 mV and full 4000..4250 mV, got %u and %u",
             (unsigned) BATTERY_EMPTY_MV, (unsigned) BATTERY_FULL_MV);
    all &= check((BATTERY_EMPTY_MV >= 2900U) && (BATTERY_EMPTY_MV <= 3300U) && (BATTERY_FULL_MV >= 4000U) &&
                 (BATTERY_FULL_MV <= 4250U), "B1 empty and full voltages are believable", d);

    uint8_t e0 = battery_percent((uint16_t) BATTERY_EMPTY_MV);
    uint8_t e1 = battery_percent((uint16_t) (BATTERY_EMPTY_MV - 100U));
    uint8_t e2 = battery_percent(0U);
    snprintf(d, sizeof(d), "want 0 / 0 / 0, got %u / %u / %u", e0, e1, e2);
    all &= check((0U == e0) && (0U == e1) && (0U == e2), "B2 empty, 100 mV below empty, and 0 mV -> 0 %", d);

    uint8_t f0 = battery_percent((uint16_t) BATTERY_FULL_MV);
    uint8_t f1 = battery_percent((uint16_t) (BATTERY_FULL_MV + 100U));
    uint8_t f2 = battery_percent(UINT16_MAX);
    snprintf(d, sizeof(d), "want 100 / 100 / 100, got %u / %u / %u", f0, f1, f2);
    all &= check((100U == f0) && (100U == f1) && (100U == f2), "B3 full, 100 mV above full, and 65535 mV -> 100 %", d);

    if (!all)
    {
        printf(":| B4-B6 (shape of the curve) skipped until B1-B3 pass\n");

        return false;
    }

    bool     mono = true;
    bool     jump = true;
    uint32_t bad_mono = 0U, bad_jump = 0U;
    for (uint32_t v = 0U; v < UINT16_MAX; v++)
    {
        uint8_t a = battery_percent((uint16_t) v);
        uint8_t b = battery_percent((uint16_t) (v + 1U));
        if (mono && ((b < a) || (b > 100U)))
        {
            mono     = false;
            bad_mono = v;
        }

        if (jump && (b > a + 1U))
        {
            jump     = false;
            bad_jump = v;
        }
    }

    snprintf(d, sizeof(d), "%u mV -> %u %%, but %u mV -> %u %%", (unsigned) bad_mono,
             battery_percent((uint16_t) bad_mono), (unsigned) (bad_mono + 1U),
             battery_percent((uint16_t) (bad_mono + 1U)));
    all &= check(mono, "B4 more voltage never shows less %, and never above 100 %", d);

    snprintf(d, sizeof(d), "%u mV -> %u %%, but %u mV -> %u %%", (unsigned) bad_jump,
             battery_percent((uint16_t) bad_jump), (unsigned) (bad_jump + 1U),
             battery_percent((uint16_t) (bad_jump + 1U)));
    all &= check(jump, "B5 1 mV more never adds more than 1 %", d);

    uint16_t mid = (uint16_t) ((BATTERY_EMPTY_MV + BATTERY_FULL_MV) / 2U);
    uint8_t  pm  = battery_percent(mid);
    snprintf(d, sizeof(d), "want <= 40 %% at %u mV (halfway), got %u %%", (unsigned) mid, pm);
    all &= check(pm <= 40U, "B6 not a straight line: halfway between empty and full is well under half charge", d);

    return all;
}

/* ---- C: the % shown on the PC -------------------------------------------------------------------------- */

static uint32_t g_rng = 12345U;

/* ADC noise: a whole number of mV in -amp..+amp. */
static int noise_mv (int amp)
{
    g_rng = (g_rng * 1664525U) + 1013904223U;

    return (int) ((g_rng >> 8) % (uint32_t) ((2 * amp) + 1)) - amp;
}

#define NOISE_MV    (15)

static uint8_t feed (double mv)
{
    return battery_update((uint16_t) lround(mv + noise_mv(NOISE_MV)));
}

static int diff (uint8_t a, uint8_t b)
{
    return (int) a - (int) b;
}

static void part_c (void)
{
    char d[200];

    battery_reset();
    uint8_t got  = battery_update(3800U);
    uint8_t want = battery_percent(3800U);
    snprintf(d, sizeof(d), "want %u %%, got %u %%", want, got);
    if (!check(got == want, "C1 first call after reset shows that voltage's % at once", d))
    {
        printf(":| C2-C7 skipped until C1 passes\n");

        return;
    }

    battery_reset();
    uint8_t none = battery_update(0U);
    for (int i = 0; i < 10; i++)
    {
        got = battery_update(3800U);
    }

    uint8_t after = battery_update(0U);
    snprintf(d, sizeof(d), "want 0 before any reading and %u after, got %u and %u", got, none, after);
    check((0U == none) && (after == got), "C2 0 mV = no reading: 0 % before the first reading, else unchanged", d);

    battery_reset();
    uint8_t ref = battery_percent(3750U);
    uint8_t prev = battery_update(3750U);
    int     worst = 0, changes = 0;
    for (int i = 0; i < 600; i++)
    {
        uint8_t o = feed(3750.0);
        if (abs(diff(o, ref)) > abs(worst))
        {
            worst = diff(o, ref);
        }

        changes += (o != prev) ? 1 : 0;
        prev     = o;
    }

    snprintf(d, sizeof(d), "steady 3.75 V +-%d mV for 10 min: want within +-2 %% of %u and <= 2 changes, got off by %d, %d changes",
             NOISE_MV, ref, worst, changes);
    check((abs(worst) <= 2) && (changes <= 2), "C3 noise doesn't make the % flicker", d);

    battery_reset();
    (void) battery_update(3900U);
    for (int i = 0; i < 60; i++)
    {
        (void) feed(3900.0);
    }

    ref = battery_percent(3700U);
    uint8_t lowest = 100U;
    for (int i = 0; i < 120; i++)
    {
        got    = feed(3700.0);
        lowest = (got < lowest) ? got : lowest;
    }

    snprintf(d, sizeof(d), "3.90 -> 3.70 V: want %u %% +-2 after 2 min and never below %d, got %u (lowest %u)", ref,
             (int) ref - 2, got, lowest);
    check((abs(diff(got, ref)) <= 2) && ((int) lowest >= (int) ref - 2), "C4 a real drop shows within 2 minutes", d);

    battery_reset();
    uint8_t start = battery_update(3600U);
    uint8_t highest = start;
    for (int i = 0; i < 240; i++)
    {
        got     = feed((i < 60) ? 3600.0 : 4100.0);
        highest = (got > highest) ? got : highest;
    }

    snprintf(d, sizeof(d), "3.60 V, then 4.10 V for 3 min (charged while on): want never above %u %%, got up to %u",
             start, highest);
    check(highest <= start, "C5 a rising voltage never raises the % (it refreshes at the next power-on)", d);

    battery_reset();
    prev = battery_update(4100U);
    int rises = 0, first_rise = -1;
    for (int i = 1; i <= 10800; i++)
    {
        uint8_t o = feed(4100.0 - (800.0 * i / 10800.0));
        if (o > prev)
        {
            rises++;
            first_rise = (first_rise < 0) ? i : first_rise;
        }

        prev = o;
    }

    ref = battery_percent(3300U);
    snprintf(d, sizeof(d), "4.10 -> 3.30 V over 3 h, +-%d mV noise: want no rises and %u %% +-2 at the end, got %d rises "
             "(first at %d s) and %u", NOISE_MV, ref, rises, first_rise, prev);
    check((0 == rises) && (abs(diff(prev, ref)) <= 2), "C6 while discharging the % never goes up", d);

    battery_reset();
    got  = battery_update(4000U);
    want = battery_percent(4000U);
    snprintf(d, sizeof(d), "after 3 h near 3.30 V, reset, then 4.00 V: want %u %%, got %u", want, got);
    check(got == want, "C7 reset forgets the history", d);
}

int main (void)
{
    printf("Part A: battery_cell_mv\n");
    (void) part_a();
    printf("Part B: battery_percent\n");
    bool b = part_b();
    printf("Part C: battery_update\n");
    if (b)
    {
        part_c();
    }
    else
    {
        printf(":| part C skipped until part B passes (it compares against your curve)\n");
    }

    printf("\n%d checks, %d failed\n", g_checks, g_failed);

    return (0 == g_failed) ? 0 : 1;
}
