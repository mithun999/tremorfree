/* Battery percentage from the cell voltage. See battery.h. */
#include <stdbool.h>
#include "battery.h"
#include "analog.h"    /* ANALOG_BATT_DIVIDER_NUM / _DEN */

uint16_t battery_cell_mv (uint16_t batt_counts, uint16_t ref_counts)
{
    /* Cell voltage from the two ADC counts. */
    if (ref_counts == 0 || batt_counts == 4095) return 0;
    uint32_t battery_mv = (uint32_t) (ANALOG_BATT_DIVIDER_NUM*batt_counts*BATTERY_VREF_INT_MV/(ref_counts*ANALOG_BATT_DIVIDER_DEN));
    if (battery_mv > 5000) return 0;
    return (uint16_t) battery_mv;
}

/* Discharge curve: generic 18650 rested voltage, bottom point at 3.10 V.
 * g_curve_mv[i] is the cell voltage at g_curve_pct[i] % charge. */
#define CURVE_POINTS    (11U)

static const uint16_t g_curve_mv[CURVE_POINTS] =
{
    BATTERY_EMPTY_MV, 3490U, 3610U, 3670U, 3710U, 3740U, 3780U, 3830U, 3960U, 4080U, BATTERY_FULL_MV
};

static const uint8_t g_curve_pct[CURVE_POINTS] =
{
    0U, 10U, 20U, 30U, 40U, 50U, 60U, 70U, 80U, 90U, 100U
};

uint8_t battery_percent (uint16_t cell_mv)
{
    /* Linear interpolation on the discharge curve. */

    if (cell_mv<BATTERY_EMPTY_MV) return g_curve_pct[0];
    else if (cell_mv>=BATTERY_FULL_MV) return g_curve_pct[CURVE_POINTS-1];
    for (uint8_t i = 0; i < CURVE_POINTS-1; i++)
    {
        if (cell_mv < g_curve_mv[i+1])
        {
            return (uint8_t) (g_curve_pct[i]+(g_curve_pct[i+1]-g_curve_pct[i])*(cell_mv-g_curve_mv[i])/(g_curve_mv[i+1]-g_curve_mv[i]));
        }
    }
    return 0U;



}

/* State kept between battery_update() calls (file scope, so battery_reset() can clear it). */
#define AVG_READINGS    (60U)          /* readings per average: one a second -> one new average a minute */

static bool     g_have_reading = false;  /* false until the first valid reading after a reset */
static uint8_t  g_shown_pct    = 0U;     /* the % currently shown (what every call returns) */
static uint32_t g_sum_mv       = 0U;     /* sum of the readings in the current average */
static uint32_t g_count        = 0U;     /* how many readings are in g_sum_mv */

void battery_reset (void)
{
    g_have_reading = false;
    g_shown_pct = 0U;
    g_sum_mv = 0U;
    g_count = 0U;
}


uint8_t battery_update (uint16_t cell_mv)
{       
    if (!g_have_reading) g_shown_pct = battery_percent(cell_mv);
    if (cell_mv!=0) 
    {
        g_have_reading = true;
        g_sum_mv+=cell_mv;
        g_count++;
    }
    if (g_count >= AVG_READINGS)
    {
        uint8_t b =  battery_percent((uint16_t) (g_sum_mv/g_count));
        if (b<= g_shown_pct) g_shown_pct = b;
        g_count = 0U;
        g_sum_mv = 0U;
    }
    return g_shown_pct;
}
