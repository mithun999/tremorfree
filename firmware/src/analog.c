#include "hal_data.h"
#include "analog.h"
#include "battery.h"

/* ADC channel of each value, in the order of analog_t. */
#define CH_FLEX_INDEX   (0U)   /* P000 AN000, Arduino A0 */
#define CH_FLEX_MIDDLE  (1U)   /* P001 AN001, Arduino A1 */
#define CH_FLEX_RING    (2U)   /* P002 AN002, Arduino A2 */
#define CH_FLEX_4TH     (4U)   /* P004 AN004, Arduino A3 */
#define CH_FSR_THUMB    (7U)   /* P003 AN007, Arduino A4 */
#define CH_BATTERY      (11U)  /* P013 AN011, Arduino A5 (Dec 17: was the 2nd FSR; before that P014 AN012, PMOD2 pin 10) */

static const uint8_t g_flex_ch[ANALOG_FLEX_COUNT] = {CH_FLEX_INDEX, CH_FLEX_MIDDLE, CH_FLEX_RING, CH_FLEX_4TH};
#define FSR_READ        (1U)   /* only fsr[0] (thumb) is read; fsr[1] stays 0 */
static const uint8_t g_fsr_ch[FSR_READ]           = {CH_FSR_THUMB};

/* Sampling time per channel in ADC clock cycles (PCLKC = 50 MHz): 255 = 5.1 us. Long on purpose, because
 * the flex dividers are high impedance (tens of kOhm). Whole scan of 6 channels + the internal reference: about 45 us. */
#define SAMPLING_STATES (255U)

volatile uint32_t g_adc_timeouts = 0U;   /* watch variable: scans that did not finish */

/* Watch variables (J-Link): raw counts of the last scan. The internal reference (about 1.18 V) reads about
 * 1180 / rail_mv * 4095, so about 1464 on a 3.30 V rail. */
volatile uint16_t g_adc_batt_counts = 0U;
volatile uint16_t g_adc_ref_counts  = 0U;

static uint16_t scan_mask (void)
{
    uint32_t mask = 0U;
    for (uint32_t i = 0U; i < ANALOG_FLEX_COUNT; i++)
    {
        mask |= 1UL << g_flex_ch[i];
    }

    for (uint32_t i = 0U; i < FSR_READ; i++)
    {
        mask |= 1UL << g_fsr_ch[i];
    }

#if ANALOG_BATTERY_ENABLE
    mask |= 1UL << CH_BATTERY;
#endif

    return (uint16_t) mask;
}

void analog_init (void)
{
    R_BSP_MODULE_START(FSP_IP_ADC, 0U);

    R_ADC0->ADCSR   = 0U;                  /* stopped, single scan, software trigger */
    R_ADC0->ADCER   = 0U;                  /* 12-bit, right-justified, no auto-clear */
    R_ADC0->ADADC   = 0U;                  /* no addition/averaging */
    R_ADC0->ADANSA[1] = 0U;

#if ANALOG_BATTERY_ENABLE
    /* A5 (P013) is already an analog pin in the BGK default pin configuration (ra_gen/pin_data.c). */

    /* Internal reference voltage in every scan (converted after the channels), sampled for the longest
     * time: it is what the battery reading is scaled by (battery.c), because the rail itself sags. */
    R_ADC0->ADEXICR = (uint16_t) R_ADC0_ADEXICR_OCSA_Msk;
    R_ADC0->ADSSTRO = (uint8_t) SAMPLING_STATES;
#else
    R_ADC0->ADEXICR = 0U;                  /* no temperature sensor / internal reference */
#endif

    uint16_t mask = scan_mask();
    for (uint32_t ch = 0U; ch < 16U; ch++)
    {
        if (0U != (mask & (1U << ch)))
        {
            R_ADC0->ADSSTR[ch] = (uint8_t) SAMPLING_STATES;
        }
    }

    R_ADC0->ADANSA[0] = mask;
}

bool analog_read (analog_t * p_out)
{
    R_ADC0->ADCSR = (uint16_t) (1U << R_ADC0_ADCSR_ADST_Pos);   /* start one scan */

    /* ADST goes back to 0 when the scan is done. ~50 us expected; give up after ~500 us. */
    uint32_t spins = 0U;
    while (0U != (R_ADC0->ADCSR & (1U << R_ADC0_ADCSR_ADST_Pos)))
    {
        spins++;
        if (spins > (SystemCoreClock / 2000U))
        {
            R_ADC0->ADCSR = 0U;
            g_adc_timeouts++;

            return false;
        }
    }

    for (uint32_t i = 0U; i < ANALOG_FLEX_COUNT; i++)
    {
        p_out->flex[i] = (uint16_t) (R_ADC0->ADDR[g_flex_ch[i]] & 0x0FFFU);
    }

    for (uint32_t i = 0U; i < ANALOG_FSR_COUNT; i++)
    {
        p_out->fsr[i] = (i < FSR_READ) ? (uint16_t) (R_ADC0->ADDR[g_fsr_ch[i]] & 0x0FFFU) : 0U;
    }

#if ANALOG_BATTERY_ENABLE
    uint16_t batt_counts = (uint16_t) (R_ADC0->ADDR[CH_BATTERY] & 0x0FFFU);
    uint16_t ref_counts  = (uint16_t) (R_ADC0->ADOCDR & 0x0FFFU);
    g_adc_batt_counts = batt_counts;
    g_adc_ref_counts  = ref_counts;
    p_out->batt_mv    = battery_cell_mv(batt_counts, ref_counts);   /* 0 = no believable reading */
#else
    p_out->batt_mv = 0U;
#endif

    return true;
}
