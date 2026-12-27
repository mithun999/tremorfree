/* Flex sensors, FSRs and battery voltage on the RA6E2 12-bit ADC (ADC0).
 *
 * Driven straight from the registers (no RASC "r_adc" stack), so configuration.xml does not change.
 * A0..A5 are already in analog mode in ra_gen/pin_data.c (BGK-RA6E2 default pin configuration).
 * Final glove (Dec 17): ONE FSR, on the thumb (A4); the A5 input that the second FSR used now reads the battery,
 * so the old PMOD2 pin 10 (P014) battery wiring is no longer used.
 *
 *   value        board pin            MCU pin  ADC channel   wiring
 *   flex index   Arduino A0           P000     AN000         sensor 3.3 V -> pin, fixed R pin -> GND
 *   flex middle  Arduino A1           P001     AN001         (values and why:
 *   flex ring    Arduino A2           P002     AN002          hardware/README.md)
 *   flex 4th     Arduino A3           P004     AN004
 *   FSR thumb    Arduino A4           P003     AN007         FSR 3.3 V -> pin, 10k pin -> GND   (fsr[0])
 *   battery      Arduino A5           P013     AN011         battery+ -> 10k -> pin -> 10k -> GND
 *   (fsr[1], the old second FSR, is not read any more and is always 0)
 *
 * All values are raw counts 0..4095 (0 V .. 3.3 V), except the battery: mV of the cell, measured against the
 * chip's internal reference so a sagging 3.3 V rail doesn't matter (battery.c).
 * A pin with nothing connected floats and reads random values. */
#ifndef ANALOG_H_
#define ANALOG_H_

#include <stdbool.h>
#include <stdint.h>

/* 1 = measure the battery on Arduino A5 (P013). Set to 0 while the divider is not wired, so batt_mv is 0. */
#ifndef ANALOG_BATTERY_ENABLE
#define ANALOG_BATTERY_ENABLE    (1)
#endif

/* Battery divider ratio: battery voltage = pin voltage * (R_top + R_bottom) / R_bottom. 10k/10k = 2.
 * (10k, not 100k: the ADC needs a low source resistance to sample correctly.) */
#define ANALOG_BATT_DIVIDER_NUM  (2U)
#define ANALOG_BATT_DIVIDER_DEN  (1U)

#define ANALOG_FLEX_COUNT        (4U)
#define ANALOG_FSR_COUNT         (2U)

typedef struct st_analog
{
    uint16_t flex[ANALOG_FLEX_COUNT];  /* index, middle, ring, 4th finger */
    uint16_t fsr[ANALOG_FSR_COUNT];    /* thumb (A4), unused (always 0; kept so packets keep their layout) */
    uint16_t batt_mv;                  /* cell mV; 0 = no believable reading, or ANALOG_BATTERY_ENABLE is 0 */
} analog_t;

/* Power up the ADC and set it up. Call once at start-up. */
void analog_init(void);

/* Convert all channels once (about 50 us, waits). Returns false if the ADC did not finish (values not updated). */
bool analog_read(analog_t * p_out);

#endif /* ANALOG_H_ */
