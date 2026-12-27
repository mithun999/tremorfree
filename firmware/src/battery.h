/* Battery % for the glove: cell voltage from one ADC scan, voltage -> %, and the % shown on the PC.
 * Pure C, so it builds on a PC: tests/test_battery.c. */
#ifndef BATTERY_H_
#define BATTERY_H_

#include <stdint.h>

/* RA6E2 datasheet: the internal reference voltage, typical value, in mV. */
#define BATTERY_VREF_INT_MV 1180

/* The cell voltage shown as 0 % and as 100 %, in mV. */
#define BATTERY_EMPTY_MV       3100
#define BATTERY_FULL_MV        4200

/* Cell voltage in mV from one scan. batt_counts: the battery divider pin (AN011, Arduino A5); ref_counts: the internal
 * reference. Both 0..4095, from the same scan. Returns 0 if the scan can't give a believable voltage. */
uint16_t battery_cell_mv(uint16_t batt_counts, uint16_t ref_counts);

/* Charge in % (0..100) of a cell at cell_mv. */
uint8_t battery_percent(uint16_t cell_mv);

/* Forget the history: the next battery_update() counts as the first. */
void battery_reset(void);

/* Call once a second with battery_cell_mv()'s result (0 = no reading this time). Returns the % to show. */
uint8_t battery_update(uint16_t cell_mv);

#endif /* BATTERY_H_ */
