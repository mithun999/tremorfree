/* The glove as a Bluetooth mouse (HID over GATT): HID service, Battery service and Device Information service.
 * Attribute table: qe_ble_profile.c (handles 16 to 33), handle names: gatt_db.h.
 *
 * Mouse report (report ID 1, 4 bytes): buttons, dx, dy, wheel.
 *   buttons: bit 0 left, bit 1 right, bit 2 middle, bit 3 back (button 4), bit 4 forward (button 5)
 *   dx, dy:  -127..127 counts, dy positive = down
 *   wheel:   -127..127 steps, positive = scroll up
 *
 * The values a PC reads once when it connects (HID Information, Report Map, Report Reference, PnP ID) and the
 * current report and battery level are kept here, not on the DA14531: their attributes are marked "read
 * indication" (notify_read = 1) and ble_mouse_profile_gatts_cb() answers each read. */
#ifndef BLE_MOUSE_PROFILE_H
#define BLE_MOUSE_PROFILE_H

#include <stdbool.h>
#include <stdint.h>
#include "r_ble_api.h"

/* Call from the GATT server callback for every event. Answers reads of the mouse, battery and device
 * information values. Returns true if the event was one of these reads (nothing else needs to see it). */
bool ble_mouse_profile_gatts_cb(uint16_t type, ble_status_t result, st_ble_gatts_evt_data_t * p_data);

/* True when the connected PC has switched mouse reports on (wrote 0x0001 to the Report CCCD). */
bool ble_mouse_report_enabled(uint16_t conn_hdl);

/* Send one mouse report as a notification. Blocks until the DA14531 has taken it (up to one connection
 * interval). Returns BLE_ERR_INVALID_OPERATION if reports are off. */
ble_status_t ble_mouse_send_report(uint16_t conn_hdl, uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel);

/* Battery level shown by the PC, 0-100 %. Sent as a notification if the PC has switched them on. */
void ble_mouse_set_battery(uint16_t conn_hdl, uint8_t percent);

#endif /* BLE_MOUSE_PROFILE_H */
