/* TremorFree IMU service (server side), built on the QE "profile_cmn" server layer.
 * One characteristic, "IMU Data", sent as notifications. Packet layout: ble_imu_packet.h. */
#ifndef R_BLE_IMUS_H
#define R_BLE_IMUS_H

#include <stdbool.h>
#include "profile_cmn/r_ble_servs_if.h"
#include "gatt_db.h"

typedef enum
{
    BLE_IMUS_DATA_IDX,
    BLE_IMUS_DATA_CLI_CNFG_IDX,
} e_ble_imus_char_idx_t;

typedef enum
{
    BLE_IMUS_EVENT_DATA_CLI_CNFG_WRITE_REQ  = BLE_SERVS_ATTR_EVENT(BLE_IMUS_DATA_CLI_CNFG_IDX, BLE_SERVS_WRITE_REQ),
    BLE_IMUS_EVENT_DATA_CLI_CNFG_WRITE_COMP = BLE_SERVS_ATTR_EVENT(BLE_IMUS_DATA_CLI_CNFG_IDX, BLE_SERVS_WRITE_COMP),
    BLE_IMUS_EVENT_DATA_CLI_CNFG_READ_REQ   = BLE_SERVS_ATTR_EVENT(BLE_IMUS_DATA_CLI_CNFG_IDX, BLE_SERVS_READ_REQ),
} e_ble_imus_event_t;

ble_status_t R_BLE_IMUS_Init(ble_servs_app_cb_t cb);

/* True when the connected receiver has switched notifications on (wrote 0x0001 to the CCCD). */
bool R_BLE_IMUS_NotifyEnabled(uint16_t conn_hdl);

/* Send len bytes (1..BLE_IMUS_DATA_LEN) as one IMU Data notification. */
ble_status_t R_BLE_IMUS_NotifyData(uint16_t conn_hdl, const uint8_t * p_data, uint16_t len);

#endif /* R_BLE_IMUS_H */
