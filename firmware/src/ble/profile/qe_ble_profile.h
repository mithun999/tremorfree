/* GATT attribute table for the DA14531 GTL driver (format of QE for BLE "qe_ble_profile.h", v1.02).
 *
 * Written by hand from the Renesas "Sensor data transmission over BLE" FPB-RA6E2 example
 * (github.com/renesas/sensor-data-transmission-over-ble, Clear BSD licence) and reduced to:
 *   GAP service, GATT service, one custom "TremorFree IMU" service with one notify characteristic,
 *   the three services a Bluetooth mouse needs (HID over GATT): HID, Battery and Device Information,
 *   and a custom "TremorFree Control" service with one write characteristic (ping, raw stream on/off).
 * The handle numbers here must match gatt_db.h. */
#ifndef QE_BLE_PROFILE_H
#define QE_BLE_PROFILE_H

#include <stdint.h>

typedef uint8_t (*r_ble_gtl_attr_write_cmd_t )(uint16_t conn_hdl, uint16_t handle, void *p_app_value);

typedef enum qe_attribute_handle
{
    QE_ATTRIBUTE_HANDLE_PROFILE_START = 0,
    QE_ATTRIBUTE_HANDLE_SERVICE_DECL_GAP,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_GAP_DEV_NAME,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_GAP_DEV_NAME,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_GAP_APPEARANCE,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_GAP_APPEARANCE,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_GAP_PER_PREF_CONN_PARAM,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_GAP_PER_PREF_CONN_PARAM,
    QE_ATTRIBUTE_HANDLE_SERVICE_DECL_GAT2,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_GAT2_SERV_CHGED,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_GAT2_SERV_CHGED,
    QE_ATTRIBUTE_HANDLE_DESCRIPTOR_GAT2_SERV_CHGED_CLI_CNFG,
    QE_ATTRIBUTE_HANDLE_SERVICE_DECL_IMU,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_IMU_DATA,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_IMU_DATA,
    QE_ATTRIBUTE_HANDLE_DESCRIPTOR_IMU_DATA_CLI_CNFG,
    QE_ATTRIBUTE_HANDLE_SERVICE_DECL_HID,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_HID_INFO,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_HID_INFO,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_HID_REPORT_MAP,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_HID_REPORT_MAP,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_HID_REPORT,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_HID_REPORT,
    QE_ATTRIBUTE_HANDLE_DESCRIPTOR_HID_REPORT_CLI_CNFG,
    QE_ATTRIBUTE_HANDLE_DESCRIPTOR_HID_REPORT_REF,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_HID_CTRL_POINT,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_HID_CTRL_POINT,
    QE_ATTRIBUTE_HANDLE_SERVICE_DECL_BAS,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_BAS_LEVEL,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_BAS_LEVEL,
    QE_ATTRIBUTE_HANDLE_DESCRIPTOR_BAS_LEVEL_CLI_CNFG,
    QE_ATTRIBUTE_HANDLE_SERVICE_DECL_DIS,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_DIS_PNP_ID,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_DIS_PNP_ID,
    QE_ATTRIBUTE_HANDLE_SERVICE_DECL_CTRL,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_DECL_CTRL,
    QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_CTRL,
    QE_ATTRIBUTE_HANDLE_PROFILE_END
} qe_attribute_handle_t;

typedef struct attribute
{
    uint16_t                     handle;                  /* handle of the attribute */
    uint16_t                     encapsulated_attributes; /* attributes in this service, including itself */
    uint8_t                      permissions;             /* 0x01 read, 0x02 write */
    uint8_t                      uuid_length;             /* 2 (adopted) or 16 (custom) */
    uint16_t                     value_length;            /* maximum length of the value */
    uint8_t                    * uuid;
    uint8_t                    * value;
    uint8_t                      notify_write;
    uint8_t                      notify_read;
    uint8_t                      read_indication;
    r_ble_gtl_attr_write_cmd_t * p_write_cmd_cb;
} attribute_t;

typedef enum advertising_types
{
    ADVERTISING_TYPE_DATA,
    ADVERTISING_TYPE_SCAN_RESPONSE,
    ADVERTISING_TYPE_DATA_EXTENDED,
    ADVERTISING_TYPE_PERIODIC
} advertising_types_t;

typedef struct advertising_pdu
{
    advertising_types_t pdu_type;
    uint16_t            size;
    uint8_t             data[];
} advertising_pdu_t;

extern const attribute_t qe_ble_profile[QE_ATTRIBUTE_HANDLE_PROFILE_END];

#define QE_BLE_PROFILE_UUID_SIZE_ADOPTED        (0x02)
#define QE_BLE_PROFILE_UUID_SIZE_CUSTOM         (0x10)

#define QE_BLE_PROFILE_NUMBER_OF_ATTRIBUTES     (0x0025)

#define QE_BLE_READ_DATA_WHEN_WRITE_RSP_COMP    (1)

#endif /* QE_BLE_PROFILE_H */
