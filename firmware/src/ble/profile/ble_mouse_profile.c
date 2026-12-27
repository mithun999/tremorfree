/* The glove as a Bluetooth mouse (HID over GATT). See ble_mouse_profile.h. */
#include <string.h>
#include "ble_mouse_profile.h"
#include "gatt_db.h"
#include "r_ble_gtl.h"

/* HID report descriptor: one mouse with 5 buttons, X, Y and a wheel (USB HID 1.11, Generic Desktop page). */
static const uint8_t gs_report_map[] =
{
    0x05, 0x01,       /* Usage Page (Generic Desktop) */
    0x09, 0x02,       /* Usage (Mouse) */
    0xA1, 0x01,       /* Collection (Application) */
    0x85, 0x01,       /*   Report ID (1) */
    0x09, 0x01,       /*   Usage (Pointer) */
    0xA1, 0x00,       /*   Collection (Physical) */
    0x05, 0x09,       /*     Usage Page (Button) */
    0x19, 0x01,       /*     Usage Minimum (button 1) */
    0x29, 0x05,       /*     Usage Maximum (button 5) */
    0x15, 0x00,       /*     Logical Minimum (0) */
    0x25, 0x01,       /*     Logical Maximum (1) */
    0x95, 0x05,       /*     Report Count (5) */
    0x75, 0x01,       /*     Report Size (1 bit) */
    0x81, 0x02,       /*     Input (Data, Variable, Absolute): the 5 buttons */
    0x95, 0x01,       /*     Report Count (1) */
    0x75, 0x03,       /*     Report Size (3 bits) */
    0x81, 0x01,       /*     Input (Constant): padding to a whole byte */
    0x05, 0x01,       /*     Usage Page (Generic Desktop) */
    0x09, 0x30,       /*     Usage (X) */
    0x09, 0x31,       /*     Usage (Y) */
    0x09, 0x38,       /*     Usage (Wheel) */
    0x15, 0x81,       /*     Logical Minimum (-127) */
    0x25, 0x7F,       /*     Logical Maximum (127) */
    0x75, 0x08,       /*     Report Size (8 bits) */
    0x95, 0x03,       /*     Report Count (3) */
    0x81, 0x06,       /*     Input (Data, Variable, Relative): dx, dy, wheel */
    0xC0,             /*   End Collection */
    0xC0,             /* End Collection */
};

_Static_assert(sizeof(gs_report_map) == BLE_HIDS_REPORT_MAP_LEN, "update BLE_HIDS_REPORT_MAP_LEN in gatt_db.h");

/* HID Information: HID spec 1.11, no country code, flags = normally connectable (bit 1), no remote wake. */
static const uint8_t gs_hid_info[BLE_HIDS_INFO_LEN] = {0x11, 0x01, 0x00, 0x02};

/* Report Reference of the one input report: report ID 1, type 1 = input. */
static const uint8_t gs_report_ref[BLE_HIDS_REPORT_REF_LEN] = {0x01, 0x01};

/* PnP ID: vendor ID source 2 (USB-IF), vendor 0x1209 (pid.codes, for open projects), product 0x0001
 * (pid.codes test ID), version 1.00. Little-endian. */
static const uint8_t gs_pnp_id[BLE_DIS_PNP_ID_LEN] = {0x02, 0x09, 0x12, 0x01, 0x00, 0x00, 0x01};

/* Last report sent (a PC may also read it) and the battery level. */
static uint8_t gs_report[BLE_HIDS_REPORT_LEN] = {0};
static uint8_t gs_battery[BLE_BAS_LEVEL_LEN]  = {100};

/* Answer one read with len bytes from p. */
static void read_reply (uint16_t conn_hdl, uint16_t attr_hdl, const uint8_t * p, uint16_t len)
{
    uint8_t buf[BLE_HIDS_REPORT_MAP_LEN];   /* largest value */
    memcpy(buf, p, len);

    st_ble_gatt_value_t value = {.value_len = len, .p_value = buf};
    (void) R_BLE_GTL_GATTS_ReadCfm(conn_hdl, attr_hdl, &value);
}

bool ble_mouse_profile_gatts_cb (uint16_t type, ble_status_t result, st_ble_gatts_evt_data_t * p_data)
{
    FSP_PARAMETER_NOT_USED(result);

    if ((BLE_GATTS_EVENT_DB_ACCESS_IND != type) || (NULL == p_data) || (NULL == p_data->p_param))
    {
        return false;
    }

    st_ble_gatts_db_access_evt_t const * p_evt = (st_ble_gatts_db_access_evt_t const *) p_data->p_param;
    if ((NULL == p_evt->p_params) || (BLE_GATTS_OP_CHAR_PEER_READ_REQ != p_evt->p_params->db_op))
    {
        return false;
    }

    uint16_t conn_hdl = p_data->conn_hdl;
    uint16_t attr_hdl = p_evt->p_params->attr_hdl;

    switch (attr_hdl)
    {
        case BLE_HIDS_INFO_VAL_HDL:
        {
            read_reply(conn_hdl, attr_hdl, gs_hid_info, sizeof(gs_hid_info));
            break;
        }

        case BLE_HIDS_REPORT_MAP_VAL_HDL:
        {
            read_reply(conn_hdl, attr_hdl, gs_report_map, sizeof(gs_report_map));
            break;
        }

        case BLE_HIDS_REPORT_VAL_HDL:
        {
            read_reply(conn_hdl, attr_hdl, gs_report, sizeof(gs_report));
            break;
        }

        case BLE_HIDS_REPORT_REF_DESC_HDL:
        {
            read_reply(conn_hdl, attr_hdl, gs_report_ref, sizeof(gs_report_ref));
            break;
        }

        case BLE_BAS_LEVEL_VAL_HDL:
        {
            read_reply(conn_hdl, attr_hdl, gs_battery, sizeof(gs_battery));
            break;
        }

        case BLE_DIS_PNP_ID_VAL_HDL:
        {
            read_reply(conn_hdl, attr_hdl, gs_pnp_id, sizeof(gs_pnp_id));
            break;
        }

        default:
        {
            return false;
        }
    }

    return true;
}

/* True if the CCCD at cccd_hdl has notifications switched on. */
static bool notify_on (uint16_t conn_hdl, uint16_t cccd_hdl)
{
    if (BLE_GAP_INVALID_CONN_HDL == conn_hdl)
    {
        return false;
    }

    uint16_t            cccd  = 0U;   /* the driver stores it as a uint16_t */
    st_ble_gatt_value_t value = {.value_len = sizeof(cccd), .p_value = (uint8_t *) &cccd};
    if (BLE_SUCCESS != R_BLE_GATTS_GetAttr(conn_hdl, cccd_hdl, &value))
    {
        return false;
    }

    return 0U != (cccd & BLE_GATTS_CLI_CNFG_NOTIFICATION);
}

bool ble_mouse_report_enabled (uint16_t conn_hdl)
{
    return notify_on(conn_hdl, BLE_HIDS_REPORT_CLI_CNFG_DESC_HDL);
}

ble_status_t ble_mouse_send_report (uint16_t conn_hdl, uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel)
{
    gs_report[0] = buttons;
    gs_report[1] = (uint8_t) dx;
    gs_report[2] = (uint8_t) dy;
    gs_report[3] = (uint8_t) wheel;

    if (!ble_mouse_report_enabled(conn_hdl))
    {
        return BLE_ERR_INVALID_OPERATION;
    }

    uint8_t buf[BLE_HIDS_REPORT_LEN];
    memcpy(buf, gs_report, sizeof(buf));

    st_ble_gatt_hdl_value_pair_t ntf =
    {
        .attr_hdl        = BLE_HIDS_REPORT_VAL_HDL,
        .value.value_len = sizeof(buf),
        .value.p_value   = buf,
    };

    return R_BLE_GATTS_Notification(conn_hdl, &ntf);
}

void ble_mouse_set_battery (uint16_t conn_hdl, uint8_t percent)
{
    if (percent > 100U)
    {
        percent = 100U;
    }

    if (gs_battery[0] == percent)
    {
        return;
    }

    gs_battery[0] = percent;

    if (notify_on(conn_hdl, BLE_BAS_LEVEL_CLI_CNFG_DESC_HDL))
    {
        uint8_t                      buf[BLE_BAS_LEVEL_LEN] = {percent};
        st_ble_gatt_hdl_value_pair_t ntf                    =
        {
            .attr_hdl        = BLE_BAS_LEVEL_VAL_HDL,
            .value.value_len = sizeof(buf),
            .value.p_value   = buf,
        };
        (void) R_BLE_GATTS_Notification(conn_hdl, &ntf);
    }
}
