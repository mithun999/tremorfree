/* TremorFree IMU service (server side). Pattern follows the Renesas QE-generated services
 * (see rs_ble_SensorServices.c in github.com/renesas/sensor-data-transmission-over-ble). */
#include <string.h>
#include "r_ble_imus.h"

/* IMU Data: Client Characteristic Configuration descriptor (the "notifications on/off" switch). */
static const st_ble_servs_desc_info_t gs_data_cli_cnfg =
{
    .attr_hdl = BLE_IMUS_DATA_CLI_CNFG_DESC_HDL,
    .app_size = sizeof(uint16_t),
    .desc_idx = BLE_IMUS_DATA_CLI_CNFG_IDX,
    .db_size  = BLE_IMUS_DATA_CLI_CNFG_LEN,
    .decode   = (ble_servs_attr_decode_t) decode_uint16_t,
    .encode   = (ble_servs_attr_encode_t) encode_uint16_t,
};

/* The value is passed through as raw bytes (already packed by ble_app.c). */
static ble_status_t decode_imu_data (uint8_t * p_app_value, const st_ble_gatt_value_t * p_gatt_value)
{
    if ((NULL == p_app_value) || (NULL == p_gatt_value) || (NULL == p_gatt_value->p_value) ||
        (p_gatt_value->value_len > BLE_IMUS_DATA_LEN))
    {
        return BLE_ERR_INVALID_DATA;
    }

    memcpy(p_app_value, p_gatt_value->p_value, p_gatt_value->value_len);

    return BLE_SUCCESS;
}

static ble_status_t encode_imu_data (const uint8_t * p_app_value, st_ble_gatt_value_t * p_gatt_value)
{
    if ((NULL == p_app_value) || (NULL == p_gatt_value) || (NULL == p_gatt_value->p_value))
    {
        return BLE_ERR_INVALID_DATA;
    }

    memcpy(p_gatt_value->p_value, p_app_value, BLE_IMUS_DATA_LEN);

    return BLE_SUCCESS;
}

static const st_ble_servs_desc_info_t * gspp_data_descs[] =
{
    &gs_data_cli_cnfg,
};

static const st_ble_servs_char_info_t gs_data_char =
{
    .start_hdl    = BLE_IMUS_DATA_DECL_HDL,
    .end_hdl      = BLE_IMUS_DATA_CLI_CNFG_DESC_HDL,
    .char_idx     = BLE_IMUS_DATA_IDX,
    .app_size     = BLE_IMUS_DATA_LEN,
    .db_size      = BLE_IMUS_DATA_LEN,
    .decode       = (ble_servs_attr_decode_t) decode_imu_data,
    .encode       = (ble_servs_attr_encode_t) encode_imu_data,
    .pp_descs     = gspp_data_descs,
    .num_of_descs = ARRAY_SIZE(gspp_data_descs),
};

static const st_ble_servs_char_info_t * gspp_chars[] =
{
    &gs_data_char,
};

static st_ble_servs_info_t gs_servs_info =
{
    .pp_chars     = gspp_chars,
    .num_of_chars = ARRAY_SIZE(gspp_chars),
};

ble_status_t R_BLE_IMUS_Init (ble_servs_app_cb_t cb)
{
    if (NULL == cb)
    {
        return BLE_ERR_INVALID_PTR;
    }

    gs_servs_info.cb = cb;

    return R_BLE_SERVS_RegisterServer(&gs_servs_info);
}

bool R_BLE_IMUS_NotifyEnabled (uint16_t conn_hdl)
{
    uint16_t cccd = 0U;

    if (BLE_GAP_INVALID_CONN_HDL == conn_hdl)
    {
        return false;
    }

    if (BLE_SUCCESS != R_BLE_SERVS_GetDesc(&gs_data_cli_cnfg, conn_hdl, &cccd))
    {
        return false;
    }

    return 0U != (cccd & BLE_GATTS_CLI_CNFG_NOTIFICATION);
}

ble_status_t R_BLE_IMUS_NotifyData (uint16_t conn_hdl, const uint8_t * p_data, uint16_t len)
{
    if ((NULL == p_data) || (0U == len) || (len > BLE_IMUS_DATA_LEN))
    {
        return BLE_ERR_INVALID_ARG;
    }

    if (!R_BLE_IMUS_NotifyEnabled(conn_hdl))
    {
        return BLE_ERR_INVALID_OPERATION;
    }

    /* The GTL driver copies the bytes into its own message before returning, so a stack copy is fine. */
    uint8_t buf[BLE_IMUS_DATA_LEN];
    memcpy(buf, p_data, len);

    st_ble_gatt_hdl_value_pair_t ntf =
    {
        .attr_hdl        = BLE_IMUS_DATA_VAL_HDL,
        .value.value_len = len,
        .value.p_value   = buf,
    };

    return R_BLE_GATTS_Notification(conn_hdl, &ntf);
}
