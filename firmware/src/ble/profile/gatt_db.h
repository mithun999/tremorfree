/* GATT handles for qe_ble_profile.c. Keep both files in step. */
#ifndef GATT_DB_H
#define GATT_DB_H

#include "profile_cmn/r_ble_serv_common.h"
#include "ble_imu_packet.h"

typedef enum
{
    BLE_INVALID_ATTR_HDL                   = 0x0000,
    BLE_GAPS_DECL_HDL                      = 0x0001,
    BLE_GAPS_DEV_NAME_DECL_HDL             = 0x0002,
    BLE_GAPS_DEV_NAME_VAL_HDL              = 0x0003,
    BLE_GAPS_APPEARANCE_DECL_HDL           = 0x0004,
    BLE_GAPS_APPEARANCE_VAL_HDL            = 0x0005,
    BLE_GAPS_PER_PREF_CONN_PARAM_DECL_HDL  = 0x0006,
    BLE_GAPS_PER_PREF_CONN_PARAM_VAL_HDL   = 0x0007,
    BLE_GAT2S_DECL_HDL                     = 0x0008,
    BLE_GAT2S_SERV_CHGED_DECL_HDL          = 0x0009,
    BLE_GAT2S_SERV_CHGED_VAL_HDL           = 0x000A,
    BLE_GAT2S_SERV_CHGED_CLI_CNFG_DESC_HDL = 0x000B,
    BLE_IMUS_DECL_HDL                      = 0x000C,
    BLE_IMUS_DATA_DECL_HDL                 = 0x000D,
    BLE_IMUS_DATA_VAL_HDL                  = 0x000E,
    BLE_IMUS_DATA_CLI_CNFG_DESC_HDL        = 0x000F,
    BLE_HIDS_DECL_HDL                      = 0x0010,
    BLE_HIDS_INFO_DECL_HDL                 = 0x0011,
    BLE_HIDS_INFO_VAL_HDL                  = 0x0012,
    BLE_HIDS_REPORT_MAP_DECL_HDL           = 0x0013,
    BLE_HIDS_REPORT_MAP_VAL_HDL            = 0x0014,
    BLE_HIDS_REPORT_DECL_HDL               = 0x0015,
    BLE_HIDS_REPORT_VAL_HDL                = 0x0016,
    BLE_HIDS_REPORT_CLI_CNFG_DESC_HDL      = 0x0017,
    BLE_HIDS_REPORT_REF_DESC_HDL           = 0x0018,
    BLE_HIDS_CTRL_POINT_DECL_HDL           = 0x0019,
    BLE_HIDS_CTRL_POINT_VAL_HDL            = 0x001A,
    BLE_BAS_DECL_HDL                       = 0x001B,
    BLE_BAS_LEVEL_DECL_HDL                 = 0x001C,
    BLE_BAS_LEVEL_VAL_HDL                  = 0x001D,
    BLE_BAS_LEVEL_CLI_CNFG_DESC_HDL        = 0x001E,
    BLE_DIS_DECL_HDL                       = 0x001F,
    BLE_DIS_PNP_ID_DECL_HDL                = 0x0020,
    BLE_DIS_PNP_ID_VAL_HDL                 = 0x0021,
    BLE_CTRL_DECL_HDL                      = 0x0022,
    BLE_CTRL_CMD_DECL_HDL                  = 0x0023,
    BLE_CTRL_VAL_HDL                       = 0x0024,
} e_ble_attr_hdl_t;

#define BLE_GAPS_DEV_NAME_LEN              (128)
#define BLE_GAPS_APPEARANCE_LEN            (2)
#define BLE_GAPS_PER_PREF_CONN_PARAM_LEN   (8)
#define BLE_GAT2S_SERV_CHGED_LEN           (4)
#define BLE_GAT2S_SERV_CHGED_CLI_CNFG_LEN  (2)
#define BLE_IMUS_DATA_LEN                  (BLE_IMU_PACKET_MAX_LEN)
#define BLE_IMUS_DATA_CLI_CNFG_LEN         (2)
#define BLE_HIDS_INFO_LEN                  (4)
#define BLE_HIDS_REPORT_MAP_LEN            (54)    /* must equal sizeof the report map in ble_mouse_profile.c */
#define BLE_HIDS_REPORT_LEN                (4)     /* buttons, dx, dy, wheel */
#define BLE_HIDS_REPORT_REF_LEN            (2)
#define BLE_HIDS_CTRL_POINT_LEN            (1)
#define BLE_BAS_LEVEL_LEN                  (1)
#define BLE_DIS_PNP_ID_LEN                 (7)
#define BLE_CTRL_LEN                       (20)    /* Control characteristic: one command per write */

#endif /* GATT_DB_H */
