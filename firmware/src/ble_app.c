/* Bluetooth LE application layer, based on the QE for BLE generated app_main.c of the Renesas
 * "Sensor data transmission over BLE" FPB-RA6E2 example (FreeRTOS), changed to run without an RTOS
 * from hal_entry()'s main loop. */
#include <stdio.h>
#include <string.h>
#include "ble_app.h"
#include "r_ble_api.h"
#include "rm_ble_abs.h"
#include "rm_ble_abs_api.h"
#include "gatt_db.h"
#include "profile_cmn/r_ble_servs_if.h"
#include "r_ble_gat2s.h"
#include "r_ble_imus.h"
#include "ble_mouse_profile.h"
#include "ble_imu_packet.h"
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "board_time.h"
#include "tf_packet.h"

/* From the GTL driver (r_ble_gtl.c). */
void R_BLE_GTL_UartCallback(uart_callback_args_t * p_args);
extern volatile uint8_t g_ble_gtl_boot_stage;
extern volatile uint8_t g_ble_gtl_boot_last_rx;
extern volatile uint8_t g_ble_gtl_notify_inflight;   /* TremorFree patch in r_ble_gtl.c */
extern volatile bool    g_ble_gtl_notify_nowait;
extern volatile uint32_t g_ble_gtl_notify_done_count;

/* Notifications handed to the DA14531 but not yet sent over the air. Sending without waiting for each one lets
 * the UART transfer of the next overlap with the radio sending the previous; the limit keeps the DA14531's small
 * buffer from overflowing. */
#define BLE_APP_MAX_INFLIGHT   (2U)
/* Mouse reports may use one more slot than raw samples / pongs, so a report never waits behind raw batches.
 * While the glove is a mouse, raw samples and pongs only go when nothing is in flight (imus_send()). */
#define BLE_APP_MAX_INFLIGHT_MOUSE (3U)
/* Finger packets (flex + FSR for games) sit between the two: they may wait behind one mouse report, but never take
 * the last slot, so a mouse report always has room. */
#define BLE_APP_MAX_INFLIGHT_FINGER (2U)
#define BLE_APP_FINGER_HZ_MAX  (50U)
#define BLE_APP_INFLIGHT_STUCK_MS (150U)

/* Some notification completions never arrive (seen on hardware, intermittently: stuck= grows while err= stays 0;
 * one cause fixed in r_ble_gtl.c, a leaked receive buffer when its pending queue was full). When one goes missing
 * the count is cleared and sending carries on at full speed. Only if that happens BLE_APP_STUCK_SLOW_COUNT times
 * within BLE_APP_STUCK_WINDOW_MS do raw samples fall back to waiting for each notification (can't overrun the
 * DA14531), and BLE_APP_SLOW_HOLD_MS later the fast mode is tried again (before fw dec11-ble the slow mode lasted
 * for the whole connection, and each lost completion then stalled the main loop for 5 s).
 * Mouse reports never use the slow mode: they would hold up the main loop. */
#define BLE_APP_STUCK_SLOW_COUNT  (3U)
#define BLE_APP_STUCK_WINDOW_MS   (10000U)
#define BLE_APP_SLOW_HOLD_MS      (15000U)
static bool     g_nowait_ok      = true;
static uint32_t g_slow_since_ms  = 0U;
static uint32_t g_stuck_first_ms = 0U;
static uint32_t g_stuck_count    = 0U;

/* Link encrypted (just paired, or a bonded PC reconnected). A paired PC drops mouse reports sent before this, and
 * the driver keeps the last connection's notification on/off, so the mouse waits for it. */
static bool g_link_encrypted = false;
volatile uint32_t g_ble_restarts = 0U;   /* connections that fell back to the slow mode */

/* GAP / vendor-specific / GATT callbacks, referenced by g_ble_abs0_cfg below. */
void gap_cb(uint16_t type, ble_status_t result, st_ble_evt_data_t * p_data);
void vs_cb(uint16_t type, ble_status_t result, st_ble_vs_evt_data_t * p_data);
void gatts_cb(uint16_t type, ble_status_t result, st_ble_gatts_evt_data_t * p_data);
void gattc_cb(uint16_t type, ble_status_t result, st_ble_gattc_evt_data_t * p_data);

volatile ble_app_state_t g_ble_state        = BLE_APP_STATE_OFF;
volatile int32_t         g_ble_start_err    = -1;
volatile uint32_t        g_ble_packets_sent = 0U;
volatile uint32_t        g_ble_send_errors  = 0U;
volatile uint32_t        g_ble_inflight_resets = 0U;   /* completions that never came (should stay 0) */
volatile uint32_t        g_ble_mouse_reports = 0U;
volatile uint16_t        g_ble_conn_intv     = 0U;      /* connection interval now, 1.25 ms units (6 = 7.5 ms) */
volatile bool            g_ble_raw_on        = true;    /* 42-byte sample stream on Bluetooth (Control: off) */
volatile bool            g_ble_mouse_pkts_on = false;   /* 20-byte mouse packets on IMU Data (Control: on) */
volatile uint8_t         g_ble_finger_hz     = 0U;      /* finger packets per second (Control: CMD_SET byte 3) */
volatile uint32_t        g_ble_pings         = 0U;      /* pings answered */

/* Connection interval: ask for 7.5 ms (the shortest Windows, Linux and phones allow). A PC often keeps its own
 * choice until pairing is done, so ask again then (and when the Control characteristic asks), a few times. */
#define BLE_CONN_INTV_FAST        (6U)       /* 6 x 1.25 ms = 7.5 ms */
#define BLE_CONN_INTV_OK          (12U)      /* 15 ms: fallback upper limit */
#define BLE_CONN_UPD_TRIES        (4U)       /* per connection */
#define BLE_CONN_UPD_DELAY_MS     (500U)
static uint32_t g_conn_upd_due_ms = 0U;      /* 0 = nothing scheduled */
static uint8_t  g_conn_upd_tries  = 0U;

/* Ping waiting for its pong (Control characteristic, answered from ble_app_process()). */
static volatile bool     g_pong_due  = false;
static volatile uint16_t g_pong_id   = 0U;
static volatile uint32_t g_pong_t_rx = 0U;

static volatile bool g_ble_running = false;
static uint16_t      g_conn_hdl    = BLE_GAP_INVALID_CONN_HDL;
static bool          g_mtu_request = false;   /* ask the receiver for a bigger MTU from ble_app_process() */

/***********************************************************************************************************************
 * BLE abstraction instance. This is what the RA Smart Configurator generates in ra_gen/hal_data.c for
 * "GTL BLE Abstraction (rm_ble_abs_gtl)" + "BLE GTL Transport on UART"; it lives here so RASC never overwrites it.
 * The UART is the existing g_uart0 (SCI9, P109 TXD9 / P110 RXD9 on PMOD1, 115200 8N1).
 **********************************************************************************************************************/
ble_abs_instance_ctrl_t   g_ble_abs0_ctrl;
st_ble_dev_addr_t         g_own_ble_address;  /* filled in at run time */

static ble_abs_pairing_parameter_t gs_abs_pairing_param =
{
    .io_capabilitie_local_device = BLE_GAP_IOCAP_NOINPUT_NOOUTPUT,
    .mitm_protection_policy      = BLE_GAP_SEC_MITM_BEST_EFFORT,
    .secure_connection_only      = BLE_GAP_SC_BEST_EFFORT,
    /* Keys for reconnecting without pairing again: our encryption key (legacy pairing), the PC's encryption and
     * identity keys (PCs change their address; the identity key lets the driver recognise them). Bonds are kept
     * in RAM only (BLE_ABS_CFG_ENABLE_SECURE_DATA = 0): after a power cycle, remove the device on the PC and pair
     * again. */
    .local_key_distribute        = BLE_GAP_KEY_DIST_ENCKEY,
    .remote_key_distribute       = BLE_GAP_KEY_DIST_ENCKEY | BLE_GAP_KEY_DIST_IDKEY,
    .maximum_key_size            = 16U,
};

ble_abs_gatt_server_callback_set_t gs_abs_gatts_cb_param[] =
{
    {.gatt_server_callback_function = gatts_cb, .gatt_server_callback_priority = 1U},
    {.gatt_server_callback_function = NULL},
};

ble_abs_gatt_client_callback_set_t gs_abs_gattc_cb_param[] =
{
    {.gatt_client_callback_function = gattc_cb, .gatt_client_callback_priority = 1U},
    {.gatt_client_callback_function = NULL},
};

const ble_abs_cfg_t g_ble_abs0_cfg =
{
    .gap_callback                     = gap_cb,
    .vendor_specific_callback         = vs_cb,
    .p_pairing_parameter              = &gs_abs_pairing_param,
    .p_gatt_server_callback_list      = gs_abs_gatts_cb_param,
    .gatt_server_callback_list_number = 2U,
    .p_gatt_client_callback_list      = gs_abs_gattc_cb_param,
    .gatt_client_callback_list_number = 2U,
    .p_uart_instance                  = &g_uart0,
    .p_spi_instance                   = NULL,
    .p_irq_instance                   = NULL,
    .p_callback                       = NULL,
    .p_context                        = NULL,
    .p_extend                         = NULL,
};

/***********************************************************************************************************************
 * Advertising: flags, "I am a mouse" (appearance + HID and Battery service UUIDs, so PCs list it under mice) and
 * the name "TremorFree", every 100 ms, until something connects. 25 of the 31 bytes allowed.
 **********************************************************************************************************************/
static uint8_t gs_advertising_data[] =
{
    0x02, 0x01, 0x06,                                                         /* Flags: LE general, no BR/EDR */
    0x03, 0x19, 0xC2, 0x03,                                                   /* Appearance: 0x03C2 = mouse */
    0x05, 0x03, 0x12, 0x18, 0x0F, 0x18,                                       /* 16-bit services: HID, Battery */
    0x0B, 0x09, 'T', 'r', 'e', 'm', 'o', 'r', 'F', 'r', 'e', 'e',             /* Complete Local Name */
};

static ble_abs_legacy_advertising_parameter_t g_ble_advertising_parameter =
{
    .p_peer_address             = NULL,
    .slow_advertising_interval  = 0x000000A0,                                 /* 160 x 0.625 ms = 100 ms */
    .slow_advertising_period    = 0x0000,                                     /* advertise until connected */
    .p_advertising_data         = gs_advertising_data,
    .advertising_data_length    = ARRAY_SIZE(gs_advertising_data),
    .advertising_filter_policy  = BLE_ABS_ADVERTISING_FILTER_ALLOW_ANY,
    .advertising_channel_map    = (BLE_GAP_ADV_CH_37 | BLE_GAP_ADV_CH_38 | BLE_GAP_ADV_CH_39),
    .own_bluetooth_address_type = BLE_GAP_ADDR_RAND,
    .own_bluetooth_address      = {0},
};

/* GATT server Prepare Write queue (needed by the GATT server even if nothing uses long writes). */
#define BLE_GATTS_QUEUE_ELEMENTS_SIZE    (14)
#define BLE_GATTS_QUEUE_BUFFER_LEN       (245)
#define BLE_GATTS_QUEUE_NUM              (1)
static st_ble_gatt_queue_elm_t gs_queue_elms[BLE_GATTS_QUEUE_ELEMENTS_SIZE];
static uint8_t                 gs_buffer[BLE_GATTS_QUEUE_BUFFER_LEN];
static st_ble_gatt_pre_queue_t gs_queue[BLE_GATTS_QUEUE_NUM] =
{
    {
        .p_buf_start = gs_buffer,
        .buffer_len  = BLE_GATTS_QUEUE_BUFFER_LEN,
        .p_queue     = gs_queue_elms,
        .queue_size  = BLE_GATTS_QUEUE_ELEMENTS_SIZE,
    }
};

static void ble_log (const char * p_str)
{
    SEGGER_RTT_WriteString(0, p_str);
}

static void start_advertising (void)
{
    fsp_err_t err = RM_BLE_ABS_StartLegacyAdvertising(&g_ble_abs0_ctrl, &g_ble_advertising_parameter);
    if (FSP_SUCCESS == err)
    {
        g_ble_state = BLE_APP_STATE_ADVERTISING;
        ble_log("# BLE advertising as \"" BLE_APP_DEVICE_NAME "\"\r\n");
    }
    else
    {
        char line[64];
        snprintf(line, sizeof(line), "# ERROR BLE advertising start failed (%d)\r\n", (int) err);
        ble_log(line);
    }
}

/***********************************************************************************************************************
 * Callbacks (called from inside R_BLE_Execute()).
 **********************************************************************************************************************/
void gap_cb (uint16_t type, ble_status_t result, st_ble_evt_data_t * p_data)
{
    char line[96];

    switch (type)
    {
        case BLE_GAP_EVENT_STACK_ON:
        {
            /* Ask the DA14531 for its address; advertising starts when it answers (vs_cb). */
            R_BLE_VS_GetBdAddr(BLE_VS_ADDR_AREA_REG, BLE_GAP_ADDR_RAND);
            break;
        }

        case BLE_GAP_EVENT_CONN_IND:
        {
            if (BLE_SUCCESS == result)
            {
                st_ble_gap_conn_evt_t * p_conn = (st_ble_gap_conn_evt_t *) p_data->p_param;
                g_conn_hdl       = p_conn->conn_hdl;
                g_ble_state      = BLE_APP_STATE_CONNECTED;
                g_link_encrypted = false;
                g_mtu_request = true;
                g_ble_conn_intv  = p_conn->conn_intv;
                g_conn_upd_tries = 0U;
                g_ble_raw_on        = true;    /* defaults for each new receiver */
                g_ble_mouse_pkts_on = false;
                g_ble_finger_hz     = 0U;
                g_pong_due          = false;
                snprintf(line, sizeof(line), "# BLE connected (interval %u x 1.25 ms). Waiting for notifications on.\r\n",
                         (unsigned) p_conn->conn_intv);
                ble_log(line);

                /* Ask for a 7.5 ms connection interval now: a report waits on average half an interval for its
                 * connection event, so this is the biggest radio-side latency setting. The receiver may refuse or
                 * choose another value; asked again after pairing (conn_interval_request()). */
                g_conn_upd_due_ms = board_millis() | 1U;
            }
            else
            {
                start_advertising();
            }

            break;
        }

        case BLE_GAP_EVENT_DISCONN_IND:
        {
            st_ble_gap_disconn_evt_t * p_disc = (st_ble_gap_disconn_evt_t *) p_data->p_param;
            snprintf(line, sizeof(line), "# BLE disconnected (reason 0x%02X)\r\n", (unsigned) p_disc->reason);
            ble_log(line);
            g_conn_hdl       = BLE_GAP_INVALID_CONN_HDL;
            g_ble_state      = BLE_APP_STATE_OFF;
            g_link_encrypted = false;   /* becomes ADVERTISING again if the restart works */
            g_ble_conn_intv     = 0U;
            g_conn_upd_due_ms   = 0U;
            g_ble_raw_on        = true;
            g_ble_mouse_pkts_on = false;
            g_ble_finger_hz     = 0U;
            g_pong_due          = false;
            g_ble_gtl_notify_inflight = 0U;
            g_nowait_ok               = true;   /* next connection: try the fast mode again */
            g_stuck_count             = 0U;
            start_advertising();
            break;
        }

        case BLE_GAP_EVENT_CONN_PARAM_UPD_REQ:
        {
            /* Accept whatever the receiver asks for. */
            st_ble_gap_conn_upd_req_evt_t * p_req = (st_ble_gap_conn_upd_req_evt_t *) p_data->p_param;
            st_ble_gap_conn_param_t param =
            {
                .conn_intv_min = p_req->conn_intv_min,
                .conn_intv_max = p_req->conn_intv_max,
                .conn_latency  = p_req->conn_latency,
                .sup_to        = p_req->sup_to,
            };
            R_BLE_GAP_UpdConn(p_req->conn_hdl, BLE_GAP_CONN_UPD_MODE_RSP, BLE_GAP_CONN_UPD_ACCEPT, &param);
            break;
        }

        case BLE_GAP_EVENT_CONN_PARAM_UPD_COMP:
        {
            if (BLE_SUCCESS == result)
            {
                st_ble_gap_conn_upd_evt_t * p_upd = (st_ble_gap_conn_upd_evt_t *) p_data->p_param;
                g_ble_conn_intv = p_upd->conn_intv;
                snprintf(line, sizeof(line), "# BLE connection interval now %u x 1.25 ms = %u.%02u ms (latency %u)\r\n",
                         (unsigned) p_upd->conn_intv, (unsigned) ((p_upd->conn_intv * 125U) / 100U),
                         (unsigned) ((p_upd->conn_intv * 125U) % 100U), (unsigned) p_upd->conn_latency);
                ble_log(line);
            }
            else
            {
                snprintf(line, sizeof(line), "# BLE connection interval change refused (0x%04X), still %u x 1.25 ms\r\n",
                         (unsigned) result, (unsigned) g_ble_conn_intv);
                ble_log(line);
            }

            if (g_ble_conn_intv > BLE_CONN_INTV_FAST)
            {
                g_conn_upd_due_ms = (board_millis() + BLE_CONN_UPD_DELAY_MS) | 1U;   /* try again (limited) */
            }

            break;
        }

        case BLE_GAP_EVENT_PAIRING_REQ:
        {
            /* PCs pair with a mouse; some phones ask too. Accept with "Just Works" (no PIN). Pairing is not
             * needed for IMU streaming. */
            st_ble_gap_pairing_req_evt_t * p_pair_req = (st_ble_gap_pairing_req_evt_t *) p_data->p_param;
            R_BLE_GAP_ReplyPairing(p_pair_req->conn_hdl, BLE_GAP_PAIRING_ACCEPT);
            ble_log("# BLE pairing requested, accepted (Just Works)\r\n");
            break;
        }

        case BLE_GAP_EVENT_PAIRING_COMP:
        {
            snprintf(line, sizeof(line), "# BLE pairing %s (result 0x%04X)\r\n",
                     (BLE_SUCCESS == result) ? "done, bonded" : "FAILED", (unsigned) result);
            ble_log(line);
            g_link_encrypted = (BLE_SUCCESS == result);
            break;
        }

        case BLE_GAP_EVENT_ENC_CHG:
        {
            st_ble_gap_enc_chg_evt_t * p_enc = (st_ble_gap_enc_chg_evt_t *) p_data->p_param;
            snprintf(line, sizeof(line), "# BLE encryption %s (result 0x%04X)\r\n",
                     ((BLE_SUCCESS == result) && (0U != p_enc->enc_status)) ? "on" : "off/failed", (unsigned) result);
            ble_log(line);
            g_link_encrypted = (BLE_SUCCESS == result) && (0U != p_enc->enc_status);
            if (g_link_encrypted && (g_ble_conn_intv > BLE_CONN_INTV_FAST))
            {
                g_conn_upd_tries  = 0U;          /* paired now: PCs often accept a faster interval at this point */
                g_conn_upd_due_ms = (board_millis() + BLE_CONN_UPD_DELAY_MS) | 1U;
            }

            break;
        }

        default:
        {
            break;
        }
    }
}

/* One write to the Control characteristic (commands: ble_app.h). Runs inside R_BLE_Execute(), so it only
 * records what to do; ble_app_process() sends the answers. */
static void control_write (uint8_t const * p, uint16_t len)
{
    char line[96];

    if ((NULL == p) || (0U == len))
    {
        return;
    }

    switch (p[0])
    {
        case BLE_CTRL_CMD_PING:
        {
            if (len >= 3U)
            {
                g_pong_t_rx = board_millis();
                g_pong_id   = (uint16_t) ((uint16_t) p[1] | ((uint16_t) p[2] << 8));
                g_pong_due  = true;     /* a newer ping replaces an unanswered one */
            }

            break;
        }

        case BLE_CTRL_CMD_SET:
        {
            if ((len >= 2U) && (BLE_CTRL_KEEP != p[1]))
            {
                g_ble_raw_on = (0U != p[1]);
            }

            if ((len >= 3U) && (BLE_CTRL_KEEP != p[2]))
            {
                g_ble_mouse_pkts_on = (0U != p[2]);
            }

            if ((len >= 4U) && (BLE_CTRL_KEEP != p[3]))
            {
                g_ble_finger_hz = (uint8_t) ((p[3] > BLE_APP_FINGER_HZ_MAX) ? BLE_APP_FINGER_HZ_MAX : p[3]);
            }

            snprintf(line, sizeof(line), "# BLE control: raw samples %s, mouse packets %s, finger packets %u/s\r\n",
                     g_ble_raw_on ? "on" : "off", g_ble_mouse_pkts_on ? "on" : "off", (unsigned) g_ble_finger_hz);
            ble_log(line);
            break;
        }

        case BLE_CTRL_CMD_FAST:
        {
            g_conn_upd_tries  = 0U;
            g_conn_upd_due_ms = board_millis() | 1U;
            break;
        }

        default:
        {
            ble_app_control_hook(p, len);   /* filter, calibration, cursor, game events: hal_entry.c */
            break;
        }
    }
}

/* Replaced by the application (hal_entry.c). */
__attribute__((weak)) void ble_app_control_hook (uint8_t const * p, uint16_t len)
{
    FSP_PARAMETER_NOT_USED(p);
    FSP_PARAMETER_NOT_USED(len);
}

void gatts_cb (uint16_t type, ble_status_t result, st_ble_gatts_evt_data_t * p_data)
{
    /* Reads of the mouse / battery / device information values are answered here. */
    if (ble_mouse_profile_gatts_cb(type, result, p_data))
    {
        return;
    }

    /* Log when the PC switches mouse reports on or off; Control characteristic commands. */
    if ((BLE_GATTS_EVENT_DB_ACCESS_IND == type) && (NULL != p_data) && (NULL != p_data->p_param))
    {
        st_ble_gatts_db_access_evt_t const * p_evt = (st_ble_gatts_db_access_evt_t const *) p_data->p_param;
        if ((NULL != p_evt->p_params) && (BLE_CTRL_VAL_HDL == p_evt->p_params->attr_hdl) &&
            (BLE_GATTS_OP_CHAR_PEER_WRITE_REQ == p_evt->p_params->db_op))
        {
            control_write(p_evt->p_params->value.p_value, p_evt->p_params->value.value_len);

            return;
        }

        if ((NULL != p_evt->p_params) && (BLE_HIDS_REPORT_CLI_CNFG_DESC_HDL == p_evt->p_params->attr_hdl) &&
            (BLE_GATTS_OP_CHAR_PEER_CLI_CNFG_WRITE_REQ == p_evt->p_params->db_op))
        {
            uint8_t const * v = p_evt->p_params->value.p_value;
            bool on = (NULL != v) && (0U != (v[0] & (uint8_t) BLE_GATTS_CLI_CNFG_NOTIFICATION));
            ble_log(on ? "# BLE mouse reports ON (the PC is using the glove as a mouse)\r\n"
                       : "# BLE mouse reports OFF\r\n");
        }
    }

    R_BLE_SERVS_GattsCb(type, result, p_data);
}

void gattc_cb (uint16_t type, ble_status_t result, st_ble_gattc_evt_data_t * p_data)
{
    /* This board is only a GATT server. */
    FSP_PARAMETER_NOT_USED(type);
    FSP_PARAMETER_NOT_USED(result);
    FSP_PARAMETER_NOT_USED(p_data);
}

void vs_cb (uint16_t type, ble_status_t result, st_ble_vs_evt_data_t * p_data)
{
    R_BLE_SERVS_VsCb(type, result, p_data);

    if (BLE_VS_EVENT_GET_ADDR_COMP == type)
    {
        st_ble_vs_get_bd_addr_comp_evt_t * p_addr = (st_ble_vs_get_bd_addr_comp_evt_t *) p_data->p_param;
        memcpy(g_ble_advertising_parameter.own_bluetooth_address, p_addr->addr.addr, BLE_BD_ADDR_LEN);
        memcpy(&g_own_ble_address, &p_addr->addr, sizeof(g_own_ble_address));

        char line[64];
        uint8_t const * a = p_addr->addr.addr;
        snprintf(line, sizeof(line), "# BLE address %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                 a[5], a[4], a[3], a[2], a[1], a[0]);
        ble_log(line);

        start_advertising();
    }
}

static void gat2s_cb (uint16_t type, ble_status_t result, st_ble_servs_evt_data_t * p_data)
{
    FSP_PARAMETER_NOT_USED(type);
    FSP_PARAMETER_NOT_USED(result);
    FSP_PARAMETER_NOT_USED(p_data);
}

static void imus_cb (uint16_t type, ble_status_t result, st_ble_servs_evt_data_t * p_data)
{
    FSP_PARAMETER_NOT_USED(result);

    if ((BLE_IMUS_EVENT_DATA_CLI_CNFG_WRITE_COMP == type) || (BLE_IMUS_EVENT_DATA_CLI_CNFG_WRITE_REQ == type))
    {
        uint16_t cccd = 0U;
        if ((NULL != p_data) && (NULL != p_data->p_param))
        {
            cccd = *(uint16_t const *) p_data->p_param;
        }

        /* One CCCD write gives two events here (WRITE_REQ, then WRITE_COMP): log only the change, once. */
        bool on = (0U != (cccd & BLE_GATTS_CLI_CNFG_NOTIFICATION));
        if (on && (BLE_APP_STATE_STREAMING != g_ble_state))
        {
            g_ble_state = BLE_APP_STATE_STREAMING;
            ble_log("# BLE notifications ON, streaming IMU data\r\n");
        }
        else if (!on && (BLE_APP_STATE_STREAMING == g_ble_state))
        {
            g_ble_state = BLE_APP_STATE_CONNECTED;
            ble_log("# BLE notifications OFF\r\n");
        }
        else
        {
            /* the second event of the same write */
        }
    }
}

/***********************************************************************************************************************
 * Public functions
 **********************************************************************************************************************/
void ble_app_uart_callback (uart_callback_args_t * p_args)
{
    if (g_ble_running)
    {
        R_BLE_GTL_UartCallback(p_args);
    }
}

static int32_t ble_init (void)
{
    fsp_err_t    err;
    ble_status_t status;

    /* PMOD1 pin 4 (P111) is the RA "ready to receive" (RTS) line to the DA14531: drive it low. */
    R_BSP_PinAccessEnable();
    R_BSP_PinCfg(BLE_CFG_RTS_PIN, (uint32_t) IOPORT_CFG_PORT_DIRECTION_OUTPUT | (uint32_t) IOPORT_CFG_PORT_OUTPUT_LOW);
    R_BSP_PinAccessDisable();

    /* Opens SCI9, resets the DA14531 (P005), sends it the GTL firmware and waits for "device ready". */
    g_ble_running = true;
    err = RM_BLE_ABS_Open(&g_ble_abs0_ctrl, &g_ble_abs0_cfg);
    if (FSP_SUCCESS != err)
    {
        g_ble_running = false;
        (void) R_SCI_UART_Close(&g_uart0_ctrl);
        return (int32_t) err;
    }

    status = R_BLE_GATTS_SetDbInst(NULL);
    if (BLE_SUCCESS == status)
    {
        status = R_BLE_SERVS_Init();
    }

    if (BLE_SUCCESS == status)
    {
        /* Not supported on the DA14531 (GTL): always returns BLE_ERR_UNSUPPORTED (7), since the DA14531 handles
         * long writes itself. Checking it stopped ble_init() here, before the IMU service was registered. */
        (void) R_BLE_GATTS_SetPrepareQueue(gs_queue, BLE_GATTS_QUEUE_NUM);
    }

    if (BLE_SUCCESS == status)
    {
        status = R_BLE_GAT2S_Init(gat2s_cb);
    }

    if (BLE_SUCCESS == status)
    {
        status = R_BLE_IMUS_Init(imus_cb);
    }

    return (int32_t) status;
}

bool ble_app_start (void)
{
    ble_log("# BLE starting: loading the DA14531 over PMOD1 ...\r\n");

    g_ble_start_err = ble_init();

    char line[160];
    if (0 == g_ble_start_err)
    {
        ble_log("# BLE started (DA14531 running the GTL firmware)\r\n");

        return true;
    }

    snprintf(line, sizeof(line), "# ERROR BLE start failed (code %ld, boot stage %u, last byte 0x%02X, boot mode %d)\r\n",
             (long) g_ble_start_err, (unsigned) g_ble_gtl_boot_stage, (unsigned) g_ble_gtl_boot_last_rx,
             (int) BLE_CFG_HOST_BOOT_MODE);
    ble_log(line);

    static const char * const hints[] =
    {
        "#   stage 0: the driver did not get as far as resetting the DA14531 (configuration problem)\r\n",
        "#   stage 1: no answer from the DA14531 bootloader. Is the Pmod fully on PMOD1? Does the Pmod switch match BLE_CFG_HOST_BOOT_MODE? Try the other boot mode.\r\n",
        "#   stage 2: bootloader answered but refused the image size. Try the other boot mode.\r\n",
        "#   stage 3: image size accepted but the image transfer failed.\r\n",
        "#   stage 4: checksum mismatch after sending the image. Check the TX/RX wiring and try again.\r\n",
        "#   stage 5: image loaded but the DA14531 never said it was ready. Try the other boot mode.\r\n",
    };
    if (g_ble_gtl_boot_stage < (sizeof(hints) / sizeof(hints[0])))
    {
        ble_log(hints[g_ble_gtl_boot_stage]);
    }

    ble_log("#   Details: docs/ble-gtl-bringup.md. The sensor keeps printing M lines over RTT.\r\n");
    g_ble_state = BLE_APP_STATE_OFF;

    return false;
}

/* Ask the PC for a 7.5 ms connection interval (scheduled by the GAP callbacks; limited tries per connection).
 * Every other try allows up to 15 ms, in case a PC refuses exactly 7.5 ms. */
static void conn_interval_request (void)
{
    if ((0U == g_conn_upd_due_ms) || (BLE_GAP_INVALID_CONN_HDL == g_conn_hdl) ||
        ((int32_t) (board_millis() - g_conn_upd_due_ms) < 0))
    {
        return;
    }

    g_conn_upd_due_ms = 0U;
    if ((g_conn_upd_tries >= BLE_CONN_UPD_TRIES) ||
        ((0U != g_ble_conn_intv) && (g_ble_conn_intv <= BLE_CONN_INTV_FAST)))
    {
        return;
    }

    uint16_t max = (0U == (g_conn_upd_tries & 1U)) ? BLE_CONN_INTV_FAST : BLE_CONN_INTV_OK;
    g_conn_upd_tries++;

    st_ble_gap_conn_param_t param =
    {
        .conn_intv_min = BLE_CONN_INTV_FAST,
        .conn_intv_max = max,
        .conn_latency  = 0,        /* the board answers every connection event */
        .sup_to        = 400,      /* 400 x 10 ms = 4 s */
    };
    ble_status_t status = R_BLE_GAP_UpdConn(g_conn_hdl, BLE_GAP_CONN_UPD_MODE_REQ, BLE_GAP_CONN_UPD_ACCEPT, &param);

    char line[100];
    snprintf(line, sizeof(line), "# BLE asking for interval %u..%u x 1.25 ms (try %u, now %u): 0x%04X\r\n",
             (unsigned) BLE_CONN_INTV_FAST, (unsigned) max, (unsigned) g_conn_upd_tries, (unsigned) g_ble_conn_intv,
             (unsigned) status);
    ble_log(line);
}

/* Answer the last ping with a pong packet on IMU Data (needs its notifications on). */
static void pong_send (void)
{
    if (!g_pong_due)
    {
        return;
    }

    if (!ble_app_can_send())
    {
        g_pong_due = false;

        return;
    }

    uint16_t mtu = BLE_GATT_DEFAULT_MTU;
    (void) R_BLE_GATT_GetMtu(g_conn_hdl, &mtu);

    tf_pong_pkt_t pong =
    {
        .flags      = (uint8_t) ((ble_app_mouse_ready() ? TF_PONG_FLAG_HID : 0U) |
                                 (g_ble_raw_on ? TF_PONG_FLAG_RAW : 0U) |
                                 (g_ble_mouse_pkts_on ? TF_PONG_FLAG_ECHO : 0U)),
        .ping_id    = g_pong_id,
        .t_rx_ms    = g_pong_t_rx,
        .hold_ms    = (uint16_t) (board_millis() - g_pong_t_rx),
        .conn_intv  = g_ble_conn_intv,
        .mtu        = mtu,
        .mouse_sent = (uint16_t) g_ble_mouse_reports,
    };
    uint8_t bytes[TF_SMALL_LEN];
    (void) tf_pong_pack(&pong, bytes);

    if (ble_app_send(bytes, TF_SMALL_LEN))
    {
        g_pong_due = false;
        g_ble_pings++;
    }
}

void ble_app_process (void)
{
    if (g_ble_running)
    {
        (void) R_BLE_Execute();
        conn_interval_request();

        /* Phones (e.g. nRF Connect on Android) often keep the default MTU 23 = 20-byte notifications, too small
         * for one 42-byte tf_packet. Ask for a bigger one ourselves, once per connection (waits for the answer,
         * normally a few tens of ms). Done here, not in the connect callback, so the driver isn't re-entered. */
        if (g_mtu_request && (BLE_GAP_INVALID_CONN_HDL != g_conn_hdl))
        {
            g_mtu_request = false;
            ble_status_t status = R_BLE_GATTC_ReqExMtu(g_conn_hdl, BLE_ABS_CFG_GATT_MTU_SIZE);
            uint16_t     mtu    = BLE_GATT_DEFAULT_MTU;
            (void) R_BLE_GATT_GetMtu(g_conn_hdl, &mtu);
            char line[100];
            snprintf(line, sizeof(line), "# BLE MTU exchange: status 0x%04X, MTU now %u (%u-byte notifications)\r\n",
                     (unsigned) status, (unsigned) mtu, (unsigned) ((mtu > 3U) ? (mtu - 3U) : 0U));
            ble_log(line);
        }
    }
}

void ble_app_process_late (void)
{
    if (g_ble_running)
    {
        pong_send();
    }
}

bool ble_app_raw_enabled (void)
{
    return g_ble_raw_on;
}

bool ble_app_mouse_pkts_enabled (void)
{
    return g_ble_mouse_pkts_on && ble_app_can_send();
}

bool ble_app_can_send (void)
{
    /* g_ble_state becomes STREAMING when the receiver writes 0x0001 to the CCCD (imus_cb). */
    return g_ble_running && (BLE_APP_STATE_STREAMING == g_ble_state) && (BLE_GAP_INVALID_CONN_HDL != g_conn_hdl);
}

uint32_t ble_app_max_payload (void)
{
    uint16_t mtu = BLE_GATT_DEFAULT_MTU;
    if (BLE_GAP_INVALID_CONN_HDL != g_conn_hdl)
    {
        (void) R_BLE_GATT_GetMtu(g_conn_hdl, &mtu);
    }

    /* A notification carries (MTU - 3) bytes, at most the characteristic length. */
    uint32_t payload = (mtu > 3U) ? (uint32_t) mtu - 3U : 0U;

    return (payload > BLE_IMU_PACKET_MAX_LEN) ? BLE_IMU_PACKET_MAX_LEN : payload;
}

uint32_t ble_app_max_samples_per_packet (void)
{
    uint16_t mtu = BLE_GATT_DEFAULT_MTU;
    if (BLE_GAP_INVALID_CONN_HDL != g_conn_hdl)
    {
        (void) R_BLE_GATT_GetMtu(g_conn_hdl, &mtu);
    }

    /* A notification carries (MTU - 3) bytes. */
    uint32_t payload = (mtu > 3U) ? (uint32_t) mtu - 3U : 0U;
    uint32_t n       = (payload > BLE_IMU_HEADER_LEN) ? (payload - BLE_IMU_HEADER_LEN) / BLE_IMU_SAMPLE_LEN : 0U;

    if (n < 1U)
    {
        n = 1U;
    }

    if (n > BLE_IMU_MAX_SAMPLES_PER_PACKET)
    {
        n = BLE_IMU_MAX_SAMPLES_PER_PACKET;
    }

    return n;
}

/* True if one more notification may be handed to the DA14531 now (shared by IMU data, mouse reports, pongs and the
 * battery level). limit: BLE_APP_MAX_INFLIGHT, or BLE_APP_MAX_INFLIGHT_MOUSE for mouse reports. nowait_only: the
 * caller must not wait for its completion (mouse reports), so the slow mode is never used for it. */
static bool notify_slot_free (uint8_t limit, bool nowait_only)
{
    static uint32_t last_done_count = 0U;
    static uint32_t last_done_ms    = 0U;
    uint32_t        now             = board_millis();

    /* Back to the fast mode a while after falling back to the slow one. */
    if (!g_nowait_ok && ((now - g_slow_since_ms) > BLE_APP_SLOW_HOLD_MS))
    {
        g_nowait_ok   = true;
        g_stuck_count = 0U;
        ble_log("# BLE: trying the fast notification mode again.\r\n");
    }

    g_ble_gtl_notify_nowait = g_nowait_ok || nowait_only;

    /* Stuck = something in flight but no completion at all for BLE_APP_INFLIGHT_STUCK_MS (a slot merely being
     * busy is normal). Then assume one was lost and carry on rather than stop streaming. */
    if ((last_done_count != g_ble_gtl_notify_done_count) || (0U == g_ble_gtl_notify_inflight))
    {
        last_done_count = g_ble_gtl_notify_done_count;
        last_done_ms    = now;
    }
    else if ((now - last_done_ms) > BLE_APP_INFLIGHT_STUCK_MS)
    {
        char line[120];
        g_ble_inflight_resets++;
        last_done_ms              = now;
        g_ble_gtl_notify_inflight = 0U;

        if ((0U == g_stuck_count) || ((now - g_stuck_first_ms) > BLE_APP_STUCK_WINDOW_MS))
        {
            g_stuck_first_ms = now;
            g_stuck_count    = 0U;
        }

        g_stuck_count++;
        if (g_nowait_ok && (g_stuck_count >= BLE_APP_STUCK_SLOW_COUNT))
        {
            g_nowait_ok     = false;
            g_slow_since_ms = now;
            g_ble_restarts++;
            snprintf(line, sizeof(line), "# BLE: %u notification confirmations missing in %u s; raw samples wait for each one for %u s (mouse stays fast).\r\n",
                     (unsigned) g_stuck_count, (unsigned) (BLE_APP_STUCK_WINDOW_MS / 1000U),
                     (unsigned) (BLE_APP_SLOW_HOLD_MS / 1000U));
        }
        else
        {
            snprintf(line, sizeof(line), "# BLE: a notification confirmation went missing (%lu so far); carrying on.\r\n",
                     (unsigned long) g_ble_inflight_resets);
        }

        ble_log(line);
    }
    else
    {
        /* waiting normally */
    }

    return g_ble_gtl_notify_inflight < limit;
}

static bool imus_send (const uint8_t * p_data, uint16_t len, bool mouse)
{
    bool ok;

    if (!ble_app_can_send())
    {
        return false;
    }

    if (mouse)
    {
        ok = notify_slot_free(BLE_APP_MAX_INFLIGHT_MOUSE, true);
    }
    else if (ble_app_mouse_ready() || g_ble_mouse_pkts_on)
    {
        /* The glove is a mouse: raw samples and pongs only use spare capacity (nothing in flight) and never wait
         * for a completion, so they can't hold up mouse reports. Hardware test Dec 11 (Linux, 7.5 ms): with the
         * raw stream sharing the link as before, mouse latency p95 went to 2.6 s. Samples that don't fit are
         * dropped by the queue (g_ble_dropped), never delayed. */
        ok = notify_slot_free(1U, true);
    }
    else
    {
        ok = notify_slot_free(BLE_APP_MAX_INFLIGHT, false);
    }

    if (!ok)
    {
        return false;
    }

    ble_status_t status = R_BLE_IMUS_NotifyData(g_conn_hdl, p_data, len);
    if (BLE_SUCCESS == status)
    {
        g_ble_packets_sent++;

        return true;
    }

    g_ble_send_errors++;

    return false;
}

bool ble_app_send (const uint8_t * p_data, uint16_t len)
{
    return imus_send(p_data, len, false);
}

bool ble_app_send_mouse_pkt (const uint8_t * p_data, uint16_t len)
{
    return imus_send(p_data, len, true);
}

bool ble_app_send_finger (const uint8_t * p_data, uint16_t len)
{
    if (!ble_app_can_send())
    {
        return false;
    }

    /* Never waits for a completion (like mouse reports), and leaves the last slot to the mouse. Without the mouse
     * it shares the normal limit with everything else. */
    bool const mouse = ble_app_mouse_ready() || g_ble_mouse_pkts_on;
    if (!notify_slot_free(mouse ? BLE_APP_MAX_INFLIGHT_FINGER : BLE_APP_MAX_INFLIGHT, mouse))
    {
        return false;
    }

    if (BLE_SUCCESS == R_BLE_IMUS_NotifyData(g_conn_hdl, p_data, len))
    {
        g_ble_packets_sent++;

        return true;
    }

    g_ble_send_errors++;

    return false;
}

bool ble_app_mouse_ready (void)
{
    return g_ble_running && g_link_encrypted && ble_mouse_report_enabled(g_conn_hdl);
}

bool ble_app_mouse_send (uint8_t buttons, int8_t dx, int8_t dy, int8_t wheel)
{
    if (!g_ble_running || (BLE_GAP_INVALID_CONN_HDL == g_conn_hdl) ||
        !notify_slot_free(BLE_APP_MAX_INFLIGHT_MOUSE, true))
    {
        return false;
    }

    if (BLE_SUCCESS == ble_mouse_send_report(g_conn_hdl, buttons, dx, dy, wheel))
    {
        g_ble_mouse_reports++;

        return true;
    }

    return false;
}

void ble_app_set_battery (uint8_t percent)
{
    if (g_ble_running && notify_slot_free(BLE_APP_MAX_INFLIGHT, false))
    {
        ble_mouse_set_battery(g_conn_hdl, percent);
    }
}
