/* GATT attribute table, see qe_ble_profile.h. Handle i is entry [i]. */
#include "qe_ble_profile.h"
#include "gatt_db.h"

static uint16_t qe_uuid_primary_service = 0x2800;
static uint16_t qe_uuid_characteristic  = 0x2803;
static uint16_t qe_uuid_cccd            = 0x2902;
static uint16_t qe_uuid_device_name     = 0x2A00;
static uint16_t qe_uuid_appearance      = 0x2A01;
static uint16_t qe_uuid_ppcp            = 0x2A04;
static uint16_t qe_uuid_service_changed = 0x2A05;
static uint16_t qe_value_gap_service    = 0x1800;
static uint16_t qe_value_gatt_service   = 0x1801;
static uint16_t qe_uuid_report_ref      = 0x2908;
static uint16_t qe_uuid_hid_info        = 0x2A4A;
static uint16_t qe_uuid_hid_report_map  = 0x2A4B;
static uint16_t qe_uuid_hid_ctrl_point  = 0x2A4C;
static uint16_t qe_uuid_hid_report      = 0x2A4D;
static uint16_t qe_uuid_battery_level   = 0x2A19;
static uint16_t qe_uuid_pnp_id          = 0x2A50;
static uint16_t qe_value_hid_service    = 0x1812;
static uint16_t qe_value_bas_service    = 0x180F;
static uint16_t qe_value_dis_service    = 0x180A;

static r_ble_gtl_attr_write_cmd_t qe_write_cmd_cb_array[QE_BLE_PROFILE_NUMBER_OF_ATTRIBUTES];

const attribute_t qe_ble_profile[QE_ATTRIBUTE_HANDLE_PROFILE_END] =
{
    // Profile Declaration
    [0] =
    {
        .handle = 0,
        .encapsulated_attributes = QE_ATTRIBUTE_HANDLE_PROFILE_END - 1,
        .permissions = 0x00,
        .uuid_length = 0x00,
        .value_length = 0x00,
        .notify_write = 0,
        .notify_read = 0,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[0])
    },
    // Service Declaration: GAP Service
    [1] =
    {
        .handle = 1,
        .encapsulated_attributes = 7,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x02,
        .uuid = (uint8_t *)&qe_uuid_primary_service,
        .value = (uint8_t *)&qe_value_gap_service,
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[1])
    },
    // Characteristic Declaration: Device Name
    [2] =
    {
        .handle = 2,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x05,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x0A,0x03,0x00,0x00,0x2A},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[2])
    },
    // Characteristic Value: Device Name
    [3] =
    {
        .handle = 3,
        .encapsulated_attributes = 0,
        .permissions = 0x03,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x80,
        .uuid = (uint8_t *)&qe_uuid_device_name,
        .value = (uint8_t []){'T','r','e','m','o','r','F','r','e','e',[0x7F]=0x00},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[3])
    },
    // Characteristic Declaration: Appearance
    [4] =
    {
        .handle = 4,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x05,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x02,0x05,0x00,0x01,0x2A},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[4])
    },
    // Characteristic Value: Appearance
    [5] =
    {
        .handle = 5,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x02,
        .uuid = (uint8_t *)&qe_uuid_appearance,
        .value = (uint8_t []){0xC2,0x03},        /* 0x03C2 = HID mouse */
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[5])
    },
    // Characteristic Declaration: Peripheral Preferred Connection Parameters
    [6] =
    {
        .handle = 6,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x05,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x02,0x07,0x00,0x04,0x2A},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[6])
    },
    // Characteristic Value: Peripheral Preferred Connection Parameters
    [7] =
    {
        .handle = 7,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x08,
        .uuid = (uint8_t *)&qe_uuid_ppcp,
        /* Preferred: interval 6..12 x 1.25 ms (7.5..15 ms), latency 0, timeout 400 x 10 ms. Low latency for the mouse. */
        .value = (uint8_t []){0x06,0x00,0x0C,0x00,0x00,0x00,0x90,0x01},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[7])
    },
    // Service Declaration: GATT Service
    [8] =
    {
        .handle = 8,
        .encapsulated_attributes = 4,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x02,
        .uuid = (uint8_t *)&qe_uuid_primary_service,
        .value = (uint8_t *)&qe_value_gatt_service,
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[8])
    },
    // Characteristic Declaration: Service Changed
    [9] =
    {
        .handle = 9,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x05,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x20,0x0A,0x00,0x05,0x2A},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[9])
    },
    // Characteristic Value: Service Changed
    [10] =
    {
        .handle = 10,
        .encapsulated_attributes = 0,
        .permissions = 0x00,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x04,
        .uuid = (uint8_t *)&qe_uuid_service_changed,
        .value = (uint8_t []){0x00,0x00,0x00,0x00},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[10])
    },
    // Descriptor: Client Characteristic Configuration
    [11] =
    {
        .handle = 11,
        .encapsulated_attributes = 0,
        .permissions = 0x03,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x02,
        .uuid = (uint8_t *)&qe_uuid_cccd,
        .value = (uint8_t []){0x00,0x00},
        .notify_write = 1,
        .notify_read = 0,
        .read_indication = 1,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[11])
    },
    // Service Declaration: TremorFree IMU Service (6e7f0001-a5c4-4b8e-9c41-3f2d7a1b5c90)
    [12] =
    {
        .handle = 12,
        .encapsulated_attributes = 4,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x10,
        .uuid = (uint8_t *)&qe_uuid_primary_service,
        .value = (uint8_t []){0x90,0x5C,0x1B,0x7A,0x2D,0x3F,0x41,0x9C,0x8E,0x4B,0xC4,0xA5,0x01,0x00,0x7F,0x6E},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[12])
    },
    // Characteristic Declaration: IMU Data (Notify, value handle 14)
    [13] =
    {
        .handle = 13,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x13,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x10,0x0E,0x00,0x90,0x5C,0x1B,0x7A,0x2D,0x3F,0x41,0x9C,0x8E,0x4B,0xC4,0xA5,0x02,0x00,0x7F,0x6E},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[13])
    },
    // Characteristic Value: IMU Data (6e7f0002-a5c4-4b8e-9c41-3f2d7a1b5c90)
    [14] =
    {
        .handle = 14,
        .encapsulated_attributes = 0,
        .permissions = 0x00,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_CUSTOM,
        .value_length = BLE_IMUS_DATA_LEN,
        .uuid = (uint8_t []){0x90,0x5C,0x1B,0x7A,0x2D,0x3F,0x41,0x9C,0x8E,0x4B,0xC4,0xA5,0x02,0x00,0x7F,0x6E},
        .value = (uint8_t [BLE_IMUS_DATA_LEN]){0},
        .notify_write = 1,
        .notify_read = 0,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[14])
    },
    // Descriptor: Client Characteristic Configuration
    [15] =
    {
        .handle = 15,
        .encapsulated_attributes = 0,
        .permissions = 0x03,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x02,
        .uuid = (uint8_t *)&qe_uuid_cccd,
        .value = (uint8_t []){0x00,0x00},
        .notify_write = 1,
        .notify_read = 0,
        .read_indication = 1,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[15])
    },
    // Service Declaration: HID Service (mouse). Values marked notify_read = 1 are answered by the RA (ble_mouse_profile.c)
    [16] =
    {
        .handle = 16,
        .encapsulated_attributes = 11,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x02,
        .uuid = (uint8_t *)&qe_uuid_primary_service,
        .value = (uint8_t *)&qe_value_hid_service,
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[16])
    },
    // Characteristic Declaration: HID Information (Read)
    [17] =
    {
        .handle = 17,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x05,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x02,0x12,0x00,0x4A,0x2A},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[17])
    },
    // Characteristic Value: HID Information
    [18] =
    {
        .handle = 18,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = BLE_HIDS_INFO_LEN,
        .uuid = (uint8_t *)&qe_uuid_hid_info,
        .value = (uint8_t [BLE_HIDS_INFO_LEN]){0},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[18])
    },
    // Characteristic Declaration: Report Map (Read)
    [19] =
    {
        .handle = 19,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x05,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x02,0x14,0x00,0x4B,0x2A},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[19])
    },
    // Characteristic Value: Report Map
    [20] =
    {
        .handle = 20,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = BLE_HIDS_REPORT_MAP_LEN,
        .uuid = (uint8_t *)&qe_uuid_hid_report_map,
        .value = (uint8_t [BLE_HIDS_REPORT_MAP_LEN]){0},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[20])
    },
    // Characteristic Declaration: Report, mouse input (Read, Notify)
    [21] =
    {
        .handle = 21,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x05,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x12,0x16,0x00,0x4D,0x2A},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[21])
    },
    // Characteristic Value: Report
    [22] =
    {
        .handle = 22,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = BLE_HIDS_REPORT_LEN,
        .uuid = (uint8_t *)&qe_uuid_hid_report,
        .value = (uint8_t [BLE_HIDS_REPORT_LEN]){0},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[22])
    },
    // Descriptor: Client Characteristic Configuration (Report)
    [23] =
    {
        .handle = 23,
        .encapsulated_attributes = 0,
        .permissions = 0x03,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x02,
        .uuid = (uint8_t *)&qe_uuid_cccd,
        .value = (uint8_t []){0x00,0x00},
        .notify_write = 1,
        .notify_read = 0,
        .read_indication = 1,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[23])
    },
    // Descriptor: Report Reference (report ID 1, input)
    [24] =
    {
        .handle = 24,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = BLE_HIDS_REPORT_REF_LEN,
        .uuid = (uint8_t *)&qe_uuid_report_ref,
        .value = (uint8_t [BLE_HIDS_REPORT_REF_LEN]){0},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[24])
    },
    // Characteristic Declaration: HID Control Point (Write Without Response)
    [25] =
    {
        .handle = 25,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x05,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x04,0x1A,0x00,0x4C,0x2A},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[25])
    },
    // Characteristic Value: HID Control Point
    [26] =
    {
        .handle = 26,
        .encapsulated_attributes = 0,
        .permissions = 0x02,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = BLE_HIDS_CTRL_POINT_LEN,
        .uuid = (uint8_t *)&qe_uuid_hid_ctrl_point,
        .value = (uint8_t [BLE_HIDS_CTRL_POINT_LEN]){0},
        .notify_write = 1,
        .notify_read = 0,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[26])
    },
    // Service Declaration: Battery Service
    [27] =
    {
        .handle = 27,
        .encapsulated_attributes = 4,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x02,
        .uuid = (uint8_t *)&qe_uuid_primary_service,
        .value = (uint8_t *)&qe_value_bas_service,
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[27])
    },
    // Characteristic Declaration: Battery Level (Read, Notify)
    [28] =
    {
        .handle = 28,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x05,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x12,0x1D,0x00,0x19,0x2A},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[28])
    },
    // Characteristic Value: Battery Level (percent)
    [29] =
    {
        .handle = 29,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = BLE_BAS_LEVEL_LEN,
        .uuid = (uint8_t *)&qe_uuid_battery_level,
        .value = (uint8_t [BLE_BAS_LEVEL_LEN]){0},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[29])
    },
    // Descriptor: Client Characteristic Configuration (Battery Level)
    [30] =
    {
        .handle = 30,
        .encapsulated_attributes = 0,
        .permissions = 0x03,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x02,
        .uuid = (uint8_t *)&qe_uuid_cccd,
        .value = (uint8_t []){0x00,0x00},
        .notify_write = 1,
        .notify_read = 0,
        .read_indication = 1,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[30])
    },
    // Service Declaration: Device Information Service
    [31] =
    {
        .handle = 31,
        .encapsulated_attributes = 3,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x02,
        .uuid = (uint8_t *)&qe_uuid_primary_service,
        .value = (uint8_t *)&qe_value_dis_service,
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[31])
    },
    // Characteristic Declaration: PnP ID (Read)
    [32] =
    {
        .handle = 32,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x05,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x02,0x21,0x00,0x50,0x2A},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[32])
    },
    // Characteristic Value: PnP ID
    [33] =
    {
        .handle = 33,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = BLE_DIS_PNP_ID_LEN,
        .uuid = (uint8_t *)&qe_uuid_pnp_id,
        .value = (uint8_t [BLE_DIS_PNP_ID_LEN]){0},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[33])
    },
    // Service Declaration: TremorFree Control Service (6e7f0003-a5c4-4b8e-9c41-3f2d7a1b5c90)
    [34] =
    {
        .handle = 34,
        .encapsulated_attributes = 3,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x10,
        .uuid = (uint8_t *)&qe_uuid_primary_service,
        .value = (uint8_t []){0x90,0x5C,0x1B,0x7A,0x2D,0x3F,0x41,0x9C,0x8E,0x4B,0xC4,0xA5,0x03,0x00,0x7F,0x6E},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[34])
    },
    // Characteristic Declaration: Control (Write, Write Without Response; value handle 36)
    [35] =
    {
        .handle = 35,
        .encapsulated_attributes = 0,
        .permissions = 0x01,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_ADOPTED,
        .value_length = 0x13,
        .uuid = (uint8_t *)&qe_uuid_characteristic,
        .value = (uint8_t []){0x0C,0x24,0x00,0x90,0x5C,0x1B,0x7A,0x2D,0x3F,0x41,0x9C,0x8E,0x4B,0xC4,0xA5,0x04,0x00,0x7F,0x6E},
        .notify_write = 1,
        .notify_read = 1,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[35])
    },
    // Characteristic Value: Control (6e7f0004-a5c4-4b8e-9c41-3f2d7a1b5c90). Commands: ble_app.c, BLE_CTRL_*
    [36] =
    {
        .handle = 36,
        .encapsulated_attributes = 0,
        .permissions = 0x02,
        .uuid_length = QE_BLE_PROFILE_UUID_SIZE_CUSTOM,
        .value_length = BLE_CTRL_LEN,
        .uuid = (uint8_t []){0x90,0x5C,0x1B,0x7A,0x2D,0x3F,0x41,0x9C,0x8E,0x4B,0xC4,0xA5,0x04,0x00,0x7F,0x6E},
        .value = (uint8_t [BLE_CTRL_LEN]){0},
        .notify_write = 1,
        .notify_read = 0,
        .read_indication = 0,
        .p_write_cmd_cb = &(qe_write_cmd_cb_array[36])
    }
};

_Static_assert(QE_BLE_PROFILE_NUMBER_OF_ATTRIBUTES == QE_ATTRIBUTE_HANDLE_PROFILE_END, "attribute count");
_Static_assert((int) BLE_IMUS_DATA_CLI_CNFG_DESC_HDL == (int) QE_ATTRIBUTE_HANDLE_DESCRIPTOR_IMU_DATA_CLI_CNFG, "gatt_db.h and qe_ble_profile.h disagree");
_Static_assert((int) BLE_HIDS_REPORT_REF_DESC_HDL == (int) QE_ATTRIBUTE_HANDLE_DESCRIPTOR_HID_REPORT_REF, "gatt_db.h and qe_ble_profile.h disagree");
_Static_assert((int) BLE_DIS_PNP_ID_VAL_HDL == (int) QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_DIS_PNP_ID, "gatt_db.h and qe_ble_profile.h disagree");
_Static_assert((int) BLE_CTRL_VAL_HDL == (int) QE_ATTRIBUTE_HANDLE_CHARACTERISTIC_VALUE_CTRL, "gatt_db.h and qe_ble_profile.h disagree");
