/* Hand-written copy of what the RA Smart Configurator would generate for
 * "GTL BLE Abstraction (rm_ble_abs_gtl)" (FSP 6.6.0 module description), UART transport.
 *
 * Kept in src/ so that RASC regeneration does not touch it. See docs/ble-gtl-bringup.md. */
#ifndef RM_BLE_ABS_GTL_CFG_H_
#define RM_BLE_ABS_GTL_CFG_H_

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_ABS_CFG_RF_CONNECTION_MAXIMUM           (3)
#define BLE_ABS_CFG_GATT_MTU_SIZE                   (247)

#define BLE_ABS_CFG_TIMER_NUMBER_OF_SLOT            (10)
#define BLE_ABS_CFG_PARAM_CHECKING_ENABLE           (BSP_CFG_PARAM_CHECKING_ENABLE)
#define BLE_CFG_RF_CONN_MAX                         (1)
#define BLE_ABS_CFG_TRANSMIT_POWER_INDEX            (34)

/* Security data (bonding keys) is not stored in data flash: no Virtual EEPROM or TinyCrypt needed. */
#define BLE_ABS_CFG_ENABLE_SECURE_DATA              (0)
#define BLE_ABS_CFG_SECURE_DATA_DATAFLASH_BLOCK     (0)
#define BLE_ABS_CFG_NUMBER_BONDING                  (7)

#define RM_BLE_ABS_GTL_TRANSPORT_INTERFACE_UART

#ifdef __cplusplus
}
#endif

#endif /* RM_BLE_ABS_GTL_CFG_H_ */
