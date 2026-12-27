/* Hand-written copy of what the RA Smart Configurator would generate for the
 * "DA14531 GTL Driver Layer" (r_ble_gtl, Renesas.DA14xxx pack for FSP 6.6.0), set up for the
 * US159-DA14531EVZ Pmod plugged into PMOD1 of the BGK-RA6E2 (QuickConnect kit).
 *
 * Kept in src/ so that RASC regeneration does not touch it. See docs/ble-gtl-bringup.md. */
#ifndef R_BLE_CFG_H_
#define R_BLE_CFG_H_

#ifdef __cplusplus
extern "C" {
#endif

#define DA14531_DEVICE      (1)
#define DA14535_DEVICE      (2)

#define BLE_CFG_DA14xxx_DEVICE  (DA14531_DEVICE)

#define BLE_CFG_DA1453x_DEVICE (DA14531_DEVICE)

/* PMOD1 pin 8 (RESET) is P005 on the BGK-RA6E2 ("PMOD1_RESET" in configuration.xml, output high by
 * default). The Pmod inverts it, so from the RA side the DA14531 reset is active low. */
#define BLE_CFG_RESET_PIN                   (BSP_IO_PORT_00_PIN_05)
#define BLE_CFG_RESET_POLARITY              (00)

/* PMOD1 pin 4 (RSPCKA in the default SPI/UART jumper setting) is P111. It is the RA "RTS" line to the
 * DA14531. The driver only toggles it when DA14531 sleep is enabled (it is not), so ble_app.c simply
 * drives it low ("ready to receive") before the DA14531 is started. */
#define BLE_CFG_RTS_PIN                     (BSP_IO_PORT_01_PIN_11)

/* How the RA loads the GTL firmware into the DA14531 RAM at every power-up:
 *   1 = 1-wire UART boot. Set the small switch on the Pmod to ON (the Pmod then joins TX and RX
 *       through its own 1 kohm resistor, so no external resistor is needed).
 *   2 = 2-wire UART boot through the bootloader in the Pmod's SPI flash. Set the Pmod switch to OFF.
 * If the RTT log shows "BLE start failed" with one setting, flip both the switch and this number. */
#ifndef BLE_CFG_HOST_BOOT_MODE
#define BLE_CFG_HOST_BOOT_MODE              (1)
#endif

/* Only used with the SPI transport, which is not used here. */
#define BLE_CFG_DREADY_PIN                  (BSP_IO_PORT_04_PIN_02)

#if (2 == BLE_CFG_HOST_BOOT_MODE) && (1 == BLE_CFG_DA1453x_DEVICE)

#define DA1453x_GTL_UART_RX_PIN     1
#define DA1453x_GTL_UART_TX_PIN     0
#define DA1453x_GTL_POR_PIN         9

#else

#define DA1453x_GTL_UART_RX_PIN     5
#define DA1453x_GTL_UART_TX_PIN     6
#define DA1453x_GTL_POR_PIN         0

#endif

/* Module-level settings (normally placed in common_data.h by the configurator). */
#define BLE_CFG_DEVICE_ROLE                (0x0A)  /* R_BLE_GTL_PERIPHERAL_ROLE */
#define BLE_DA1453x_SLEEP_FLOW_CONTROL     (0)     /* DA14531 sleep disabled */
#define R_BLE_GTL_SIGNED_IMAGE             (0)

#ifdef __cplusplus
}
#endif

#endif /* R_BLE_CFG_H_ */
