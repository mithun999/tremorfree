/* Data flash storage for session_log.c: the RA6E2's 4 KB data flash (0x08000000) as 64 blocks of 64 bytes, one record
 * per block. Uses Renesas' r_flash_hp driver (src/fsp_flash, copied from FSP so no RASC change is needed) in
 * blocking mode: no flash interrupt, and the CPU keeps running from code flash (and taking interrupts, so the
 * 100 Hz tick goes on) while the data flash is erased / written. Called from the main loop only.
 * Timing (RA6E2 data sheet, typical): erase one 64-byte block ~ 0.4-3 ms, write 64 bytes ~ 1 ms -> a round save
 * holds the Bluetooth loop for a few ms, once per round. Erasing all 64 blocks takes up to ~0.2 s. */
#include "bsp_api.h"
#include "r_flash_hp.h"
#include "session_log.h"

#define DF_BASE      (BSP_FEATURE_FLASH_DATA_FLASH_START)

static flash_hp_instance_ctrl_t g_df_ctrl;
static flash_cfg_t const        g_df_cfg =
{
    .data_flash_bgo = false,
    .p_callback     = NULL,
    .p_extend       = NULL,
    .p_context      = NULL,
    .ipl            = 12U,
    .irq            = FSP_INVALID_VECTOR,
    .err_ipl        = 12U,
    .err_irq        = FSP_INVALID_VECTOR,
};

bool slog_flash_open (void)
{
    return FSP_SUCCESS == R_FLASH_HP_Open(&g_df_ctrl, &g_df_cfg);
}

void slog_flash_read (uint32_t slot, uint8_t out[SLOG_REC_LEN])
{
    uint8_t const * p = (uint8_t const *) (DF_BASE + (slot * SLOG_REC_LEN));
    for (uint32_t i = 0U; i < SLOG_REC_LEN; i++)
    {
        out[i] = p[i];
    }
}

bool slog_flash_write (uint32_t slot, uint8_t const rec[SLOG_REC_LEN])
{
    uint32_t const addr = DF_BASE + (slot * SLOG_REC_LEN);
    if (FSP_SUCCESS != R_FLASH_HP_Erase(&g_df_ctrl, addr, 1U))
    {
        return false;
    }

    return FSP_SUCCESS == R_FLASH_HP_Write(&g_df_ctrl, (uint32_t) rec, addr, SLOG_REC_LEN);
}

bool slog_flash_erase_all (void)
{
    return FSP_SUCCESS == R_FLASH_HP_Erase(&g_df_ctrl, DF_BASE, SLOG_SLOTS);
}
