#include "hal_data.h"
#include <stdbool.h>
#include "board_time.h"

static volatile uint32_t g_board_ms     = 0U;
static volatile uint32_t g_tick_pending = 0U;
static volatile bool     g_tick_enabled = false;

/* Overrides the weak default handler in FSP's startup.c. The only SysTick handler in the project. */
void SysTick_Handler(void);
void SysTick_Handler (void)
{
    g_board_ms++;
    if (0U == (g_board_ms % BOARD_SAMPLE_PERIOD_MS))
    {
        g_tick_pending++;              /* one 100 Hz tick */
        if (g_tick_enabled)
        {
            SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;   /* run the 100 Hz work in PendSV (hal_entry.c) */
        }
    }
}

void board_time_init (void)
{
    /* SystemCoreClock is the CPU clock (200 MHz on the BGK-RA6E2), so this gives 1000 ticks per second. */
    (void) SysTick_Config(SystemCoreClock / 1000U);

    /* Priorities (0 = most urgent, 15 = least): UART/I2C/DA14531 interrupts 12, SysTick 14, PendSV 15.
     * So the 1 ms count never stops during the 100 Hz work, and the drivers it waits on can still run. */
    NVIC_SetPriority(SysTick_IRQn, 14U);
    NVIC_SetPriority(PendSV_IRQn, 15U);
}

void board_tick_enable (void)
{
    __disable_irq();
    g_tick_pending = 0U;
    g_tick_enabled = true;
    __enable_irq();
}

uint32_t board_millis (void)
{
    return g_board_ms;
}

uint32_t board_take_ticks (uint32_t * p_now_ms)
{
    __disable_irq();
    uint32_t pending = g_tick_pending;
    g_tick_pending = 0U;
    *p_now_ms      = g_board_ms;
    __enable_irq();

    return pending;
}
