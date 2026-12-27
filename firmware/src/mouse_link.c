/* Mouse reports from the 100 Hz tick to Bluetooth. See mouse_link.h. */
#include <math.h>
#include "hal_data.h"
#include "mouse_link.h"
#include "ble_app.h"
#include "board_time.h"
#include "tf_packet.h"
#include "SEGGER_RTT/SEGGER_RTT.h"

#define PENDING_MAX    (1000)      /* counts / scroll steps that may build up per axis while Bluetooth is busy */

volatile uint32_t g_mouse_link_sent    = 0U;
volatile bool     g_mouse_link_on      = false;
volatile uint32_t g_mouse_link_merged  = 0U;   /* reports that carried more than one 100 Hz sample */
volatile uint32_t g_mouse_link_latched = 0U;   /* short presses held for one report so the PC sees them */
volatile uint32_t g_mouse_link_age_max = 0U;   /* worst sample -> DA14531 time seen, ms */

/* The one waiting report ("latest wins": Bluetooth never has a queue of old reports to work through). Built up by
 * the tick, taken by the main loop (always with interrupts off). Movement and scroll add up, buttons are the latest
 * state plus any button pressed since the last report (so a press shorter than a busy spell is not lost). */
static volatile int16_t  g_pend_dx      = 0;
static volatile int16_t  g_pend_dy      = 0;
static volatile int16_t  g_pend_wheel   = 0;
static volatile uint8_t  g_pend_buttons = 0U;
static volatile uint8_t  g_pend_press   = 0U;
static volatile bool     g_pend_have    = false;   /* t_first / t_last are valid */
static volatile uint32_t g_pend_t_first = 0U;      /* sample time of the oldest movement not yet sent */
static volatile uint32_t g_pend_t_last  = 0U;      /* sample time of the newest */

static uint8_t  g_sent_buttons = 0U;
static uint16_t g_pkt_seq      = 0U;

/* A mouse packet whose Bluetooth mouse report has gone but which did not fit yet (sent before the next report). */
static bool    g_pkt_waiting = false;
static uint8_t g_pkt_bytes[TF_SMALL_LEN];

static int16_t add_clamped (int16_t a, int32_t b)
{
    int32_t t = (int32_t) a + b;

    return (int16_t) ((t > PENDING_MAX) ? PENDING_MAX : ((t < -PENDING_MAX) ? -PENDING_MAX : t));
}

static int8_t clamp_i8 (int16_t v)
{
    return (int8_t) ((v > 127) ? 127 : ((v < -127) ? -127 : v));
}

/* Interrupts off (or in the tick): note a contribution made at sample time t_ms. */
static void pend_time (uint32_t t_ms)
{
    if (!g_pend_have)
    {
        g_pend_t_first = t_ms;
        g_pend_have    = true;
    }

    g_pend_t_last = t_ms;
}

static void pending_clear (void)
{
    __disable_irq();
    g_pend_dx      = 0;
    g_pend_dy      = 0;
    g_pend_wheel   = 0;
    g_pend_buttons = 0U;
    g_pend_press   = 0U;
    g_pend_have    = false;
    __enable_irq();
    g_sent_buttons = 0U;
    g_pkt_waiting  = false;
}

void mouse_link_add (mouse_report_t const * p_rep, bool send, uint32_t t_ms)
{
    if (MOUSE_LINK_TEST_CIRCLE || !send || !g_mouse_link_on)
    {
        return;
    }

    /* Already in the interrupt; the main loop only reads these with interrupts off. */
    if (g_pend_have && ((0 != g_pend_dx) || (0 != g_pend_dy) || (0 != g_pend_wheel)))
    {
        g_mouse_link_merged++;               /* the previous sample has not gone out yet: this one joins it */
    }

    pend_time(t_ms);
    g_pend_dx       = add_clamped(g_pend_dx, p_rep->dx);
    g_pend_dy       = add_clamped(g_pend_dy, p_rep->dy);
    g_pend_wheel    = add_clamped(g_pend_wheel, p_rep->wheel);
    g_pend_buttons  = p_rep->buttons;
    g_pend_press   |= p_rep->buttons;
}

#if MOUSE_LINK_TEST_CIRCLE
/* Test pattern: 2 s after reports were switched on (the PC drops reports while it is still setting up the new
 * mouse), add one 10 ms step of a circle (about 400 counts round, 1 s per circle) for 3 s. */
#define TEST_START_DELAY_MS    (2000U)

static uint32_t g_test_step = 0U;

static void test_circle (uint32_t on_since_ms)
{
    uint32_t since = board_millis() - on_since_ms;
    if (since < TEST_START_DELAY_MS)
    {
        return;
    }

    uint32_t due = (since - TEST_START_DELAY_MS) / 10U;

    while ((g_test_step < due) && (g_test_step < 300U))
    {
        float a = 6.2831853F * (float) g_test_step / 100.0F;
        __disable_irq();
        pend_time(board_millis());
        g_pend_dx = add_clamped(g_pend_dx, (int32_t) lroundf(4.0F * cosf(a)));
        g_pend_dy = add_clamped(g_pend_dy, (int32_t) lroundf(4.0F * sinf(a)));
        __enable_irq();
        g_test_step++;
    }
}
#endif

void mouse_link_send (void)
{
    static uint32_t on_since_ms = 0U;
    static bool     was_hid     = false;

    bool hid  = ble_app_mouse_ready();          /* a paired PC uses the glove as a Bluetooth mouse */
    bool pkts = ble_app_mouse_pkts_enabled();   /* a tool asked for mouse packets (glove_mouse.py --ble) */

    if (!hid && !pkts)
    {
        if (g_mouse_link_on)
        {
            SEGGER_RTT_WriteString(0, "# MOUSE off\r\n");
            g_mouse_link_on = false;
            pending_clear();
        }

        return;
    }

    if (!g_mouse_link_on || (hid != was_hid))
    {
        pending_clear();
        g_mouse_link_on = true;
        was_hid         = hid;
        on_since_ms     = board_millis();
#if MOUSE_LINK_TEST_CIRCLE
        g_test_step = 0U;
#endif
        SEGGER_RTT_WriteString(0, hid ? (MOUSE_LINK_TEST_CIRCLE ? "# MOUSE on (Bluetooth mouse; test: 3 circles, then still)\r\n"
                                                                : "# MOUSE on (Bluetooth mouse)\r\n")
                                      : "# MOUSE on (mouse packets only, no Bluetooth mouse: glove_mouse.py moves the cursor)\r\n");
    }

#if MOUSE_LINK_TEST_CIRCLE
    test_circle(on_since_ms);
#else
    (void) on_since_ms;
#endif

    /* The packet of the previous report goes before the next report, so the PC sees them in order. */
    if (g_pkt_waiting)
    {
        if (!pkts)
        {
            g_pkt_waiting = false;
        }
        else if (ble_app_send_mouse_pkt(g_pkt_bytes, TF_SMALL_LEN))
        {
            g_pkt_waiting = false;
        }
        else
        {
            return;
        }
    }

    __disable_irq();
    int16_t  dx      = g_pend_dx;
    int16_t  dy      = g_pend_dy;
    int16_t  wheel   = g_pend_wheel;
    uint8_t  now_btn = g_pend_buttons;
    uint8_t  press   = g_pend_press;
    uint32_t t_first = g_pend_t_first;
    uint32_t t_last  = g_pend_t_last;
    bool     have    = g_pend_have;
    __enable_irq();

    if (!have)
    {
        t_first = board_millis();              /* e.g. the release after a held short press */
        t_last  = t_first;
    }

    /* Held now, or pressed (newly) since the last report even if already let go. */
    uint8_t buttons = (uint8_t) (now_btn | (press & (uint8_t) ~g_sent_buttons));

    if ((0 == dx) && (0 == dy) && (0 == wheel) && (buttons == g_sent_buttons))
    {
        return;
    }

    int8_t sdx = clamp_i8(dx);
    int8_t sdy = clamp_i8(dy);
    int8_t sw  = clamp_i8(wheel);

    uint32_t now = board_millis();
    uint32_t age = now - t_first;
    tf_mouse_pkt_t pkt =
    {
        .flags     = (uint8_t) ((hid ? TF_MOUSE_FLAG_HID : 0U) | (ble_app_raw_enabled() ? TF_MOUSE_FLAG_RAW : 0U) |
                                ((buttons != now_btn) ? TF_MOUSE_FLAG_LATCHED : 0U)),
        .seq       = g_pkt_seq,
        .t_ms      = t_first,
        .span_ms   = (uint8_t) (((t_last - t_first) > 255U) ? 255U : (t_last - t_first)),
        .board_ms  = (uint8_t) ((age > 255U) ? 255U : age),
        .buttons   = buttons,
        .dx        = sdx,
        .dy        = sdy,
        .wheel     = sw,
        .conn_intv = g_ble_conn_intv,
    };

    bool sent;
    if (hid)
    {
        sent = ble_app_mouse_send(buttons, sdx, sdy, sw);
        if (sent && pkts)
        {
            (void) tf_mouse_pack(&pkt, g_pkt_bytes);
            g_pkt_waiting = !ble_app_send_mouse_pkt(g_pkt_bytes, TF_SMALL_LEN);
        }
    }
    else
    {
        (void) tf_mouse_pack(&pkt, g_pkt_bytes);
        sent = ble_app_send_mouse_pkt(g_pkt_bytes, TF_SMALL_LEN);   /* the packet is the report */
    }

    if (!sent)
    {
        return;                                /* DA14531 busy: try again next pass with whatever has built up */
    }

    /* Take off only what was sent: the tick may have added more meanwhile. */
    __disable_irq();
    g_pend_dx    = (int16_t) (g_pend_dx - sdx);
    g_pend_dy    = (int16_t) (g_pend_dy - sdy);
    g_pend_wheel = (int16_t) (g_pend_wheel - sw);
    g_pend_press = 0U;
    if ((0 == g_pend_dx) && (0 == g_pend_dy) && (0 == g_pend_wheel) && (g_pend_t_last == t_last))
    {
        g_pend_have = false;                   /* nothing newer waiting */
    }
    else
    {
        g_pend_t_first = g_pend_t_last;        /* what is left (or new) dates from the newest sample */
    }
    __enable_irq();

    if (buttons != now_btn)
    {
        g_mouse_link_latched++;
    }

    if (age > g_mouse_link_age_max)
    {
        g_mouse_link_age_max = age;
    }

    g_sent_buttons = buttons;
    g_pkt_seq++;
    g_mouse_link_sent++;
}

bool mouse_link_idle (void)
{
    __disable_irq();
    bool waiting = (0 != g_pend_dx) || (0 != g_pend_dy) || (0 != g_pend_wheel) ||
                   ((uint8_t) (g_pend_buttons | (g_pend_press & (uint8_t) ~g_sent_buttons)) != g_sent_buttons);
    __enable_irq();

    return !waiting && !g_pkt_waiting;
}
