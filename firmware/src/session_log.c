/* Session history: see session_log.h for what it does and the record layout. */
#include <string.h>

#include "session_log.h"
#include "tf_packet.h"

#if defined(__ARM_ARCH)
 #include "bsp_api.h"
 #define SLOG_DMB()           __DMB()
 #define SLOG_LOCK(m)         do { (m) = __get_PRIMASK(); __disable_irq(); } while (0)
 #define SLOG_UNLOCK(m)       __set_PRIMASK(m)
#else                                       /* PC test: no interrupts */
 #define SLOG_DMB()           do { } while (0)
 #define SLOG_LOCK(m)         do { (m) = 0U; } while (0)
 #define SLOG_UNLOCK(m)       do { (void) (m); } while (0)
#endif

#define GAME_START  (5U)                    /* BLE_GAME_EVT_* (ble_app.h); repeated here so the PC test needs no BLE */
#define GAME_POP    (2U)
#define GAME_MISS   (3U)
#define GAME_END    (6U)
#define GAME_MARK   (7U)
#define MARK_JITTER (9)                     /* Balloon Reach: hold-still test result, a1 = RMS x 100 px */

#define REQ_NONE    (0U)
#define REQ_START   (1U)
#define REQ_END     (2U)
#define SNAP_WAIT_MS (500U)                 /* tick not running (not calibrated): save without its numbers */

/* ---- main loop state */
static bool     s_open;
static uint16_t s_next_round;               /* number the next saved round gets */
static uint16_t s_count;                    /* valid records in flash (<= SLOG_SLOTS) */
static uint16_t s_patient;
static uint32_t s_clock_unix, s_clock_ms;
static bool     s_clock_ok;

static struct
{
    bool     active, finishing, complete, start_after, manual, piano;
    uint8_t  level, round;
    uint8_t  next_level, next_round, next_piano, next_manual;
    uint32_t start_ms, end_ms, deadline_ms;
    uint16_t hits, misses, game_s;
    uint32_t rt_sum;
    uint16_t rt_n;
    uint16_t jitter;                        /* 0xFFFF = no hold-still result in this round */
} s_g;
static uint16_t s_jitter_pending = 0xFFFFU; /* hold-still test done between rounds: goes into the next record */

static bool     s_hist;                     /* history being sent */
static uint16_t s_hist_round, s_hist_end;

/* ---- main -> tick, tick -> main */
static volatile uint8_t s_req = REQ_NONE;
static volatile bool    s_snap_ready = false;

typedef struct
{
    bool     have_angles;
    float    p_min, p_max, r_min, r_max;
    uint16_t n_win;
    float    sum_p, sum_trem, sum_trem2, sum_f_w, sum_acc, sum_gyro;
} tick_acc_t;

static tick_acc_t s_t;                      /* tick only */
static bool       s_t_active;               /* tick only */
static tick_acc_t s_snap;                   /* written by the tick before s_snap_ready, read by main after */

/* ------------------------------------------------------------------------------------------------ helpers */
void slog_pack_u16 (uint8_t * p, uint16_t v)
{
    p[0] = (uint8_t) (v & 0xFFU);
    p[1] = (uint8_t) (v >> 8);
}

uint16_t slog_get_u16 (uint8_t const * p)
{
    return (uint16_t) ((uint16_t) p[0] | ((uint16_t) p[1] << 8));
}

static void pack_u32 (uint8_t * p, uint32_t v)
{
    slog_pack_u16(p, (uint16_t) (v & 0xFFFFU));
    slog_pack_u16(&p[2], (uint16_t) (v >> 16));
}

static uint16_t sat_u16 (float v)
{
    if (!(v > 0.0F))                        /* also NaN */
    {
        return 0U;
    }

    return (v >= 65534.5F) ? 65534U : (uint16_t) (v + 0.5F);
}

bool slog_record_valid (uint8_t const rec[SLOG_REC_LEN])
{
    return (SLOG_MAGIC == slog_get_u16(rec)) && (SLOG_VERSION == rec[2]) &&
           (tf_crc16(rec, SLOG_REC_LEN - 2U) == slog_get_u16(&rec[SLOG_REC_LEN - 2U]));
}

/* ------------------------------------------------------------------------------------------------ main loop */
void session_log_init (void)
{
    uint8_t  rec[SLOG_REC_LEN];
    bool     any    = false;
    uint16_t newest = 0U;

    s_open       = slog_flash_open();
    s_count      = 0U;
    s_next_round = 0U;
    if (!s_open)
    {
        return;
    }

    /* Round n lives in slot n % 64, so the newest is the valid record whose number is highest: compared modulo
     * 2^16 against the first valid one, so a wrap after 65536 rounds still works. */
    for (uint32_t slot = 0U; slot < SLOG_SLOTS; slot++)
    {
        slog_flash_read(slot, rec);
        if (!slog_record_valid(rec) || ((slog_get_u16(&rec[4]) % SLOG_SLOTS) != slot))
        {
            continue;
        }
        uint16_t const n = slog_get_u16(&rec[4]);
        if (!any || ((int16_t) (n - newest) > 0))
        {
            newest = n;
        }
        any = true;
    }

    if (any)
    {
        s_next_round = (uint16_t) (newest + 1U);
        for (uint32_t k = 0U; k < SLOG_SLOTS; k++)   /* consecutive rounds back from the newest */
        {
            uint16_t const n = (uint16_t) (newest - k);
            slog_flash_read(n % SLOG_SLOTS, rec);
            if (!slog_record_valid(rec) || (slog_get_u16(&rec[4]) != n))
            {
                break;
            }
            s_count++;
        }
    }
}

static void begin (uint8_t level, uint8_t round, bool piano, bool manual, uint32_t now_ms)
{
    memset(&s_g, 0, sizeof(s_g));
    s_g.active   = true;
    s_g.level    = level;
    s_g.round    = round;
    s_g.piano    = piano;
    s_g.manual   = manual;
    s_g.start_ms = now_ms;
    s_g.jitter   = s_jitter_pending;
    s_jitter_pending = 0xFFFFU;
    s_snap_ready = false;
    SLOG_DMB();
    s_req = REQ_START;
}

static void finish (bool complete, uint32_t now_ms)
{
    s_g.active      = false;
    s_g.finishing   = true;
    s_g.complete    = complete;
    s_g.end_ms      = now_ms;
    s_g.deadline_ms = now_ms + SNAP_WAIT_MS;
    s_snap_ready    = false;
    SLOG_DMB();
    s_req = REQ_END;
}

static void start_or_queue (uint8_t level, uint8_t round, bool piano, bool manual, uint32_t now_ms)
{
    if (s_g.active)
    {
        finish(false, now_ms);              /* a round that never ended: save it as cut short */
    }

    if (s_g.finishing)
    {
        s_g.start_after = true;             /* starts once the previous round is saved */
        s_g.next_level  = level;
        s_g.next_round  = round;
        s_g.next_piano  = piano ? 1U : 0U;
        s_g.next_manual = manual ? 1U : 0U;

        return;
    }

    begin(level, round, piano, manual, now_ms);
}

void session_log_game (uint8_t type, int16_t a0, int16_t a1, int16_t a2, int16_t a3, uint32_t now_ms)
{
    (void) a3;

    switch (type)
    {
        case GAME_START:
        {
            start_or_queue((uint8_t) a0, (uint8_t) a1, (0 != a2), false, now_ms);
            break;
        }

        case GAME_POP:
        {
            if (s_g.active)
            {
                s_g.hits++;
                if (a1 > 0)
                {
                    s_g.rt_sum += (uint32_t) a1;
                    s_g.rt_n++;
                }
            }

            break;
        }

        case GAME_MISS:
        {
            if (s_g.active)
            {
                s_g.misses++;
            }

            break;
        }

        case GAME_END:
        {
            if (s_g.active)
            {
                s_g.hits   = (a0 >= 0) ? (uint16_t) a0 : s_g.hits;   /* the game's own totals win */
                s_g.misses = (a1 >= 0) ? (uint16_t) a1 : s_g.misses;
                s_g.game_s = (a2 >= 0) ? (uint16_t) a2 : 0U;
                finish(true, now_ms);
            }

            break;
        }

        case GAME_MARK:
        {
            if ((MARK_JITTER == a0) && (a1 >= 0))
            {
                if (s_g.active)
                {
                    s_g.jitter = (uint16_t) a1;
                }
                else
                {
                    s_jitter_pending = (uint16_t) a1;
                }
            }

            break;
        }

        default:
        {
            break;
        }
    }
}

/* CMD_SESSION (0x15) payload p[0] = 0x15:
 *   15 00          send the history (oldest first, history packets type 0x08)
 *   15 01 A5       erase the whole history (A5 = are you sure)
 *   15 02 id(u16)  patient id for the next rounds (pseudonymous number)
 *   15 03 t(u32)   PC clock, unix seconds (the board has no calendar clock)
 *   15 04 level    start a round without the game (e.g. a plain mouse session)
 *   15 05          end that round */
void session_log_command (uint8_t const * p, uint16_t len, uint32_t now_ms)
{
    if (len < 2U)
    {
        return;
    }

    switch (p[1])
    {
        case 0x00U:
        {
            s_hist       = (s_count > 0U);
            s_hist_end   = s_next_round;
            s_hist_round = (uint16_t) (s_next_round - s_count);
            break;
        }

        case 0x01U:
        {
            if ((len >= 3U) && (0xA5U == p[2]) && s_open && slog_flash_erase_all())
            {
                s_count = 0U;               /* round numbers keep counting up */
                s_hist  = false;
            }

            break;
        }

        case 0x02U:
        {
            if (len >= 4U)
            {
                s_patient = slog_get_u16(&p[2]);
            }

            break;
        }

        case 0x03U:
        {
            if (len >= 6U)
            {
                s_clock_unix = (uint32_t) slog_get_u16(&p[2]) | ((uint32_t) slog_get_u16(&p[4]) << 16);
                s_clock_ms   = now_ms;
                s_clock_ok   = (0U != s_clock_unix);
            }

            break;
        }

        case 0x04U:
        {
            start_or_queue((len >= 3U) ? p[2] : 0U, 0U, false, true, now_ms);
            break;
        }

        case 0x05U:
        {
            if (s_g.active)
            {
                finish(true, now_ms);
            }

            break;
        }

        default:
        {
            break;
        }
    }
}

static void build (uint8_t rec[SLOG_REC_LEN], tick_acc_t const * t, bool have_tick)
{
    uint8_t flags = 0U;

    memset(rec, 0, SLOG_REC_LEN);
    slog_pack_u16(&rec[0], SLOG_MAGIC);
    rec[2] = SLOG_VERSION;
    slog_pack_u16(&rec[4], s_next_round);
    slog_pack_u16(&rec[6], s_patient);
    if (s_clock_ok)
    {
        pack_u32(&rec[8], s_clock_unix + ((s_g.start_ms - s_clock_ms) / 1000U));
        flags |= SLOG_F_CLOCK;
    }
    pack_u32(&rec[12], s_g.start_ms);
    slog_pack_u16(&rec[16], sat_u16((float) ((s_g.end_ms - s_g.start_ms) / 100U) / 10.0F));
    rec[18] = s_g.level;
    rec[19] = s_g.round;
    slog_pack_u16(&rec[20], s_g.hits);
    slog_pack_u16(&rec[22], s_g.misses);
    slog_pack_u16(&rec[24], (s_g.rt_n > 0U) ? (uint16_t) (s_g.rt_sum / s_g.rt_n) : 0xFFFFU);
    slog_pack_u16(&rec[26], s_g.jitter);
    rec[28] = 0xFFU;
    slog_pack_u16(&rec[44], s_g.game_s);

    if (have_tick && (t->n_win > 0U))
    {
        float const n   = (float) t->n_win;
        float const idx = (100.0F * t->sum_p / n) + 0.5F;
        rec[28] = (uint8_t) ((idx > 100.0F) ? 100.0F : idx);
        slog_pack_u16(&rec[30], t->n_win);
        slog_pack_u16(&rec[36], sat_u16(100.0F * t->sum_trem / n));
        slog_pack_u16(&rec[38], sat_u16((t->sum_trem2 > 0.0F) ? (100.0F * t->sum_f_w / t->sum_trem2) : 0.0F));
        slog_pack_u16(&rec[40], sat_u16(t->sum_acc / n));
        slog_pack_u16(&rec[42], sat_u16(100.0F * t->sum_gyro / n));
        flags |= SLOG_F_ML;
    }

    if (have_tick && t->have_angles)
    {
        slog_pack_u16(&rec[32], sat_u16(10.0F * (t->p_max - t->p_min)));
        slog_pack_u16(&rec[34], sat_u16(10.0F * (t->r_max - t->r_min)));
    }

    flags |= s_g.complete ? SLOG_F_COMPLETE : 0U;
    flags |= s_g.piano ? SLOG_F_PIANO : 0U;
    flags |= s_g.manual ? SLOG_F_MANUAL : 0U;
    rec[3] = flags;
    slog_pack_u16(&rec[SLOG_REC_LEN - 2U], tf_crc16(rec, SLOG_REC_LEN - 2U));
}

static uint8_t s_last[SLOG_REC_LEN];
static bool    s_last_ok;

/* Returns 1 when a round was saved (session_log_last() has it), -1 when the flash write failed, else 0. */
int session_log_service (uint32_t now_ms)
{
    if (!s_g.finishing)
    {
        return 0;
    }

    bool const ready = s_snap_ready;
    if (!ready && ((int32_t) (now_ms - s_g.deadline_ms) < 0))
    {
        return 0;                           /* the tick answers within 10 ms when it runs */
    }

    tick_acc_t t;
    uint32_t   m;
    SLOG_LOCK(m);
    t     = s_snap;
    s_req = REQ_NONE;                       /* if the tick never answered */
    SLOG_UNLOCK(m);

    build(s_last, &t, ready);
    s_g.finishing = false;

    int result = -1;
    if (s_open && slog_flash_write(s_next_round % SLOG_SLOTS, s_last))
    {
        s_next_round++;
        if (s_count < SLOG_SLOTS)
        {
            s_count++;
        }
        result = 1;
    }
    s_last_ok = (1 == result);

    if (s_g.start_after)
    {
        begin(s_g.next_level, s_g.next_round, (0U != s_g.next_piano), (0U != s_g.next_manual), now_ms);
    }

    return result;
}

bool session_log_last (uint8_t out[SLOG_REC_LEN])
{
    memcpy(out, s_last, SLOG_REC_LEN);

    return s_last_ok;
}

bool session_log_next_history (uint8_t out[SLOG_REC_LEN], uint8_t * p_left)
{
    while (s_hist && (s_hist_round != s_hist_end))
    {
        slog_flash_read(s_hist_round % SLOG_SLOTS, out);
        if (slog_record_valid(out) && (slog_get_u16(&out[4]) == s_hist_round))
        {
            uint16_t const left = (uint16_t) (s_hist_end - s_hist_round - 1U);
            *p_left = (uint8_t) ((left > 255U) ? 255U : left);

            return true;
        }
        s_hist_round++;                     /* erased or overwritten: skip */
    }
    s_hist = false;

    return false;
}

void session_log_history_sent (void)
{
    s_hist_round++;
    if (s_hist_round == s_hist_end)
    {
        s_hist = false;
    }
}

uint16_t session_log_count (void)
{
    return s_count;
}

uint16_t session_log_next_round (void)
{
    return s_next_round;
}

bool session_log_active (void)
{
    return s_g.active;
}

/* ------------------------------------------------------------------------------------------------ 100 Hz tick */
void session_log_tick (uint32_t now_ms, bool calibrated, float pitch_deg, float roll_deg)
{
    (void) now_ms;
    uint8_t const req = s_req;

    if (REQ_START == req)
    {
        memset(&s_t, 0, sizeof(s_t));
        s_t_active = true;
        s_req      = REQ_NONE;
    }
    else if (REQ_END == req)
    {
        s_snap     = s_t;
        s_t_active = false;
        s_req      = REQ_NONE;
        SLOG_DMB();
        s_snap_ready = true;
    }
    else
    {
        /* nothing asked */
    }

    if (!s_t_active || !calibrated)
    {
        return;
    }

    if (!s_t.have_angles)
    {
        s_t.p_min = s_t.p_max = pitch_deg;
        s_t.r_min = s_t.r_max = roll_deg;
        s_t.have_angles = true;
    }
    s_t.p_min = (pitch_deg < s_t.p_min) ? pitch_deg : s_t.p_min;
    s_t.p_max = (pitch_deg > s_t.p_max) ? pitch_deg : s_t.p_max;
    s_t.r_min = (roll_deg < s_t.r_min) ? roll_deg : s_t.r_min;
    s_t.r_max = (roll_deg > s_t.r_max) ? roll_deg : s_t.r_max;
}

void session_log_tick_window (ml_window_stats_t const * p_w)
{
    if (!s_t_active)
    {
        return;
    }

    float const trem2 = p_w->tremor_rms_dps * p_w->tremor_rms_dps;
    s_t.n_win++;
    s_t.sum_p     += p_w->p_healthy;
    s_t.sum_trem  += p_w->tremor_rms_dps;
    s_t.sum_trem2 += trem2;
    s_t.sum_f_w   += p_w->tremor_freq_hz * trem2;
    s_t.sum_acc   += p_w->ang_acc_dps2;
    s_t.sum_gyro  += p_w->gyro_rms_dps;
}
