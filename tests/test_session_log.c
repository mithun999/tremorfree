/* PC test for firmware/src/session_log.c (session history) with a RAM fake of the data flash.
 *   gcc -std=c99 -Wall -Wextra -I firmware/src -o test_session_log tests/test_session_log.c firmware/src/session_log.c firmware/src/tf_packet.c
 *   ./test_session_log */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "session_log.h"
#include "tf_packet.h"

static uint8_t g_df[SLOG_SLOTS * SLOG_REC_LEN];
static int     g_fail, g_writes;

bool slog_flash_open (void) { return true; }
void slog_flash_read (uint32_t slot, uint8_t out[SLOG_REC_LEN]) { memcpy(out, &g_df[slot * SLOG_REC_LEN], SLOG_REC_LEN); }
bool slog_flash_write (uint32_t slot, uint8_t const rec[SLOG_REC_LEN])
{
    memcpy(&g_df[slot * SLOG_REC_LEN], rec, SLOG_REC_LEN);
    g_writes++;
    return true;
}
bool slog_flash_erase_all (void) { memset(g_df, 0xFF, sizeof(g_df)); return true; }

#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); g_fail++; } } while (0)

static uint32_t g_ms;

static void ticks (int n, float pitch, float roll)          /* n samples at 100 Hz */
{
    for (int i = 0; i < n; i++)
    {
        g_ms += 10U;
        session_log_tick(g_ms, true, pitch, roll);
    }
}

static void window (float p, float trem, float f)
{
    ml_window_stats_t w = { p, 20.0F, trem, f, 300.0F };
    session_log_tick_window(&w);
}

static void play_round (uint8_t level, int pops, int misses, int rt)
{
    session_log_game(5, level, 1, 0, 0, g_ms);                       /* start */
    ticks(1, 0.0F, 0.0F);                                            /* tick takes the start */
    ticks(50, -10.0F, 5.0F);
    ticks(50, 20.0F, -15.0F);
    window(0.8F, 2.0F, 5.0F);
    window(0.6F, 4.0F, 6.0F);
    for (int i = 0; i < pops; i++)
    {
        session_log_game(2, (int16_t) i, (int16_t) rt, (int16_t) (i + 1), 0, g_ms);
    }
    for (int i = 0; i < misses; i++)
    {
        session_log_game(3, 0, 3, 0, 0, g_ms);
    }
    session_log_game(6, (int16_t) pops, (int16_t) misses, 12, 0, g_ms);   /* end */
    CHECK(0 == session_log_service(g_ms));                          /* waits for the tick's snapshot */
    ticks(1, 0.0F, 0.0F);
    CHECK(1 == session_log_service(g_ms));
}

int main (void)
{
    uint8_t rec[SLOG_REC_LEN], left;

    memset(g_df, 0xFF, sizeof(g_df));                               /* blank flash */
    session_log_init();
    CHECK(0 == session_log_count());

    /* PC clock + patient, then one round */
    uint8_t clk[6] = { 0x15, 0x03, 0x00, 0x00, 0x00, 0x00 };
    uint32_t const unix0 = 1797000000U;
    memcpy(&clk[2], &unix0, 4);                                     /* little-endian host */
    session_log_command(clk, 6, g_ms);
    uint8_t pid[4] = { 0x15, 0x02, 7, 0 };
    session_log_command(pid, 4, g_ms);
    g_ms += 5000U;
    session_log_game(7, 9, 123, 0, 0, g_ms);                        /* hold-still test before the round: 1.23 px */
    play_round(3, 8, 2, 650);
    CHECK(1 == session_log_count());
    CHECK(session_log_last(rec));
    CHECK(slog_record_valid(rec));
    CHECK(0 == slog_get_u16(&rec[4]));
    CHECK(7 == slog_get_u16(&rec[6]));
    uint32_t t; memcpy(&t, &rec[8], 4);
    CHECK(t == unix0 + 5U);
    CHECK(3 == rec[18]);
    CHECK(8 == slog_get_u16(&rec[20]) && 2 == slog_get_u16(&rec[22]));
    CHECK(650 == slog_get_u16(&rec[24]));
    CHECK(123 == slog_get_u16(&rec[26]));
    CHECK(70 == rec[28]);                                           /* mean p 0.7 */
    CHECK(2 == slog_get_u16(&rec[30]));
    CHECK(300 == slog_get_u16(&rec[32]));                           /* pitch -10..20 = 30.0 deg */
    CHECK(200 == slog_get_u16(&rec[34]));                           /* roll 5..-15 */
    CHECK(300 == slog_get_u16(&rec[36]));                           /* tremor (2+4)/2 = 3.00 */
    CHECK(580 == slog_get_u16(&rec[38]));                           /* (5*4 + 6*16)/20 = 5.80 Hz */
    CHECK(300 == slog_get_u16(&rec[40]));
    CHECK(12 == slog_get_u16(&rec[44]));
    CHECK(1 == slog_get_u16(&rec[16]));                             /* 1.01 s of ticks -> 1 s */
    CHECK((rec[3] & (SLOG_F_COMPLETE | SLOG_F_ML | SLOG_F_CLOCK)) == (SLOG_F_COMPLETE | SLOG_F_ML | SLOG_F_CLOCK));

    /* events outside a round change nothing; a start without an end is saved as cut short */
    session_log_game(2, 0, 500, 0, 0, g_ms);
    session_log_game(5, 4, 2, 0, 0, g_ms);
    ticks(5, 1.0F, 1.0F);
    session_log_game(2, 0, 400, 1, 0, g_ms);
    session_log_game(5, 5, 3, 0, 0, g_ms);                          /* new start: round 1 cut short, round 2 queued */
    ticks(1, 0.0F, 0.0F);
    CHECK(1 == session_log_service(g_ms));
    CHECK(session_log_last(rec));
    CHECK(1 == slog_get_u16(&rec[4]) && 4 == rec[18] && 1 == slog_get_u16(&rec[20]));
    CHECK(0 == (rec[3] & SLOG_F_COMPLETE));
    CHECK(0xFF == rec[28]);                                         /* no rehab window in it */
    CHECK(session_log_active());                                    /* round 2 started after the save */
    ticks(1, 0.0F, 0.0F);
    session_log_game(6, 0, 0, 1, 0, g_ms);
    ticks(1, 0.0F, 0.0F);
    CHECK(1 == session_log_service(g_ms));
    CHECK(3 == session_log_count());

    /* tick not running (not calibrated): saved after the wait, without the board's numbers */
    session_log_game(5, 1, 1, 0, 0, g_ms);
    session_log_game(6, 3, 0, 9, 0, g_ms);
    CHECK(0 == session_log_service(g_ms + 100U));
    CHECK(1 == session_log_service(g_ms + 600U));
    CHECK(session_log_last(rec) && 3 == slog_get_u16(&rec[20]) && 0xFF == rec[28]);
    session_log_tick(g_ms, true, 0.0F, 0.0F);                       /* a late tick must not start anything */
    CHECK(!session_log_active());

    /* restart: history found again */
    session_log_init();
    CHECK(4 == session_log_count() && 4 == session_log_next_round());

    /* fill past the ring: 70 more rounds -> 64 kept, oldest dropped */
    for (int i = 0; i < 70; i++)
    {
        play_round((uint8_t) (i % 5), i % 10, 1, 500 + i);
    }
    CHECK(64 == session_log_count());
    session_log_init();
    CHECK(64 == session_log_count() && 74 == session_log_next_round());

    /* history: oldest first, 64 records, left counts down, packets pack */
    uint8_t cmd[2] = { 0x15, 0x00 };
    session_log_command(cmd, 2, g_ms);
    int n = 0, first = -1, last = -1, ok_left = 1;
    while (session_log_next_history(rec, &left))
    {
        uint8_t pkt[TF_HIST_LEN];
        CHECK(TF_HIST_LEN == tf_hist_pack(rec, left, pkt));
        CHECK(tf_crc16(pkt, TF_HIST_LEN - 2U) == (uint16_t) (pkt[68] | (pkt[69] << 8)));
        int const r = slog_get_u16(&rec[4]);
        if (first < 0) first = r;
        ok_left &= (left == (uint8_t) (64 - n - 1));
        last = r;
        n++;
        session_log_history_sent();
    }
    CHECK(64 == n && 10 == first && 73 == last && ok_left);

    /* a damaged record is skipped */
    g_df[(20 % SLOG_SLOTS) * SLOG_REC_LEN + 21] ^= 0x01U;
    session_log_command(cmd, 2, g_ms);
    n = 0;
    while (session_log_next_history(rec, &left)) { n++; session_log_history_sent(); }
    CHECK(63 == n);

    /* erase needs A5 */
    uint8_t er_bad[3] = { 0x15, 0x01, 0x00 }, er[3] = { 0x15, 0x01, 0xA5 };
    session_log_command(er_bad, 3, g_ms);
    CHECK(64 == session_log_count());
    session_log_command(er, 3, g_ms);
    CHECK(0 == session_log_count());
    session_log_init();
    CHECK(0 == session_log_count());

    /* write the packet bytes of one record for the Python test */
    session_log_command(clk, 6, g_ms);
    play_round(2, 5, 1, 480);
    session_log_command(cmd, 2, g_ms);
    if (session_log_next_history(rec, &left))
    {
        uint8_t pkt[TF_HIST_LEN];
        (void) tf_hist_pack(rec, left, pkt);
        for (unsigned i = 0; i < TF_HIST_LEN; i++) printf("%02x", pkt[i]);
        printf("\n");
    }

    printf(g_fail ? "session_log: %d FAILED\n" : "session_log: all checks OK (%d flash writes)\n", g_fail ? g_fail : g_writes);
    return g_fail ? 1 : 0;
}
