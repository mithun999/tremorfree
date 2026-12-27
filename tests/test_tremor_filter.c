/* PC test for firmware/src/tremor_filter.c, firmware/src/cursor_stub.c and the tf_out packet.
 *   cc -O2 -I firmware/src tests/test_tremor_filter.c firmware/src/tremor_filter.c firmware/src/cursor_stub.c firmware/src/tf_packet.c -lm -o /tmp/ttf
 *   /tmp/ttf                       unit tests (settled start, DC gain, 6 Hz attenuation, packet round trip)
 *   /tmp/ttf --filter kf < in.csv  filter "pitch,roll" lines (one per 10 ms sample) -> "pitch_f,roll_f" lines
 * tools/check_tremor_c.py builds this and compares --filter against tools/tremor_filters.py. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "tremor_filter.h"
#include "cursor.h"
#include "tf_packet.h"

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL: " __VA_ARGS__); printf("\n"); failures++; } } while (0)

static int filter_stdin (const char * name)
{
    tremor_method_t m = TREMOR_METHOD_COUNT;
    for (int i = 0; i < (int) TREMOR_METHOD_COUNT; i++)
    {
        if (0 == strcmp(name, tremor_method_name((tremor_method_t) i)))
        {
            m = (tremor_method_t) i;
        }
    }

    if (TREMOR_METHOD_COUNT == m)
    {
        fprintf(stderr, "unknown method %s\n", name);

        return 2;
    }

    tremor_t t;
    tremor_init(&t, m);
    float in[2];
    float out[2];
    while (2 == scanf(" %f , %f", &in[0], &in[1]))
    {
        tremor_step(&t, in, out);
        printf("%.9g,%.9g\n", out[0], out[1]);
    }

    return 0;
}

/* Amplitude of the f_hz component of y[start..n) (lock-in). */
static float amp_at (float const * y, int start, int n, float f_hz)
{
    double c = 0.0;
    double s = 0.0;
    for (int i = start; i < n; i++)
    {
        double ph = 2.0 * 3.14159265358979 * f_hz * i * 0.01;
        c += y[i] * cos(ph);
        s += y[i] * sin(ph);
    }

    return (float) (2.0 * sqrt(c * c + s * s) / (n - start));
}

int main (int argc, char ** argv)
{
    if ((argc == 3) && (0 == strcmp(argv[1], "--filter")))
    {
        return filter_stdin(argv[2]);
    }

    /* Each method: starts settled (first output = first input), DC gain 1, expected 6 Hz gain. */
    /* WFLC is adaptive: only "at least 20 dB" (it needs ~2 s to lock, measured from 2 s on). */
    static const float expect_db_6hz[TREMOR_METHOD_COUNT] = {0.0f, -7.4f, -7.9f, -6.7f, -20.0f};
    for (int mi = 0; mi < (int) TREMOR_METHOD_COUNT; mi++)
    {
        tremor_t t;
        tremor_init(&t, (tremor_method_t) mi);
        float io[2] = {12.5f, -30.0f};
        tremor_step(&t, io, io);
        CHECK(fabsf(io[0] - 12.5f) < 1e-4f && fabsf(io[1] + 30.0f) < 1e-4f, "%s first sample %f %f",
              tremor_method_name((tremor_method_t) mi), io[0], io[1]);
        for (int i = 0; i < 300; i++)
        {
            io[0] = 12.5f;
            io[1] = -30.0f;
            tremor_step(&t, io, io);
        }
        CHECK(fabsf(io[0] - 12.5f) < 1e-3f && fabsf(io[1] + 30.0f) < 1e-3f, "%s DC %f %f",
              tremor_method_name((tremor_method_t) mi), io[0], io[1]);

        /* 6 Hz, 2 deg on pitch around 10 deg. */
        static float y[1000];
        tremor_init(&t, (tremor_method_t) mi);
        for (int i = 0; i < 1000; i++)
        {
            float v[2] = {2.0f * sinf(2.0f * 3.14159265f * 6.0f * i * 0.01f), 0.0f};
            tremor_step(&t, v, v);
            y[i] = v[0];
        }
        float db = 20.0f * log10f(amp_at(y, 200, 1000, 6.0f) / 2.0f);
        printf("%-4s 6 Hz gain %6.2f dB\n", tremor_method_name((tremor_method_t) mi), db);
        if (TREMOR_WFLC == mi)
        {
            CHECK(db < expect_db_6hz[mi], "%s 6 Hz gain %.2f dB, expected below %.1f",
                  tremor_method_name((tremor_method_t) mi), db, expect_db_6hz[mi]);
        }
        else
        {
            CHECK(fabsf(db - expect_db_6hz[mi]) < 0.3f, "%s 6 Hz gain %.2f dB, expected %.1f",
                  tremor_method_name((tremor_method_t) mi), db, expect_db_6hz[mi]);
        }
    }

    /* Method switch restarts settled at the current value (no jump). */
    {
        tremor_t t;
        tremor_init(&t, TREMOR_MA);
        float v[2] = {0.0f, 0.0f};
        for (int i = 0; i < 50; i++)
        {
            v[0] = 0.0f; v[1] = 0.0f;
            tremor_step(&t, v, v);
        }
        tremor_set_method(&t, TREMOR_KF);
        v[0] = 20.0f; v[1] = 5.0f;
        tremor_step(&t, v, v);
        CHECK(fabsf(v[0] - 20.0f) < 1e-4f, "switch: %f", v[0]);
        tremor_set_method(&t, TREMOR_WFLC);
        v[0] = -15.0f; v[1] = 5.0f;
        tremor_step(&t, v, v);
        CHECK(fabsf(v[0] + 15.0f) < 1e-4f, "switch to wflc: %f", v[0]);
    }

    /* Cursor stub: dead zone, direction, FSR buttons. */
    {
        cursor_init();
        cursor_in_t in;
        memset(&in, 0, sizeof(in));
        mouse_report_t r;
        in.imu_valid    = true;
        in.analog_valid = true;
        in.pitch_deg    = 3.0f;
        in.roll_deg     = -2.0f;
        CHECK(!cursor_update(&in, &r) && r.dx == 0 && r.dy == 0, "dead zone %d %d", r.dx, r.dy);
        in.roll_deg  = 16.0f;            /* 10 deg past the dead zone -> 5 counts per sample, right */
        in.pitch_deg = 16.0f;            /* tilt up -> cursor up (dy < 0) */
        in.fsr[CURSOR_FSR_LEFT] = 3000U;
        CHECK(cursor_update(&in, &r) && r.dx == 5 && r.dy == -5 && r.buttons == MOUSE_BTN_LEFT,
              "move %d %d b%u", r.dx, r.dy, r.buttons);
    }

    /* tf_out packet round trip. */
    {
        tf_out_pkt_t a = {.flags = 0x07U, .method = 3U, .seq = 0xBEEFU, .t_ms = 0x12345678U,
                          .in = {12.25f, -3.5f}, .out = {12.0f, -3.25f},
                          .buttons = 0x09U, .dx = -5, .dy = 7, .wheel = -1, .filt_cyc = 321U, .cursor_cyc = 54U};
        tf_out_pkt_t b;
        uint8_t      bytes[TF_OUT_LEN];
        CHECK(TF_OUT_LEN == tf_out_pack(&a, bytes), "pack len");
        CHECK(0 == tf_out_unpack(bytes, &b), "unpack");
        CHECK(0 == memcmp(&a.in, &b.in, sizeof(a.in)) && 0 == memcmp(&a.out, &b.out, sizeof(a.out)) &&
              a.seq == b.seq && a.t_ms == b.t_ms && a.dx == b.dx && a.dy == b.dy && a.wheel == b.wheel &&
              a.buttons == b.buttons && a.filt_cyc == b.filt_cyc && a.cursor_cyc == b.cursor_cyc &&
              a.flags == b.flags && a.method == b.method, "round trip");
        bytes[20] ^= 1U;
        CHECK(0 != tf_out_unpack(bytes, &b), "crc should fail");
        bytes[20] ^= 1U;
        printf("golden tf_out:");
        for (unsigned i = 0; i < TF_OUT_LEN; i++)
        {
            printf(" %02X", bytes[i]);
        }
        printf("\n");
    }

    printf(failures ? "%d FAILED\n" : "all tremor/cursor/out-packet tests passed\n", failures);

    return failures ? 1 : 0;
}
