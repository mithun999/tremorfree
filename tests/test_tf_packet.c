/* PC unit test for firmware/src/tf_packet.c. Build and run:
 *   cc -I firmware/src tests/test_tf_packet.c firmware/src/tf_packet.c -o /tmp/test_tf_packet && /tmp/test_tf_packet
 * The packet printed at the end is the same golden vector checked by tests/test_tfpacket.py,
 * so the C sender and the Python receiver are proven to agree byte for byte. */
#include <stdio.h>
#include <string.h>
#include "tf_packet.h"

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL: " __VA_ARGS__); printf("\n"); failures++; } } while (0)

int main (void)
{
    /* Standard check value of CRC-16/CCITT-FALSE. */
    CHECK(0x29B1U == tf_crc16((uint8_t const *) "123456789", 9U), "crc check value %04X",
          tf_crc16((uint8_t const *) "123456789", 9U));

    tf_imu_pkt_t in = {
        .flags = 0x03U, .seq = 0xBEEFU, .t_ms = 0x12345678U,
        .raw = {8192, -8192, 4096, 655, -655, -32768}, .pitch_cdeg = -1234, .roll_cdeg = 17999,
        .flex = {0U, 1234U, 2048U, 4095U}, .fsr = {17U, 3999U}, .batt_mv = 3987U,
    };
    uint8_t b[TF_PKT_LEN];
    CHECK(TF_PKT_LEN == tf_pkt_pack(&in, b), "length");
    CHECK((0xA5U == b[0]) && (0x5AU == b[1]) && (0x02U == b[2]), "header");

    tf_imu_pkt_t out;
    memset(&out, 0, sizeof(out));
    CHECK(0 == tf_pkt_unpack(b, &out), "unpack good packet");
    CHECK((out.flags == in.flags) && (out.seq == in.seq) && (out.t_ms == in.t_ms), "fields");
    CHECK(0 == memcmp(out.raw, in.raw, sizeof(in.raw)), "raw");
    CHECK((out.pitch_cdeg == in.pitch_cdeg) && (out.roll_cdeg == in.roll_cdeg), "angles");
    CHECK(0 == memcmp(out.flex, in.flex, sizeof(in.flex)), "flex");
    CHECK(0 == memcmp(out.fsr, in.fsr, sizeof(in.fsr)), "fsr");
    CHECK(out.batt_mv == in.batt_mv, "battery");

    /* Any single flipped bit is caught. */
    for (uint32_t i = 0U; i < (TF_PKT_LEN * 8U); i++)
    {
        uint8_t c[TF_PKT_LEN];
        memcpy(c, b, sizeof(c));
        c[i / 8U] ^= (uint8_t) (1U << (i % 8U));
        CHECK(0 != tf_pkt_unpack(c, &out), "bit %u flip not detected", (unsigned) i);
    }

    CHECK(32767 == tf_cdeg(400.0f) && -32768 == tf_cdeg(-400.0f), "saturation");
    CHECK(-1234 == tf_cdeg(-12.34f) && 1235 == tf_cdeg(12.345f), "rounding %d %d", tf_cdeg(-12.34f), tf_cdeg(12.345f));

    {
        /* Bluetooth mouse / pong packets: same bytes as GOLDEN_MOUSE / GOLDEN_PONG in tests/test_tfpacket.py. */
        static const uint8_t gm[TF_SMALL_LEN] = {0xa5,0x5a,0x04,0x05,0x07,0x00,0x40,0xe2,0x01,0x00,0x0a,0x03,
                                                 0x01,0xfb,0x06,0xff,0x06,0x00,0xae,0xba};
        static const uint8_t gp[TF_SMALL_LEN] = {0xa5,0x5a,0x05,0x09,0x2a,0x00,0x9f,0x86,0x01,0x00,0x02,0x00,
                                                 0x06,0x00,0xf7,0x00,0xe8,0x03,0x53,0x4a};
        tf_mouse_pkt_t m = {5U, 7U, 123456U, 10U, 3U, 1U, -5, 6, -1, 6U};
        tf_pong_pkt_t  p = {9U, 42U, 99999U, 2U, 6U, 247U, 1000U};
        uint8_t        sb[TF_SMALL_LEN];
        CHECK((TF_SMALL_LEN == tf_mouse_pack(&m, sb)) && (0 == memcmp(sb, gm, sizeof(gm))), "mouse packet bytes");
        CHECK((TF_SMALL_LEN == tf_pong_pack(&p, sb)) && (0 == memcmp(sb, gp, sizeof(gp))), "pong packet bytes");
    }

    printf("golden ");
    for (uint32_t i = 0U; i < TF_PKT_LEN; i++)
    {
        printf("%02x", b[i]);
    }

    printf("\n%s (%d failures)\n", (0 == failures) ? "PASS" : "FAILED", failures);

    return (0 == failures) ? 0 : 1;
}
