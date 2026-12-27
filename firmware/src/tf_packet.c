#include <string.h>
#include "tf_packet.h"

uint16_t tf_crc16 (uint8_t const * p_data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; i++)
    {
        crc ^= (uint16_t) ((uint16_t) p_data[i] << 8);
        for (uint32_t b = 0U; b < 8U; b++)
        {
            uint16_t shifted = (uint16_t) (crc << 1U);
            crc = (0U != (crc & 0x8000U)) ? (uint16_t) (shifted ^ 0x1021U) : shifted;
        }
    }

    return crc;
}

static void put16 (uint8_t * p, uint16_t v)
{
    p[0] = (uint8_t) (v & 0xFFU);
    p[1] = (uint8_t) (v >> 8);
}

static uint16_t get16 (uint8_t const * p)
{
    return (uint16_t) ((uint16_t) p[0] | ((uint16_t) p[1] << 8));
}

size_t tf_pkt_pack (tf_imu_pkt_t const * p_pkt, uint8_t out[TF_PKT_LEN])
{
    out[0] = TF_PKT_SYNC0;
    out[1] = TF_PKT_SYNC1;
    out[2] = TF_PKT_TYPE_SAMPLE;
    out[3] = p_pkt->flags;
    put16(&out[4], p_pkt->seq);
    put16(&out[6], (uint16_t) (p_pkt->t_ms & 0xFFFFU));
    put16(&out[8], (uint16_t) (p_pkt->t_ms >> 16));
    for (uint32_t i = 0U; i < 6U; i++)
    {
        put16(&out[10U + (2U * i)], (uint16_t) p_pkt->raw[i]);
    }

    put16(&out[22], (uint16_t) p_pkt->pitch_cdeg);
    put16(&out[24], (uint16_t) p_pkt->roll_cdeg);
    for (uint32_t i = 0U; i < TF_PKT_FLEX_COUNT; i++)
    {
        put16(&out[26U + (2U * i)], p_pkt->flex[i]);
    }

    for (uint32_t i = 0U; i < TF_PKT_FSR_COUNT; i++)
    {
        put16(&out[34U + (2U * i)], p_pkt->fsr[i]);
    }

    put16(&out[38], p_pkt->batt_mv);
    put16(&out[TF_PKT_LEN - 2U], tf_crc16(out, TF_PKT_LEN - 2U));

    return TF_PKT_LEN;
}

int tf_pkt_unpack (uint8_t const in[TF_PKT_LEN], tf_imu_pkt_t * p_pkt)
{
    if ((TF_PKT_SYNC0 != in[0]) || (TF_PKT_SYNC1 != in[1]) || (TF_PKT_TYPE_SAMPLE != in[2]))
    {
        return -1;
    }

    if (tf_crc16(in, TF_PKT_LEN - 2U) != get16(&in[TF_PKT_LEN - 2U]))
    {
        return -1;
    }

    p_pkt->flags = in[3];
    p_pkt->seq   = get16(&in[4]);
    p_pkt->t_ms  = (uint32_t) get16(&in[6]) | ((uint32_t) get16(&in[8]) << 16);
    for (uint32_t i = 0U; i < 6U; i++)
    {
        p_pkt->raw[i] = (int16_t) get16(&in[10U + (2U * i)]);
    }

    p_pkt->pitch_cdeg = (int16_t) get16(&in[22]);
    p_pkt->roll_cdeg  = (int16_t) get16(&in[24]);
    for (uint32_t i = 0U; i < TF_PKT_FLEX_COUNT; i++)
    {
        p_pkt->flex[i] = get16(&in[26U + (2U * i)]);
    }

    for (uint32_t i = 0U; i < TF_PKT_FSR_COUNT; i++)
    {
        p_pkt->fsr[i] = get16(&in[34U + (2U * i)]);
    }

    p_pkt->batt_mv = get16(&in[38]);

    return 0;
}

int16_t tf_cdeg (float deg)
{
    float c = deg * 100.0F;
    if (c > 32767.0F)
    {
        return 32767;
    }

    if (c < -32768.0F)
    {
        return -32768;
    }

    return (int16_t) ((c >= 0.0F) ? (c + 0.5F) : (c - 0.5F));
}

static void put32f (uint8_t * p, float f)
{
    uint32_t v;
    memcpy(&v, &f, sizeof(v));
    put16(&p[0], (uint16_t) (v & 0xFFFFU));
    put16(&p[2], (uint16_t) (v >> 16));
}

static float get32f (uint8_t const * p)
{
    uint32_t v = (uint32_t) get16(&p[0]) | ((uint32_t) get16(&p[2]) << 16);
    float    f;
    memcpy(&f, &v, sizeof(f));

    return f;
}

size_t tf_out_pack (tf_out_pkt_t const * p_pkt, uint8_t out[TF_OUT_LEN])
{
    out[0] = TF_PKT_SYNC0;
    out[1] = TF_PKT_SYNC1;
    out[2] = TF_OUT_TYPE;
    out[3] = p_pkt->flags;
    out[4] = p_pkt->method;
    out[5] = p_pkt->inject;
    put16(&out[6], p_pkt->seq);
    put16(&out[8], (uint16_t) (p_pkt->t_ms & 0xFFFFU));
    put16(&out[10], (uint16_t) (p_pkt->t_ms >> 16));
    put32f(&out[12], p_pkt->in[0]);
    put32f(&out[16], p_pkt->in[1]);
    put32f(&out[20], p_pkt->out[0]);
    put32f(&out[24], p_pkt->out[1]);
    out[28] = p_pkt->buttons;
    out[29] = (uint8_t) p_pkt->dx;
    out[30] = (uint8_t) p_pkt->dy;
    out[31] = (uint8_t) p_pkt->wheel;
    put16(&out[32], p_pkt->filt_cyc);
    put16(&out[34], p_pkt->cursor_cyc);
    put16(&out[TF_OUT_LEN - 2U], tf_crc16(out, TF_OUT_LEN - 2U));

    return TF_OUT_LEN;
}

int tf_out_unpack (uint8_t const in[TF_OUT_LEN], tf_out_pkt_t * p_pkt)
{
    if ((TF_PKT_SYNC0 != in[0]) || (TF_PKT_SYNC1 != in[1]) || (TF_OUT_TYPE != in[2]))
    {
        return -1;
    }

    if (tf_crc16(in, TF_OUT_LEN - 2U) != get16(&in[TF_OUT_LEN - 2U]))
    {
        return -1;
    }

    p_pkt->flags      = in[3];
    p_pkt->method     = in[4];
    p_pkt->inject     = in[5];
    p_pkt->seq        = get16(&in[6]);
    p_pkt->t_ms       = (uint32_t) get16(&in[8]) | ((uint32_t) get16(&in[10]) << 16);
    p_pkt->in[0]      = get32f(&in[12]);
    p_pkt->in[1]      = get32f(&in[16]);
    p_pkt->out[0]     = get32f(&in[20]);
    p_pkt->out[1]     = get32f(&in[24]);
    p_pkt->buttons    = in[28];
    p_pkt->dx         = (int8_t) in[29];
    p_pkt->dy         = (int8_t) in[30];
    p_pkt->wheel      = (int8_t) in[31];
    p_pkt->filt_cyc   = get16(&in[32]);
    p_pkt->cursor_cyc = get16(&in[34]);

    return 0;
}

static void put32 (uint8_t * p, uint32_t v)
{
    put16(&p[0], (uint16_t) (v & 0xFFFFU));
    put16(&p[2], (uint16_t) (v >> 16));
}

static void small_header (uint8_t out[TF_SMALL_LEN], uint8_t type, uint8_t flags)
{
    out[0] = TF_PKT_SYNC0;
    out[1] = TF_PKT_SYNC1;
    out[2] = type;
    out[3] = flags;
}

size_t tf_mouse_pack (tf_mouse_pkt_t const * p_pkt, uint8_t out[TF_SMALL_LEN])
{
    small_header(out, TF_MOUSE_TYPE, p_pkt->flags);
    put16(&out[4], p_pkt->seq);
    put32(&out[6], p_pkt->t_ms);
    out[10] = p_pkt->span_ms;
    out[11] = p_pkt->board_ms;
    out[12] = p_pkt->buttons;
    out[13] = (uint8_t) p_pkt->dx;
    out[14] = (uint8_t) p_pkt->dy;
    out[15] = (uint8_t) p_pkt->wheel;
    put16(&out[16], p_pkt->conn_intv);
    put16(&out[18], tf_crc16(out, TF_SMALL_LEN - 2U));

    return TF_SMALL_LEN;
}

size_t tf_pong_pack (tf_pong_pkt_t const * p_pkt, uint8_t out[TF_SMALL_LEN])
{
    small_header(out, TF_PONG_TYPE, p_pkt->flags);
    put16(&out[4], p_pkt->ping_id);
    put32(&out[6], p_pkt->t_rx_ms);
    put16(&out[10], p_pkt->hold_ms);
    put16(&out[12], p_pkt->conn_intv);
    put16(&out[14], p_pkt->mtu);
    put16(&out[16], p_pkt->mouse_sent);
    put16(&out[18], tf_crc16(out, TF_SMALL_LEN - 2U));

    return TF_SMALL_LEN;
}

size_t tf_ml_pack (tf_ml_pkt_t const * p_pkt, uint8_t out[TF_SMALL_LEN])
{
    small_header(out, TF_ML_TYPE, 0U);
    put16(&out[4], p_pkt->windows);
    put32(&out[6], p_pkt->t_ms);
    put16(&out[10], p_pkt->p_milli);
    out[12] = p_pkt->index;
    out[13] = 0U;
    put16(&out[14], p_pkt->step_us_max);
    put16(&out[16], 0U);
    put16(&out[18], tf_crc16(out, TF_SMALL_LEN - 2U));

    return TF_SMALL_LEN;
}

size_t tf_finger_pack (tf_finger_pkt_t const * p_pkt, uint8_t out[TF_SMALL_LEN])
{
    uint16_t const v[6] = { p_pkt->flex[0], p_pkt->flex[1], p_pkt->flex[2], p_pkt->flex[3], p_pkt->fsr[0],
                            p_pkt->fsr[1] };

    small_header(out, TF_FINGER_TYPE, p_pkt->flags);
    put16(&out[4], p_pkt->seq);
    out[6] = (uint8_t) (p_pkt->t_ms & 0xFFU);
    out[7] = (uint8_t) ((p_pkt->t_ms >> 8) & 0xFFU);
    out[8] = (uint8_t) ((p_pkt->t_ms >> 16) & 0xFFU);
    for (uint32_t i = 0U; i < 3U; i++)
    {
        uint16_t const a = (uint16_t) (v[2U * i] & 0x0FFFU);
        uint16_t const b = (uint16_t) (v[(2U * i) + 1U] & 0x0FFFU);
        out[9U + (3U * i)]  = (uint8_t) (a & 0xFFU);
        out[10U + (3U * i)] = (uint8_t) ((a >> 8) | ((b & 0x0FU) << 4));
        out[11U + (3U * i)] = (uint8_t) (b >> 4);
    }
    put16(&out[18], tf_crc16(out, TF_SMALL_LEN - 2U));

    return TF_SMALL_LEN;
}

size_t tf_hist_pack (uint8_t const rec[64], uint8_t left, uint8_t out[TF_HIST_LEN])
{
    out[0] = TF_PKT_SYNC0;
    out[1] = TF_PKT_SYNC1;
    out[2] = TF_HIST_TYPE;
    out[3] = left;
    for (uint32_t i = 0U; i < 64U; i++)
    {
        out[4U + i] = rec[i];
    }
    put16(&out[68], tf_crc16(out, TF_HIST_LEN - 2U));

    return TF_HIST_LEN;
}
