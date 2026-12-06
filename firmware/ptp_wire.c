#include "ptp_wire.h"
#include <string.h>

static uint64_t read_be(const uint8_t *p, size_t n)
{
    uint64_t value = 0;
    for (size_t i = 0; i < n; ++i)
        value = (value << 8) | p[i];
    return value;
}

bool ptp_decode(const uint8_t *data, size_t length, struct ptp_message *out)
{
    if (!data || !out || length < 44 || (data[1] & 15) != 2)
        return false;
    struct ptp_message m = {0};
    m.type = (enum ptp_type)(data[0] & 15);
    if (m.type != PTP_SYNC && m.type != PTP_DELAY_REQ &&
        m.type != PTP_FOLLOW_UP && m.type != PTP_DELAY_RESP)
        return false;
    size_t declared = (size_t)read_be(data + 2, 2);
    if (declared < (m.type == PTP_DELAY_RESP ? 54u : 44u) || declared > length)
        return false;
    m.domain = data[4];
    m.two_step = (data[6] & 2) != 0;
    uint64_t correction = read_be(data + 8, 8);
    m.correction_scaled_ns = correction <= INT64_MAX ? (int64_t)correction :
                             -1 - (int64_t)~correction;
    memcpy(m.source, data + 20, 10);
    m.sequence = (uint16_t)read_be(data + 30, 2);
    m.seconds = read_be(data + 34, 6);
    m.nanoseconds = (uint32_t)read_be(data + 40, 4);
    if (m.nanoseconds >= 1000000000u)
        return false;
    if (m.type == PTP_DELAY_RESP)
        memcpy(m.requester, data + 44, 10);
    *out = m;
    return true;
}

void ptp_delay_req(uint8_t out[44], uint8_t domain, const uint8_t source[10],
                   uint16_t sequence)
{
    memset(out, 0, 44);
    out[0] = PTP_DELAY_REQ;
    out[1] = 2;
    out[3] = 44;
    out[4] = domain;
    memcpy(out + 20, source, 10);
    out[30] = (uint8_t)(sequence >> 8);
    out[31] = (uint8_t)sequence;
    out[32] = 1; /* delayReq controlField */
    out[33] = 0x7f;
}
