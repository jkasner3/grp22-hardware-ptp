#ifndef PTP_WIRE_H
#define PTP_WIRE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum ptp_type { PTP_SYNC = 0, PTP_DELAY_REQ = 1, PTP_FOLLOW_UP = 8, PTP_DELAY_RESP = 9 };
struct ptp_message {
    enum ptp_type type;
    uint8_t domain, source[10], requester[10];
    uint16_t sequence;
    bool two_step;
    int64_t correction_scaled_ns; /* signed units of 2^-16 nanoseconds */
    uint64_t seconds;
    uint32_t nanoseconds;
};
/* Input starts at the PTP common header after Ethernet decapsulation. */
bool ptp_decode(const uint8_t *data, size_t length, struct ptp_message *out);
/* Caller supplies a 44-byte PTP payload buffer and a wire-order portIdentity. */
void ptp_delay_req(uint8_t out[44], uint8_t domain, const uint8_t source[10],
                   uint16_t sequence);
#endif
