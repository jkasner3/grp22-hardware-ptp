#ifndef PTP_EXCHANGE_H
#define PTP_EXCHANGE_H
#include "ptp_wire.h"

struct ptp_time { uint64_t seconds; uint32_t nanoseconds; };
struct ptp_sample {
    struct ptp_time t1, t2, t3, t4;
    int64_t sync_correction, follow_correction, response_correction;
    uint32_t generation;
};
struct ptp_exchange {
    struct ptp_sample sample;
    uint8_t master[10], local[10], domain, received;
    uint16_t sync_sequence, request_sequence, tx_tag;
    uint64_t deadline;
    bool active;
};
/* Single-owner event loop, one outstanding Delay_Req. Begin also abandons any
 * previous exchange. deadline and event times use the same monotonic tick clock.
 * Do not recycle tags or sequence IDs while old events can still arrive.
 * The driver must invalidate active on a clock step and flush pending events
 * or carry their capture generation through the RX/TX queues.
 */
void ptp_begin(struct ptp_exchange *x, const uint8_t master[10],
               const uint8_t local[10], uint8_t domain, uint16_t request_sequence,
               uint16_t tx_tag, uint32_t generation, uint64_t deadline);
void ptp_receive(struct ptp_exchange *x, const struct ptp_message *m,
                 const struct ptp_time *rx, uint32_t generation, uint64_t now);
void ptp_transmitted(struct ptp_exchange *x, uint16_t tag, struct ptp_time tx,
                     uint32_t generation, uint64_t now);
/* Call with current clock generation, including when polling after a step. */
bool ptp_take(struct ptp_exchange *x, uint32_t generation, uint64_t now,
              struct ptp_sample *out);
#endif
