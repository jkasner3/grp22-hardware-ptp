#include "ptp_exchange.h"
#include <string.h>

enum { SYNC = 1, FOLLOW = 2, TX = 4, RESPONSE = 8 };

void ptp_begin(struct ptp_exchange *x, const uint8_t master[10],
               const uint8_t local[10], uint8_t domain, uint16_t request_sequence,
               uint16_t tx_tag, uint32_t generation, uint64_t deadline)
{
    *x = (struct ptp_exchange){ .active = true, .domain = domain,
        .request_sequence = request_sequence, .tx_tag = tx_tag, .deadline = deadline };
    x->sample.generation = generation;
    memcpy(x->master, master, 10);
    memcpy(x->local, local, 10);
}

static bool live(struct ptp_exchange *x, uint32_t generation, uint64_t now)
{
    if (now >= x->deadline)
        x->active = false;
    return x->active && x->sample.generation == generation;
}

void ptp_receive(struct ptp_exchange *x, const struct ptp_message *m,
                 const struct ptp_time *rx, uint32_t generation, uint64_t now)
{
    if (!live(x, generation, now) || m->domain != x->domain ||
        memcmp(m->source, x->master, 10))
        return;
    struct ptp_time origin = {m->seconds, m->nanoseconds};
    if (m->type == PTP_DELAY_RESP) {
        if ((x->received & RESPONSE) || m->sequence != x->request_sequence ||
            memcmp(m->requester, x->local, 10))
            return;
        x->sample.t4 = origin;
        x->sample.response_correction = m->correction_scaled_ns;
        x->received |= RESPONSE;
        return;
    }
    if ((x->received & (SYNC | FOLLOW)) && x->sync_sequence != m->sequence)
        return;
    if (m->type == PTP_SYNC && !(x->received & SYNC) && m->two_step &&
        rx && rx->nanoseconds < 1000000000u) {
        x->sample.t2 = *rx;
        x->sample.sync_correction = m->correction_scaled_ns;
        x->received |= SYNC;
    } else if (m->type == PTP_FOLLOW_UP && !(x->received & FOLLOW)) {
        x->sample.t1 = origin;
        x->sample.follow_correction = m->correction_scaled_ns;
        x->received |= FOLLOW;
    } else {
        return;
    }
    x->sync_sequence = m->sequence;
}

void ptp_transmitted(struct ptp_exchange *x, uint16_t tag, struct ptp_time tx,
                     uint32_t generation, uint64_t now)
{
    if (live(x, generation, now) && tag == x->tx_tag &&
        !(x->received & TX) && tx.nanoseconds < 1000000000u) {
        x->sample.t3 = tx;
        x->received |= TX;
    }
}

bool ptp_take(struct ptp_exchange *x, uint32_t generation, uint64_t now,
              struct ptp_sample *out)
{
    if (!live(x, generation, now) || x->received != (SYNC | FOLLOW | TX | RESPONSE))
        return false;
    *out = x->sample;
    x->active = false;
    return true;
}
