#include "../firmware/ptp_exchange.h"
#include <assert.h>
#include <string.h>

static const uint8_t master[10] = {1}, local[10] = {2};

/* Replay PTP payloads and CMAC sideband events through the production APIs. */
static void deliver(struct ptp_exchange *x, int event, uint32_t generation)
{
    struct ptp_time stamp = {7, event == 0 ? 116u : 200u};
    if (event == 2) {
        ptp_transmitted(x, 19, stamp, generation, 10);
        return;
    }
    uint8_t payload[54] = {0};
    bool response = event == 3;
    ptp_delay_req(payload, 1, master, response ? 65535 : 42);
    payload[0] = response ? PTP_DELAY_RESP : event == 0 ? PTP_SYNC : PTP_FOLLOW_UP;
    payload[3] = response ? 54 : 44;
    payload[6] = event == 0 ? 2 : 0;
    payload[15] = (uint8_t)(event + 1);
    payload[39] = 7;
    payload[43] = response ? 204 : 100;
    memcpy(payload + 44, local, 10);
    struct ptp_message m;
    assert(ptp_decode(payload, sizeof payload, &m));
    ptp_receive(x, &m, &stamp, generation, 10);
}

int main(void)
{
    struct ptp_exchange x;
    struct ptp_sample sample;
    for (int a = 0; a < 4; a++)
        for (int b = 0; b < 4; b++)
            for (int c = 0; c < 4; c++) {
                if (a == b || a == c || b == c)
                    continue;
                int order[] = {a, b, c, 6-a-b-c};
                ptp_begin(&x, master, local, 1, 65535, 19, 1, 20);
                for (int i = 0; i < 4; i++) {
                    assert(!ptp_take(&x, 1, 10, &sample));
                    deliver(&x, order[i], 1);
                    deliver(&x, order[i], 1);
                }
                assert(ptp_take(&x, 1, 10, &sample));
                assert(!ptp_take(&x, 1, 10, &sample));
                assert(sample.t1.nanoseconds == 100 && sample.t2.nanoseconds == 116);
                assert(sample.t3.nanoseconds == 200 && sample.t4.nanoseconds == 204);
                assert(sample.sync_correction == 1 && sample.follow_correction == 2);
                assert(sample.response_correction == 4 && sample.generation == 1);
            }
    ptp_begin(&x, master, local, 1, 65535, 19, 1, 20);
    deliver(&x, 0, 1);
    assert(!ptp_take(&x, 1, 20, &sample) && !x.active);
    ptp_begin(&x, master, local, 1, 65535, 19, 2, 30);
    deliver(&x, 0, 1);
    for (int i = 1; i < 4; i++)
        deliver(&x, i, 2);
    assert(!ptp_take(&x, 2, 11, &sample));
    deliver(&x, 0, 2);
    assert(!ptp_take(&x, 3, 11, &sample));
    return 0;
}
