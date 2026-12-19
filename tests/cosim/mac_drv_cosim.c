/* DPI-C side of tests/cosim/tb_mac_drv_cosim.sv: the frame mailbox driver
 * (firmware/ptp_mac_drv.c) against the real RTL (ptp_nic_core) with a loopback
 * CMAC model. A Delay_Req built by ptp_wire goes out with a two-step timestamp,
 * comes back through the RX path, and is decoded again.
 */
#include "../../firmware/ptp_mac_drv.h"
#include "../../firmware/ptp_servo_drv.h"
#include "../../firmware/ptp_wire.h"
#include <stdio.h>
#include <string.h>

extern int sv_axil_write(int addr, int data);
extern int sv_axil_read(int addr, int *data);
extern int sv_set_tready_hold(int hold);
extern int sv_wait_cycles(int n);
extern long long sv_tod_seconds(void);

static int failures;
#define CHECK(c) do { if (!(c)) { failures++; \
    printf("  FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static uint32_t io_read(void *ctx, uint32_t off)
{
    int v = 0;
    (void)ctx;
    sv_axil_read((int)off, &v);
    return (uint32_t)v;
}
static void io_write(void *ctx, uint32_t off, uint32_t v)
{
    (void)ctx;
    sv_axil_write((int)off, (int)v);
}
static const struct ptp_servo_io IO = { io_read, io_write, 0 };

static int64_t diff_ns(struct ptp_time a, struct ptp_time b)   /* a - b */
{
    return ((int64_t)a.seconds - (int64_t)b.seconds) * 1000000000LL
           + (int64_t)a.nanoseconds - (int64_t)b.nanoseconds;
}

/* Ethernet header (PTP multicast DA, our SA, EtherType) + payload. */
static size_t eth_frame(uint8_t *out, uint16_t ethertype, const uint8_t *payload, size_t n)
{
    static const uint8_t hdr[12] = { 0x01, 0x1B, 0x19, 0x00, 0x00, 0x00,
                                     0x02, 0x00, 0x00, 0x00, 0x00, 0x22 };
    memcpy(out, hdr, 12);
    out[12] = (uint8_t)(ethertype >> 8);
    out[13] = (uint8_t)ethertype;
    memcpy(out + 14, payload, n);
    return 14 + n;
}

static bool poll_txts(struct ptp_mac_txts *t)
{
    for (int i = 0; i < 50; i++) {
        if (ptp_mac_tx_timestamp(&IO, t) == PTP_MAC_OK) return true;
        sv_wait_cycles(10);
    }
    return false;
}
static bool poll_rx(struct ptp_mac_rx *r)
{
    for (int i = 0; i < 50; i++) {
        if (ptp_mac_receive(&IO, r) == PTP_MAC_OK) return true;
        sv_wait_cycles(10);
    }
    return false;
}

int c_mac_cosim_main(int *out_failures)
{
    static const uint8_t source[10] = { 0x02, 0x00, 0x00, 0xFF, 0xFE, 0x00, 0x00, 0x22, 0x00, 0x01 };
    uint8_t payload[44], frame[PTP_MAC_MAX_FRAME + 4];
    struct ptp_mac_txts t;
    struct ptp_mac_rx r;
    struct ptp_message m;

    printf("[1] init, link\n");
    CHECK(ptp_mac_init(&IO, PTP_MAC_FILTER_PTP | PTP_MAC_FILTER_PROBE) == PTP_MAC_OK);
    CHECK(ptp_mac_link_up(&IO));
    uint32_t gen = ptp_servo_generation(&IO);

    printf("[2] Delay_Req out with a two-step timestamp\n");
    ptp_delay_req(payload, 0, source, 77);
    size_t n = eth_frame(frame, 0x88F7, payload, sizeof payload);
    CHECK(n == 58);
    CHECK(ptp_mac_send(&IO, frame, n, true, 0x42) == PTP_MAC_OK);
    CHECK(poll_txts(&t));
    CHECK(t.tag == 0x42);
    CHECK(t.generation == gen);
    long long tod = sv_tod_seconds();
    CHECK((long long)t.ts.seconds == tod || (long long)t.ts.seconds + 1 == tod);
    CHECK(t.ts.nanoseconds < 1000000000u);

    printf("[3] it comes back: padded to 60, decodes, RX time after TX time\n");
    CHECK(poll_rx(&r));
    CHECK(r.length == 60);
    CHECK(!r.truncated);
    CHECK(memcmp(r.data, frame, n) == 0);
    CHECK(r.data[58] == 0 && r.data[59] == 0);
    CHECK(ptp_decode(r.data + 14, r.length - 14, &m));
    CHECK(m.type == PTP_DELAY_REQ && m.sequence == 77);
    CHECK(memcmp(m.source, source, 10) == 0);
    CHECK(r.generation == gen);
    int64_t d = diff_ns(r.ts, t.ts);
    printf("    TX %llu.%09u  RX %llu.%09u  (RX - TX = %lld ns)\n",
           (unsigned long long)t.ts.seconds, t.ts.nanoseconds,
           (unsigned long long)r.ts.seconds, r.ts.nanoseconds, (long long)d);
    CHECK(d > 0 && d < 2000);   /* frame time + LOOP (100 cycles = 310 ns) */
    CHECK(ptp_mac_receive(&IO, &r) == PTP_MAC_EMPTY);
    CHECK(ptp_mac_tx_timestamp(&IO, &t) == PTP_MAC_EMPTY);

    printf("[4] IPv4 frame is filtered out; untimestamped send returns no timestamp\n");
    n = eth_frame(frame, 0x0800, payload, sizeof payload);
    CHECK(ptp_mac_send(&IO, frame, n, false, 0x43) == PTP_MAC_OK);
    CHECK(!poll_rx(&r));
    CHECK(ptp_mac_tx_timestamp(&IO, &t) == PTP_MAC_EMPTY);

    printf("[5] 128-byte probe frame, two beats\n");
    {
        uint8_t big[114];
        for (int i = 0; i < 114; i++) big[i] = (uint8_t)(i * 3 + 1);
        n = eth_frame(frame, 0x88B5, big, sizeof big);
        CHECK(n == 128);
        CHECK(ptp_mac_send(&IO, frame, n, true, 0x44) == PTP_MAC_OK);
        CHECK(poll_txts(&t) && t.tag == 0x44);
        CHECK(poll_rx(&r));
        CHECK(r.length == 128 && memcmp(r.data, frame, 128) == 0);
    }

    printf("[6] errors: bad lengths, busy\n");
    CHECK(ptp_mac_send(&IO, frame, 0, false, 0) == PTP_MAC_BAD_LENGTH);
    CHECK(ptp_mac_send(&IO, frame, 129, false, 0) == PTP_MAC_BAD_LENGTH);
    sv_set_tready_hold(1);
    n = eth_frame(frame, 0x88F7, payload, sizeof payload);
    CHECK(ptp_mac_send(&IO, frame, n, false, 0) == PTP_MAC_OK);
    CHECK(ptp_mac_send(&IO, frame, n, false, 0) == PTP_MAC_BUSY);
    sv_set_tready_hold(0);
    CHECK(poll_rx(&r) && r.length == 60);
    CHECK(ptp_mac_flags(&IO, true) == 0);   /* the driver never tripped a hardware reject */

    *out_failures = failures;
    return 0;
}
