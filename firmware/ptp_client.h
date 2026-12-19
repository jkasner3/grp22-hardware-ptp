#ifndef PTP_CLIENT_H
#define PTP_CLIENT_H
/* The PTP slave event loop: everything between the frame mailbox and the servo.
 *
 *   Sync (two-step) -> new exchange, master learned from its sourcePortIdentity
 *   Follow_Up       -> send Delay_Req (multicast, two-step TX timestamp)
 *   TX timestamp    -> t3
 *   Delay_Resp      -> sample complete -> ptp_servo_submit -> on_sample()
 *   verify/ probes  -> echoed with sync_probe_echo, reported through on_probe()
 *
 * Runs anywhere the core's AXI4-Lite port is reachable (host over PCIe, simulator):
 * call ptp_client_poll() in a loop with a monotonic time in nanoseconds. Single
 * owner, no threads, no interrupts, no allocation.
 *
 * Master requirements (linuxptp): two-step, end-to-end delay, Layer 2 transport
 * (ptp4l: network_transport L2, delay_mechanism E2E, hardware time stamping).
 */
#include "ptp_mac_drv.h"
#include "ptp_servo_drv.h"
#include <stdbool.h>
#include <stdint.h>

#define PTP_CLIENT_PROBE_SLOTS 32

struct ptp_client_config {
    uint8_t mac[6];               /* board MAC: source of our frames, probe destination */
    uint8_t domain;               /* PTP domain (ptp4l domainNumber), usually 0 */
    uint64_t exchange_timeout_ns; /* give up on an exchange after this (e.g. 500 ms) */
    bool echo_probes;             /* answer verify/ probes (also needs PTP_MAC_FILTER_PROBE) */
};

/* One echoed probe, reported once its TX timestamp arrives (or it is evicted). */
struct ptp_client_probe {
    uint8_t id[16];
    struct ptp_time rx, tx;
    uint32_t rx_generation, tx_generation;
    bool has_tx;
};

struct ptp_client_stats {
    uint32_t frames, samples, steps, stale, servo_errors;
    uint32_t ignored, decode_fail, timeouts, tx_busy, probes, probes_lost;
    bool locked;
    int64_t offset_ns, delay_ns;
    int32_t freq_scaled_ppm;
};

struct ptp_client {
    const struct ptp_servo_io *io;
    struct ptp_client_config cfg;
    uint8_t port[10];             /* our portIdentity: EUI-64 from the MAC, port 1 */
    struct ptp_exchange x;
    uint16_t seq;                 /* Delay_Req sequenceId and TX tag (low 15 bits) */
    bool delay_req_due;
    struct { uint16_t tag; bool used; struct ptp_client_probe p; } probe[PTP_CLIENT_PROBE_SLOTS];
    uint16_t probe_next;
    struct ptp_client_stats stats;
    /* Optional callbacks (may be NULL). rc is PTP_SERVO_OK or PTP_SERVO_CLOCK_ERROR. */
    void (*on_sample)(void *ctx, const struct ptp_servo_result *r, enum ptp_servo_rc rc, uint64_t now);
    void (*on_probe)(void *ctx, const struct ptp_client_probe *p);
    void *ctx;
};

/* Check both register blocks, configure the servo (servo_cfg NULL = defaults) and
 * the mailbox. Returns 0, or -1 (servo) / -2 (mailbox) with *why set. */
int ptp_client_init(struct ptp_client *c, const struct ptp_servo_io *io,
                    const struct ptp_client_config *cfg,
                    const struct ptp_servo_config *servo_cfg, const char **why);
/* Handle everything queued in the mailbox. Returns the number of events handled. */
int ptp_client_poll(struct ptp_client *c, uint64_t now_ns);
/* Report probes still waiting for a TX timestamp (call before exiting). */
void ptp_client_flush_probes(struct ptp_client *c);
#endif
