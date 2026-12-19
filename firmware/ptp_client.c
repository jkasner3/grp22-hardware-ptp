/* PTP slave event loop: see ptp_client.h. */
#include "ptp_client.h"
#include "ptp_wire.h"
#include "sync_probe.h"
#include <string.h>

#define ETH_PTP   0x88F7u
#define ETH_PROBE 0x88B5u
#define PROBE_TAG 0x8000u                 /* probe replies: 0x8000 | slot counter */
static const uint8_t PTP_MCAST[6] = { 0x01, 0x1B, 0x19, 0x00, 0x00, 0x00 };

int ptp_client_init(struct ptp_client *c, const struct ptp_servo_io *io,
                    const struct ptp_client_config *cfg,
                    const struct ptp_servo_config *servo_cfg, const char **why)
{
    void (*on_sample)(void *, const struct ptp_servo_result *, enum ptp_servo_rc, uint64_t) = c->on_sample;
    void (*on_probe)(void *, const struct ptp_client_probe *) = c->on_probe;
    void *ctx = c->ctx;
    memset(c, 0, sizeof *c);
    c->on_sample = on_sample;
    c->on_probe = on_probe;
    c->ctx = ctx;
    c->io = io;
    c->cfg = *cfg;
    /* portIdentity: MAC as EUI-64 (FF:FE inserted), port number 1 */
    memcpy(c->port, cfg->mac, 3);
    c->port[3] = 0xFF;
    c->port[4] = 0xFE;
    memcpy(c->port + 5, cfg->mac + 3, 3);
    c->port[8] = 0;
    c->port[9] = 1;

    enum ptp_servo_rc s = ptp_servo_init(io, servo_cfg ? servo_cfg : &ptp_servo_defaults);
    if (s != PTP_SERVO_OK) {
        if (why) *why = ptp_servo_strerror(s);
        return -1;
    }
    uint32_t filter = PTP_MAC_FILTER_PTP | (cfg->echo_probes ? PTP_MAC_FILTER_PROBE : 0u);
    enum ptp_mac_rc m = ptp_mac_init(io, filter);
    if (m != PTP_MAC_OK) {
        if (why) *why = ptp_mac_strerror(m);
        return -2;
    }
    return 0;
}

static void eth_header(const struct ptp_client *c, uint8_t *f, const uint8_t dst[6], uint16_t type)
{
    memcpy(f, dst, 6);
    memcpy(f + 6, c->cfg.mac, 6);
    f[12] = (uint8_t)(type >> 8);
    f[13] = (uint8_t)type;
}

/* The transmitter is idle except for microseconds after each send: retry briefly. */
static bool send(struct ptp_client *c, const uint8_t *f, size_t n, bool ts, uint16_t tag)
{
    for (int i = 0; i < 64; i++) {
        enum ptp_mac_rc rc = ptp_mac_send(c->io, f, n, ts, tag);
        if (rc == PTP_MAC_OK) return true;
        if (rc != PTP_MAC_BUSY) break;
    }
    c->stats.tx_busy++;
    return false;
}

static void try_take(struct ptp_client *c, uint64_t now)
{
    struct ptp_sample s;
    struct ptp_servo_result r;
    if (!ptp_take(&c->x, ptp_servo_generation(c->io), now, &s))
        return;
    enum ptp_servo_rc rc = ptp_servo_submit(c->io, &s, 1000, &r);
    c->stats.samples++;
    if (rc == PTP_SERVO_STALE) { c->stats.stale++; return; }
    if (rc != PTP_SERVO_OK) c->stats.servo_errors++;
    if (rc == PTP_SERVO_OK || rc == PTP_SERVO_CLOCK_ERROR) {
        if (r.stepped) c->stats.steps++;
        c->stats.locked = r.locked;
        c->stats.offset_ns = r.offset_ns;
        c->stats.delay_ns = r.delay_ns;
        c->stats.freq_scaled_ppm = r.freq_scaled_ppm;
        if (c->on_sample) c->on_sample(c->ctx, &r, rc, now);
    }
}

static void report_probe(struct ptp_client *c, int slot)
{
    if (c->on_probe) c->on_probe(c->ctx, &c->probe[slot].p);
    c->probe[slot].used = false;
}

static void handle_probe(struct ptp_client *c, const struct ptp_mac_rx *f)
{
    uint8_t reply[34];
    size_t n = f->length < PTP_MAC_MAX_FRAME ? f->length : PTP_MAC_MAX_FRAME;
    if (!c->cfg.echo_probes || !sync_probe_echo(f->data, n, c->cfg.mac, reply)) {
        c->stats.ignored++;
        return;
    }
    int slot = c->probe_next % PTP_CLIENT_PROBE_SLOTS;
    if (c->probe[slot].used) {              /* its TX timestamp never came: report without */
        c->stats.probes_lost++;
        report_probe(c, slot);
    }
    uint16_t tag = (uint16_t)(PROBE_TAG | (c->probe_next & 0x7FFFu));
    c->probe_next++;
    c->probe[slot].used = true;
    c->probe[slot].tag = tag;
    memset(&c->probe[slot].p, 0, sizeof c->probe[slot].p);
    memcpy(c->probe[slot].p.id, f->data + 18, 16);
    c->probe[slot].p.rx = f->ts;
    c->probe[slot].p.rx_generation = f->generation;
    c->stats.probes++;
    send(c, reply, sizeof reply, true, tag);
}

static void handle_rx(struct ptp_client *c, const struct ptp_mac_rx *f, uint64_t now)
{
    c->stats.frames++;
    if (f->length < 14) { c->stats.ignored++; return; }
    size_t eth = 14;
    uint16_t type = (uint16_t)(f->data[12] << 8 | f->data[13]);
    if (type == 0x8100u && f->length >= 18) {              /* one VLAN tag */
        type = (uint16_t)(f->data[16] << 8 | f->data[17]);
        eth = 18;
    }
    if (type == ETH_PROBE) { handle_probe(c, f); return; }
    if (type != ETH_PTP) { c->stats.ignored++; return; }

    size_t stored = f->length < PTP_MAC_MAX_FRAME ? f->length : PTP_MAC_MAX_FRAME;
    unsigned msg = f->data[eth] & 0x0Fu;
    if (msg != PTP_SYNC && msg != PTP_FOLLOW_UP && msg != PTP_DELAY_RESP) {
        c->stats.ignored++;                                   /* Announce, Delay_Req echoes, ... */
        return;
    }
    struct ptp_message m;
    if (!ptp_decode(f->data + eth, stored - eth, &m)) { c->stats.decode_fail++; return; }

    if (m.type == PTP_SYNC) {
        if (c->x.active) c->stats.timeouts++;               /* previous exchange never finished */
        c->seq++;
        ptp_begin(&c->x, m.source, c->port, c->cfg.domain, c->seq, (uint16_t)(c->seq & 0x7FFFu),
                  ptp_servo_generation(c->io), now + c->cfg.exchange_timeout_ns);
        ptp_receive(&c->x, &m, &f->ts, f->generation, now);
        c->delay_req_due = c->x.active;
    } else if (m.type == PTP_FOLLOW_UP) {
        ptp_receive(&c->x, &m, NULL, f->generation, now);
        if (c->delay_req_due && c->x.active) {
            uint8_t req[14 + 44];
            eth_header(c, req, PTP_MCAST, ETH_PTP);
            ptp_delay_req(req + 14, c->cfg.domain, c->port, c->seq);
            send(c, req, sizeof req, true, (uint16_t)(c->seq & 0x7FFFu));
            c->delay_req_due = false;
        }
    } else {                                                 /* Delay_Resp */
        ptp_receive(&c->x, &m, NULL, f->generation, now);
        try_take(c, now);
    }
}

static void handle_txts(struct ptp_client *c, const struct ptp_mac_txts *t, uint64_t now)
{
    if (t->tag & PROBE_TAG) {
        for (int i = 0; i < PTP_CLIENT_PROBE_SLOTS; i++) {
            if (c->probe[i].used && c->probe[i].tag == t->tag) {
                c->probe[i].p.tx = t->ts;
                c->probe[i].p.tx_generation = t->generation;
                c->probe[i].p.has_tx = true;
                report_probe(c, i);
                return;
            }
        }
        return;
    }
    ptp_transmitted(&c->x, t->tag, t->ts, t->generation, now);
    try_take(c, now);
}

int ptp_client_poll(struct ptp_client *c, uint64_t now_ns)
{
    int handled = 0;
    struct ptp_mac_rx f;
    struct ptp_mac_txts t;
    /* TX timestamps first: a Delay_Resp can only follow our Delay_Req's timestamp. */
    while (handled < 64 && ptp_mac_tx_timestamp(c->io, &t) == PTP_MAC_OK) { handle_txts(c, &t, now_ns); handled++; }
    while (handled < 64 && ptp_mac_receive(c->io, &f) == PTP_MAC_OK) { handle_rx(c, &f, now_ns); handled++; }
    return handled;
}

void ptp_client_flush_probes(struct ptp_client *c)
{
    for (int k = 0; k < PTP_CLIENT_PROBE_SLOTS; k++) {
        int i = (c->probe_next + k) % PTP_CLIENT_PROBE_SLOTS;   /* oldest first */
        if (c->probe[i].used) report_probe(c, i);
    }
}
