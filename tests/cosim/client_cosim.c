/* DPI-C side of tests/cosim/tb_client_cosim.sv: the PTP slave event loop
 * (firmware/ptp_client.c) against the real RTL (ptp_nic_core), with a two-step
 * E2E master written here. The master's encoder is independent of ptp_wire.c.
 *
 * Master time = simulation time + MOFF. The board's clock starts at 0, so the
 * first sample must step it; later samples must measure the link delay and a
 * small offset. Probes and frames the client must ignore are mixed in.
 */
#include "../../firmware/ptp_client.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern int sv_axil_write(int addr, int data);
extern int sv_axil_read(int addr, int *data);
extern int sv_wait_cycles(int n);
extern double sv_now_ns(void);
extern void sv_rx_byte(int b);
extern void sv_rx_send(void);
extern int sv_tx_len(void);
extern int sv_tx_byte(int i);
extern double sv_tx_time_ns(void);
extern void sv_tx_pop(void);

static int failures;
#define CHECK(c) do { if (!(c)) { failures++; \
    printf("  FAIL line %d: %s\n", __LINE__, #c); } } while (0)

#define N_SYNC      14
#define INTERVAL_NS 100000LL                       /* 100 us between Syncs */
static const int64_t MOFF = 1000LL * 1000000000LL + 500000000LL;   /* master is 1000.5 s ahead */

static const uint8_t BOARD_MAC[6]   = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };
static const uint8_t MASTER_MAC[6]  = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x0A };
static const uint8_t PTP_MCAST[6]   = { 0x01, 0x1B, 0x19, 0x00, 0x00, 0x00 };
static const uint8_t MASTER_PORT[10] = { 0x02, 0x00, 0x00, 0xFF, 0xFE, 0x00, 0x00, 0x0A, 0x00, 0x01 };
static const uint8_t BOARD_PORT[10]  = { 0x02, 0x00, 0x00, 0xFF, 0xFE, 0x00, 0x00, 0x01, 0x00, 0x01 };

/* ------------------------------------------------------------------ register io */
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

static int64_t now_ns(void) { return (int64_t)llround(sv_now_ns()); }
static int64_t master_time(double sim_ns) { return (int64_t)llround(sim_ns) + MOFF; }

/* ------------------------------------------------------------------ master */
static double link_ns;
static int n_resp, n_probe_replies, n_other_tx, bad_req_port;
static uint8_t probe_ids[2][16];

static void inject(const uint8_t *f, size_t n)
{
    for (size_t i = 0; i < n; i++) sv_rx_byte(f[i]);
    sv_rx_send();
}

static void put_be(uint8_t *p, uint64_t v, int n)
{
    for (int i = n - 1; i >= 0; i--) { p[i] = (uint8_t)v; v >>= 8; }
}

/* type 0 Sync, 8 Follow_Up, 9 Delay_Resp, 0xB Announce */
static size_t ptp_msg(uint8_t *f, int type, uint16_t seq, int64_t t_ns, const uint8_t *req)
{
    size_t len = type == 9 ? 54 : type == 0xB ? 64 : 44;
    memset(f, 0, 14 + len);
    memcpy(f, PTP_MCAST, 6);
    memcpy(f + 6, MASTER_MAC, 6);
    f[12] = 0x88; f[13] = 0xF7;
    uint8_t *p = f + 14;
    p[0] = (uint8_t)type;
    p[1] = 2;
    put_be(p + 2, len, 2);
    if (type == 0) p[6] = 0x02;                                /* twoStepFlag */
    memcpy(p + 20, MASTER_PORT, 10);
    put_be(p + 30, seq, 2);
    p[32] = type == 0 ? 0 : type == 8 ? 2 : type == 9 ? 3 : 5;
    put_be(p + 34, (uint64_t)(t_ns / 1000000000LL), 6);
    put_be(p + 40, (uint64_t)(t_ns % 1000000000LL), 4);
    if (req) memcpy(p + 44, req, 10);
    return 14 + len;
}

static void probe(int k)
{
    uint8_t f[34] = { 0 };
    memcpy(f, BOARD_MAC, 6);
    memcpy(f + 6, MASTER_MAC, 6);
    f[12] = 0x88; f[13] = 0xB5; f[14] = 'P'; f[15] = 'T'; f[16] = 'V'; f[17] = 1;
    for (int i = 0; i < 16; i++) probe_ids[k][i] = (uint8_t)(0xA0 + 16 * k + i);
    memcpy(f + 18, probe_ids[k], 16);
    inject(f, sizeof f);
}

/* Everything the board transmitted: answer Delay_Reqs, check probe replies. */
static void master_tx(void)
{
    int n;
    while ((n = sv_tx_len()) != 0) {
        uint8_t f[256];
        for (int i = 0; i < n && i < (int)sizeof f; i++) f[i] = (uint8_t)sv_tx_byte(i);
        double t = sv_tx_time_ns();
        sv_tx_pop();
        if (n >= 58 && f[12] == 0x88 && f[13] == 0xF7 && (f[14] & 0x0F) == 1) {   /* Delay_Req */
            if (memcmp(f + 6, BOARD_MAC, 6) || memcmp(f + 14 + 20, BOARD_PORT, 10)) bad_req_port++;
            uint16_t seq = (uint16_t)(f[14 + 30] << 8 | f[14 + 31]);
            uint8_t r[14 + 54];
            inject(r, ptp_msg(r, 9, seq, master_time(t + link_ns), f + 14 + 20));
            n_resp++;
        } else if (n >= 34 && f[12] == 0x88 && f[13] == 0xB5 && f[17] == 2 &&
                   !memcmp(f, MASTER_MAC, 6) && !memcmp(f + 6, BOARD_MAC, 6)) {
            n_probe_replies++;
        } else {
            n_other_tx++;
        }
    }
}

/* ------------------------------------------------------------------ client side */
static struct ptp_client C;
static struct ptp_servo_result samples[64];
static int n_samples;
static struct ptp_client_probe probes[4];
static int n_probes;

static void on_sample(void *ctx, const struct ptp_servo_result *r, enum ptp_servo_rc rc, uint64_t now)
{
    (void)ctx; (void)now;
    if (rc != PTP_SERVO_OK) printf("  sample rc %s\n", ptp_servo_strerror(rc));
    printf("  [client] sample %2d  offset %15lld ns  delay %5lld ns  freq %+8.3f ppm%s%s\n",
           n_samples, (long long)r->offset_ns, (long long)r->delay_ns,
           r->freq_scaled_ppm / 65536.0, r->locked ? "  locked" : "", r->stepped ? "  STEP" : "");
    if (n_samples < 64) samples[n_samples++] = *r;
}

static void on_probe(void *ctx, const struct ptp_client_probe *p)
{
    (void)ctx;
    if (n_probes < 4) probes[n_probes++] = *p;
}

static void run_until(int64_t t)
{
    while (now_ns() < t) {
        ptp_client_poll(&C, (uint64_t)now_ns());
        master_tx();
        sv_wait_cycles(30);
    }
}

int c_client_cosim_main(double link, int *out_failures)
{
    link_ns = link;
    printf("[client] master %.1f s ahead, link %.1f ns each way, %d Syncs every %lld us\n",
           MOFF / 1e9, link_ns, N_SYNC, INTERVAL_NS / 1000);

    struct ptp_client_config cfg = { .domain = 0, .exchange_timeout_ns = 80000, .echo_probes = true };
    memcpy(cfg.mac, BOARD_MAC, 6);
    struct ptp_servo_config scfg = ptp_servo_defaults;
    scfg.kp *= 500;                       /* as tests/system: gains for a short sync interval */
    scfg.ki *= 500;
    const char *why = "";
    C.on_sample = on_sample;
    C.on_probe = on_probe;
    int rc = ptp_client_init(&C, &IO, &cfg, &scfg, &why);
    if (rc != 0) printf("  init failed: %s\n", why);
    CHECK(rc == 0);
    CHECK(C.on_sample == on_sample);      /* init keeps the callbacks */
    CHECK(!memcmp(C.port, BOARD_PORT, 10));

    int64_t start = now_ns() + 2000;
    for (int n = 0; n < N_SYNC; n++) {
        run_until(start + n * INTERVAL_NS);
        if (n == 2) probe(0);
        if (n == 5) {                     /* must be ignored: Announce (software), IPv4 (hardware) */
            uint8_t a[14 + 64], ip[60] = { 0 };
            inject(a, ptp_msg(a, 0xB, 7, master_time(sv_now_ns()), NULL));
            memcpy(ip, BOARD_MAC, 6); memcpy(ip + 6, MASTER_MAC, 6); ip[12] = 0x08;
            inject(ip, sizeof ip);
        }
        if (n == 8) probe(1);
        uint8_t s[14 + 44], fu[14 + 44];
        int64_t t1 = master_time(sv_now_ns());
        inject(s, ptp_msg(s, 0, (uint16_t)n, 0, NULL));
        inject(fu, ptp_msg(fu, 8, (uint16_t)n, t1, NULL));
    }
    run_until(start + N_SYNC * INTERVAL_NS);
    ptp_client_flush_probes(&C);

    const struct ptp_client_stats *st = &C.stats;
    printf("[client] frames %u samples %u steps %u stale %u errors %u ignored %u decode_fail %u "
           "timeouts %u tx_busy %u probes %u lost %u\n", st->frames, st->samples, st->steps,
           st->stale, st->servo_errors, st->ignored, st->decode_fail, st->timeouts, st->tx_busy,
           st->probes, st->probes_lost);

    /* exchanges */
    CHECK(n_resp == N_SYNC);              /* a Delay_Req after every Follow_Up */
    CHECK(bad_req_port == 0);
    CHECK(n_samples == N_SYNC);
    CHECK(st->steps == 1 && st->stale == 0 && st->servo_errors == 0);
    CHECK(st->decode_fail == 0 && st->timeouts == 0 && st->tx_busy == 0);
    CHECK(n_samples > 0 && samples[0].stepped);
    CHECK(n_samples > 0 && llabs(samples[0].offset_ns + MOFF) < 1000000);   /* board ~0, master 1000.5 s */
    int64_t worst_late = 0;
    for (int i = 1; i < n_samples; i++) {
        CHECK(!samples[i].stepped);
        CHECK(llabs(samples[i].delay_ns - (int64_t)llround(link_ns)) <= 10);
        if (i >= N_SYNC - 6 && llabs(samples[i].offset_ns) > worst_late) worst_late = llabs(samples[i].offset_ns);
    }
    printf("[client] worst |offset| over the last 6 samples: %lld ns\n", (long long)worst_late);
    CHECK(worst_late <= 20);

    /* probes */
    CHECK(n_probe_replies == 2 && n_probes == 2 && st->probes == 2 && st->probes_lost == 0);
    for (int k = 0; k < n_probes && k < 2; k++) {
        CHECK(!memcmp(probes[k].id, probe_ids[k], 16));
        CHECK(probes[k].has_tx);
        CHECK(probes[k].rx_generation == probes[k].tx_generation);
        int64_t turn = ((int64_t)probes[k].tx.seconds - (int64_t)probes[k].rx.seconds) * 1000000000LL
                       + (int64_t)probes[k].tx.nanoseconds - (int64_t)probes[k].rx.nanoseconds;
        printf("[client] probe %d: board turnaround %lld ns\n", k, (long long)turn);
        CHECK(turn > 0 && turn < 1000000);
    }

    /* everything else */
    CHECK(st->ignored == 1);              /* the Announce; IPv4 never reached software */
    CHECK(st->frames == 3u * N_SYNC + 3u);   /* Sync + Follow_Up + Delay_Resp each, 2 probes, Announce */
    CHECK(n_other_tx == 0);
    CHECK(ptp_mac_flags(&IO, false) == 0);

    *out_failures = failures;
    return 0;
}
