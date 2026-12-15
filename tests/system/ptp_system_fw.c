/* End-to-end system simulation, firmware side (DPI-C, runs inside xsim).
 *
 * This is the board's PTP event loop built from the real firmware sources:
 *   ptp_wire.c     decode Sync / Follow_Up / Delay_Resp, encode Delay_Req
 *   ptp_exchange.c assemble one t1..t4 sample per Sync
 *   ptp_servo_drv.c submit it to the hardware servo over AXI-Lite
 *   sync_probe.c   echo the lab verification probes (verify/README.md)
 * tb_ptp_system.sv plays the MAC: it calls fw_rx() for every received frame with
 * the CMAC-style RX timestamp and clock generation, and fw_tx_done() when a frame
 * the firmware sent has left with its TX timestamp. Register accesses and frame
 * transmission go back to the testbench through exported SV tasks/functions.
 *
 * The master's frame encoder (ms_build) is also here but deliberately does not
 * use ptp_wire.c: it is written from the IEEE 1588 message layout so the
 * firmware's decoder is tested against an independent encoder.
 */
#include "../../firmware/ptp_exchange.h"
#include "../../firmware/ptp_servo_drv.h"
#include "../../firmware/sync_probe.h"
#include <stdio.h>
#include <string.h>

/* Exported from tb_ptp_system.sv */
extern int sv_axil_write(int addr, int data);
extern int sv_axil_read(int addr, int *data);
extern void sv_mac_send(const unsigned char *frame, int len, int tag);

#define FRAME_MAX 128
#define ETH_PTP 0x88f7
#define PTP_TAG 1           /* TX timestamp tag of the outstanding Delay_Req */
#define PROBE_TAG0 0x100    /* probe replies use PROBE_TAG0 + probe index */
#define MAX_PROBES 256

static const uint8_t MASTER_MAC[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x0a};
static const uint8_t BOARD_MAC[6]  = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
static const uint8_t PTP_MCAST[6]  = {0x01, 0x1b, 0x19, 0x00, 0x00, 0x00};
/* portIdentity = clockIdentity (8) + portNumber (2), wire order */
static const uint8_t MASTER_PORT[10] = {0x02, 0x00, 0x00, 0xff, 0xfe, 0x00, 0x00, 0x0a, 0x00, 0x01};
static const uint8_t BOARD_PORT[10]  = {0x02, 0x00, 0x00, 0xff, 0xfe, 0x00, 0x00, 0x01, 0x00, 0x01};

/* ------------------------------------------------------------------------- */
/* Register access through the testbench's AXI-Lite master                    */
/* ------------------------------------------------------------------------- */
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
static const struct ptp_servo_io io = {io_read, io_write, NULL};

/* ------------------------------------------------------------------------- */
/* Firmware state                                                            */
/* ------------------------------------------------------------------------- */
static struct ptp_exchange xchg;
static uint16_t req_seq;
static int delay_req_pending;         /* Follow_Up seen, Delay_Req not yet sent */
static FILE *samples_csv, *board_csv;
static int n_samples, n_steps, n_stale, n_errors, n_decode_fail, n_dropped;
static int last_locked;
static long long last_offset, last_delay;
static int last_freq;

struct probe { uint8_t id[16]; long long rx_ns, tx_ns; int rx_gen, tx_gen; int sent; };
static struct probe probes[MAX_PROBES];
static int n_probes;

/* The testbench reads a fixed 128-byte frame: always pass a full buffer. */
static void mac_send(const uint8_t *frame, int len, int tag)
{
    uint8_t buf[FRAME_MAX] = {0};
    memcpy(buf, frame, (size_t)len);
    sv_mac_send(buf, len, tag);
}

static long long tod_ns(long long sec, int ns) { return sec * 1000000000LL + ns; }

static void eth_header(uint8_t *f, const uint8_t dst[6], uint16_t type)
{
    memcpy(f, dst, 6);
    memcpy(f + 6, BOARD_MAC, 6);
    f[12] = (uint8_t)(type >> 8);
    f[13] = (uint8_t)type;
}

/* Feed a finished exchange to the hardware servo. */
static void try_take(long long now, uint32_t generation)
{
    struct ptp_sample s;
    struct ptp_servo_result r;
    if (!ptp_take(&xchg, generation, (uint64_t)now, &s))
        return;
    enum ptp_servo_rc rc = ptp_servo_submit(&io, &s, 1000, &r);
    n_samples++;
    if (rc == PTP_SERVO_STALE) {
        n_stale++;
    } else if (rc != PTP_SERVO_OK) {
        n_errors++;
        printf("  fw: sample %d: %s\n", n_samples, ptp_servo_strerror(rc));
    }
    if (rc == PTP_SERVO_OK || rc == PTP_SERVO_CLOCK_ERROR) {
        if (r.stepped)
            n_steps++;
        last_locked = r.locked;
        last_offset = r.offset_ns;
        last_delay = r.delay_ns;
        last_freq = r.freq_scaled_ppm;
        if (samples_csv)
            fprintf(samples_csv, "%d,%lld,%lld,%lld,%.4f,%d,%d,%u\n", n_samples, now,
                    (long long)r.offset_ns, (long long)r.delay_ns,
                    r.freq_scaled_ppm / 65536.0, r.locked, r.stepped, r.generation);
        printf("  fw: sample %3d  offset %12lld ns  delay %5lld ns  freq %+9.4f ppm%s%s\n",
               n_samples, (long long)r.offset_ns, (long long)r.delay_ns,
               r.freq_scaled_ppm / 65536.0, r.locked ? "  locked" : "",
               r.stepped ? "  STEP" : "");
    }
}

/* ------------------------------------------------------------------------- */
/* DPI imports: called by the testbench                                       */
/* ------------------------------------------------------------------------- */
/* DPI task: returns 0 (not disabled); the result goes to *rc (0 = ready). */
int fw_init(int kp, int ki, int step_thresh_ns, const char *out_dir, int *rc)
{
    struct ptp_servo_config cfg = ptp_servo_defaults;
    char path[512];
    cfg.kp = kp;
    cfg.ki = ki;
    cfg.step_thresh_ns = (uint32_t)step_thresh_ns;
    enum ptp_servo_rc r = ptp_servo_init(&io, &cfg);
    *rc = (int)r;
    if (r != PTP_SERVO_OK) {
        printf("  fw: init failed: %s\n", ptp_servo_strerror(r));
        return 0;
    }
    snprintf(path, sizeof path, "%s/samples.csv", out_dir);
    samples_csv = fopen(path, "w");
    if (samples_csv)
        fprintf(samples_csv, "sample,fw_time_ns,offset_ns,delay_ns,freq_ppm,locked,stepped,generation\n");
    snprintf(path, sizeof path, "%s/board.csv", out_dir);
    board_csv = fopen(path, "w");
    if (!samples_csv || !board_csv)
        *rc = -1;
    return 0;
}

/* A frame arrived. sec/ns/gen: the CMAC RX timestamp and the RX clock generation. */
int fw_rx(const unsigned char *frame, int len, long long sec, int ns, int gen, long long now)
{
    uint16_t type = (uint16_t)(frame[12] << 8 | frame[13]);

    if (type == 0x88b5) {                                   /* verification probe */
        uint8_t reply[34];
        if (n_probes >= MAX_PROBES || !sync_probe_echo(frame, (size_t)len, BOARD_MAC, reply)) {
            n_dropped++;
            return 0;
        }
        struct probe *p = &probes[n_probes];
        memcpy(p->id, frame + 18, 16);
        p->rx_ns = tod_ns(sec, ns);
        p->rx_gen = gen;
        p->tx_ns = -1;
        mac_send(reply, 34, PROBE_TAG0 + n_probes);
        n_probes++;
        return 0;
    }
    if (type != ETH_PTP) {
        n_dropped++;
        return 0;
    }

    struct ptp_message m;
    if (!ptp_decode(frame + 14, (size_t)(len - 14), &m)) {
        n_decode_fail++;
        return 0;
    }
    struct ptp_time rx = {(uint64_t)sec, (uint32_t)ns};
    if (m.type == PTP_SYNC) {
        /* A new exchange per Sync. The generation the exchange belongs to is the
         * clock's current one; ptp_receive drops the Sync if its RX timestamp was
         * taken under an older one. */
        req_seq++;
        ptp_begin(&xchg, MASTER_PORT, BOARD_PORT, 0, req_seq, PTP_TAG,
                  ptp_servo_generation(&io), (uint64_t)(now + 1000000));
        ptp_receive(&xchg, &m, &rx, (uint32_t)gen, (uint64_t)now);
        delay_req_pending = 1;
    } else if (m.type == PTP_FOLLOW_UP) {
        ptp_receive(&xchg, &m, &rx, (uint32_t)gen, (uint64_t)now);
        if (delay_req_pending && xchg.active) {
            uint8_t f[14 + 44];
            eth_header(f, PTP_MCAST, ETH_PTP);
            ptp_delay_req(f + 14, 0, BOARD_PORT, req_seq);
            mac_send(f, (int)sizeof f, PTP_TAG);
            delay_req_pending = 0;
        }
    } else if (m.type == PTP_DELAY_RESP) {
        ptp_receive(&xchg, &m, &rx, (uint32_t)gen, (uint64_t)now);
        try_take(now, (uint32_t)gen);
    }
    return 0;
}

/* A frame the firmware sent has left: TX timestamp and TX clock generation. */
int fw_tx_done(int tag, long long sec, int ns, int gen, long long now)
{
    if (tag == PTP_TAG) {
        struct ptp_time tx = {(uint64_t)sec, (uint32_t)ns};
        ptp_transmitted(&xchg, (uint16_t)tag, tx, (uint32_t)gen, (uint64_t)now);
        try_take(now, (uint32_t)gen);
    } else if (tag >= PROBE_TAG0 && tag < PROBE_TAG0 + n_probes) {
        struct probe *p = &probes[tag - PROBE_TAG0];
        p->tx_ns = tod_ns(sec, ns);
        p->tx_gen = gen;
    }
    return 0;
}

/* Write board.csv (verify/README.md format), close files, report counters. */
int fw_finish(int *samples, int *steps, int *stale, int *errors, int *probes_seen,
              int *locked, long long *offset, long long *delay, int *freq)
{
    if (board_csv) {
        fprintf(board_csv, "probe,board_rx_ns,board_tx_ns,rx_generation,tx_generation\n");
        for (int i = 0; i < n_probes; i++) {
            for (int b = 0; b < 16; b++)
                fprintf(board_csv, "%02x", probes[i].id[b]);
            if (probes[i].tx_ns >= 0)
                fprintf(board_csv, ",%lld,%lld,%d,%d\n", probes[i].rx_ns, probes[i].tx_ns,
                        probes[i].rx_gen, probes[i].tx_gen);
            else
                fprintf(board_csv, ",%lld,,%d,\n", probes[i].rx_ns, probes[i].rx_gen);
        }
        fclose(board_csv);
        board_csv = NULL;
    }
    if (samples_csv) {
        fclose(samples_csv);
        samples_csv = NULL;
    }
    *samples = n_samples;
    *steps = n_steps;
    *stale = n_stale;
    *errors = n_errors + n_decode_fail + n_dropped;
    *probes_seen = n_probes;
    *locked = last_locked;
    *offset = last_offset;
    *delay = last_delay;
    *freq = last_freq;
    if (n_decode_fail || n_dropped)
        printf("  fw: %d frames failed to decode, %d dropped\n", n_decode_fail, n_dropped);
    return 0;
}

/* ------------------------------------------------------------------------- */
/* Master side: frame encoder (independent of firmware/ptp_wire.c)            */
/* ------------------------------------------------------------------------- */
static void put_be(uint8_t *p, unsigned long long v, int n)
{
    for (int i = n - 1; i >= 0; i--) {
        p[i] = (uint8_t)v;
        v >>= 8;
    }
}

/* type: 0 Sync, 8 Follow_Up, 9 Delay_Resp. Returns the frame length.
 * correction: correctionField, signed 2^-16 ns. requester: Delay_Resp only. */
int ms_build(int type, int seq, long long sec, int ns, long long correction,
             const unsigned char *requester, unsigned char *frame)
{
    static const int control[10] = {0, 1, 0, 0, 0, 0, 0, 0, 2, 3};
    int body = type == 9 ? 54 : 44;
    uint8_t *p = frame + 14;
    memset(frame, 0, FRAME_MAX);
    memcpy(frame, PTP_MCAST, 6);
    memcpy(frame + 6, MASTER_MAC, 6);
    frame[12] = 0x88;
    frame[13] = 0xf7;
    p[0] = (uint8_t)type;                       /* transportSpecific 0 | messageType */
    p[1] = 2;                                   /* versionPTP */
    put_be(p + 2, (unsigned long long)body, 2); /* messageLength */
    p[4] = 0;                                   /* domainNumber */
    p[6] = type == 0 ? 0x02 : 0x00;             /* flagField[0]: twoStepFlag on Sync */
    put_be(p + 8, (unsigned long long)correction, 8);
    memcpy(p + 20, MASTER_PORT, 10);            /* sourcePortIdentity */
    put_be(p + 30, (unsigned long long)seq, 2); /* sequenceId */
    p[32] = (uint8_t)control[type];             /* controlField */
    p[33] = type == 9 ? 0x7f : 0x00;            /* logMessageInterval */
    put_be(p + 34, (unsigned long long)sec, 6); /* originTimestamp / receiveTimestamp */
    put_be(p + 40, (unsigned long long)ns, 4);
    if (type == 9)
        memcpy(p + 44, requester, 10);          /* requestingPortIdentity */
    return 14 + body;
}

/* Master side: verification probe request (verify/master.py layout). */
int ms_probe(const unsigned char *id, unsigned char *frame)
{
    memset(frame, 0, FRAME_MAX);
    memcpy(frame, BOARD_MAC, 6);
    memcpy(frame + 6, MASTER_MAC, 6);
    frame[12] = 0x88;
    frame[13] = 0xb5;
    frame[14] = 'P';
    frame[15] = 'T';
    frame[16] = 'V';
    frame[17] = 1;
    memcpy(frame + 18, id, 16);
    return 34;
}
