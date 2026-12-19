// ptp_host: the PTP slave on the hft05 host. Loads the PTP kernel (.xclbin) onto
// the U55C, connects firmware/ptp_client to the kernel's registers through XRT,
// and runs the event loop. See docs/hft05_bringup.md.
//
//   ptp_host --xclbin ptp.xclbin --info          load, print the hardware state, exit
//   ptp_host --xclbin ptp.xclbin --selftest      send one frame, report its timestamps
//   ptp_host --xclbin ptp.xclbin [-t 600] [-o logs]   run the slave (Ctrl+C to stop)
//   --no-load: use the .xclbin already on the card instead of loading one.
//
// Writes <out>/samples.csv (one line per servo sample) and <out>/board.csv
// (verify/ probe timestamps, the format verify/README.md expects).
#include "xrt/xrt_device.h"
#include "xrt/experimental/xrt_ip.h"

extern "C" {
#include "ptp_client.h"
#include "ptp_mac_drv.h"
#include "ptp_servo_drv.h"
#include "ptp_servo_regs.h"
#include "ptp_wire.h"
}

#include <getopt.h>
#include <signal.h>
#include <time.h>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>

namespace {

constexpr uint32_t MB_ID = 0x100, MB_STATUS = 0x104, MB_RX_COUNT = 0x114, MB_TX_COUNT = 0x118,
                   MB_RX_DROPS = 0x110;

volatile sig_atomic_t stop_requested = 0;
void on_signal(int) { stop_requested = 1; }

uint64_t now_ns()
{
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return uint64_t(ts.tv_sec) * 1000000000ull + uint64_t(ts.tv_nsec);
}

void sleep_us(long us)
{
    timespec ts{us / 1000000, (us % 1000000) * 1000};
    nanosleep(&ts, nullptr);
}

// ---------------------------------------------------------------- register access
uint32_t reg_read(void *ctx, uint32_t off) { return static_cast<xrt::ip *>(ctx)->read_register(off); }
void reg_write(void *ctx, uint32_t off, uint32_t v) { static_cast<xrt::ip *>(ctx)->write_register(off, v); }

// ---------------------------------------------------------------- logging
struct Logs {
    FILE *samples = nullptr, *board = nullptr;
    uint32_t n = 0;
};

void log_sample(void *ctx, const ptp_servo_result *r, ptp_servo_rc rc, uint64_t now)
{
    auto *L = static_cast<Logs *>(ctx);
    L->n++;
    std::printf("sample %5u  offset %14" PRId64 " ns  delay %8" PRId64 " ns  freq %+10.4f ppm%s%s%s\n",
                L->n, r->offset_ns, r->delay_ns, r->freq_scaled_ppm / 65536.0,
                r->locked ? "  locked" : "", r->stepped ? "  STEP" : "",
                rc == PTP_SERVO_CLOCK_ERROR ? "  CLOCK ERROR" : "");
    std::fflush(stdout);
    if (L->samples) {
        std::fprintf(L->samples, "%u,%" PRIu64 ",%" PRId64 ",%" PRId64 ",%.4f,%d,%d,%u\n", L->n, now,
                     r->offset_ns, r->delay_ns, r->freq_scaled_ppm / 65536.0, r->locked, r->stepped,
                     r->generation);
        std::fflush(L->samples);
    }
}

void log_probe(void *ctx, const ptp_client_probe *p)
{
    auto *L = static_cast<Logs *>(ctx);
    if (!L->board) return;
    for (int i = 0; i < 16; i++) std::fprintf(L->board, "%02x", p->id[i]);
    uint64_t rx = p->rx.seconds * 1000000000ull + p->rx.nanoseconds;
    if (p->has_tx) {
        uint64_t tx = p->tx.seconds * 1000000000ull + p->tx.nanoseconds;
        std::fprintf(L->board, ",%" PRIu64 ",%" PRIu64 ",%u,%u\n", rx, tx, p->rx_generation, p->tx_generation);
    } else {
        std::fprintf(L->board, ",%" PRIu64 ",,%u,\n", rx, p->rx_generation);
    }
    std::fflush(L->board);
}

// ---------------------------------------------------------------- modes
void print_info(const ptp_servo_io &io)
{
    uint32_t ver = io.read(io.ctx, PTP_SERVO_VERSION), mb = io.read(io.ctx, MB_ID);
    uint32_t st = io.read(io.ctx, MB_STATUS), clk = io.read(io.ctx, PTP_SERVO_CLK_STATUS);
    auto id = [](uint32_t v) {
        std::string s;
        for (int i = 3; i >= 0; i--) { char c = char(v >> (8 * i)); s += (c >= 32 && c < 127) ? c : '?'; }
        return s;
    };
    std::printf("servo VERSION  0x%08x \"%s\" (expect \"PTS2\")\n", ver, id(ver).c_str());
    std::printf("mailbox ID     0x%08x \"%s\" (expect \"PMB1\")\n", mb, id(mb).c_str());
    std::printf("link           %s\n", (st & 8) ? "UP (CMAC RX aligned)" : "down");
    std::printf("clock          tx %s, rx %s, generation %u\n", (clk & PTP_SERVO_CLK_TX_VALID) ? "valid" : "INVALID",
                (clk & PTP_SERVO_CLK_RX_VALID) ? "valid" : "INVALID", io.read(io.ctx, PTP_SERVO_CLK_EPOCH));
    std::printf("frames         rx %u (dropped %u), tx %u; flags 0x%x\n", io.read(io.ctx, MB_RX_COUNT),
                io.read(io.ctx, MB_RX_DROPS), io.read(io.ctx, MB_TX_COUNT), ptp_mac_flags(&io, false));
}

// One Delay_Req out with a two-step timestamp; in a loopback build it also comes back.
int selftest(const ptp_servo_io &io)
{
    static const uint8_t mac[6] = {0x02, 0, 0, 0, 0, 0x01};
    static const uint8_t port[10] = {0x02, 0, 0, 0xFF, 0xFE, 0, 0, 0x01, 0, 1};
    uint8_t f[14 + 44] = {0x01, 0x1B, 0x19, 0x00, 0x00, 0x00};
    std::memcpy(f + 6, mac, 6);
    f[12] = 0x88; f[13] = 0xF7;
    ptp_delay_req(f + 14, 0, port, 1);
    if (ptp_mac_init(&io, PTP_MAC_FILTER_PTP) != PTP_MAC_OK) { std::printf("selftest: no mailbox\n"); return 1; }
    if (!ptp_mac_link_up(&io)) std::printf("selftest: link is down, the CMAC only sends remote fault: expect no timestamp\n");
    ptp_mac_rc rc = ptp_mac_send(&io, f, sizeof f, true, 0x1234);
    if (rc != PTP_MAC_OK) { std::printf("selftest: send failed: %s\n", ptp_mac_strerror(rc)); return 1; }
    ptp_mac_txts t{};
    ptp_mac_rx r{};
    bool got_t = false, got_r = false;
    for (uint64_t end = now_ns() + 200000000ull; now_ns() < end && !(got_t && got_r);) {
        if (!got_t && ptp_mac_tx_timestamp(&io, &t) == PTP_MAC_OK) got_t = true;
        if (!got_r && ptp_mac_receive(&io, &r) == PTP_MAC_OK) got_r = true;
        sleep_us(100);
    }
    if (got_t) std::printf("TX timestamp   tag 0x%04x  %" PRIu64 ".%09u s  generation %u\n", t.tag, t.ts.seconds, t.ts.nanoseconds, t.generation);
    else       std::printf("TX timestamp   none within 200 ms\n");
    if (got_r) {
        std::printf("RX frame       %u bytes  %" PRIu64 ".%09u s  generation %u  (loopback)\n", r.length, r.ts.seconds, r.ts.nanoseconds, r.generation);
        if (got_t) {
            int64_t d = (int64_t(r.ts.seconds) - int64_t(t.ts.seconds)) * 1000000000ll + int64_t(r.ts.nanoseconds) - int64_t(t.ts.nanoseconds);
            std::printf("RX - TX        %" PRId64 " ns\n", d);
        }
    } else {
        std::printf("RX frame       none (expected unless this is a loopback build)\n");
    }
    return got_t ? 0 : 1;
}

void usage()
{
    std::printf("usage: ptp_host (--xclbin FILE | --no-load) [--device BDF|index] [--info | --selftest]\n"
                "                [-t seconds] [-o out_dir] [--mac 02:00:00:00:00:01] [--domain N]\n");
}

}  // namespace

int main(int argc, char **argv)
{
    std::string xclbin, device = "0", out = ".", mac_s = "02:00:00:00:00:01";
    bool no_load = false, info = false, test = false;
    long seconds = 0;
    int domain = 0;
    static option opts[] = {{"xclbin", 1, 0, 'x'}, {"device", 1, 0, 'd'}, {"no-load", 0, 0, 'n'},
                            {"info", 0, 0, 'i'},   {"selftest", 0, 0, 's'}, {"seconds", 1, 0, 't'},
                            {"out", 1, 0, 'o'},    {"mac", 1, 0, 'm'},     {"domain", 1, 0, 'D'},
                            {"help", 0, 0, 'h'},   {0, 0, 0, 0}};
    for (int c; (c = getopt_long(argc, argv, "x:d:t:o:h", opts, nullptr)) != -1;) {
        switch (c) {
        case 'x': xclbin = optarg; break;
        case 'd': device = optarg; break;
        case 'n': no_load = true; break;
        case 'i': info = true; break;
        case 's': test = true; break;
        case 't': seconds = std::strtol(optarg, nullptr, 0); break;
        case 'o': out = optarg; break;
        case 'm': mac_s = optarg; break;
        case 'D': domain = int(std::strtol(optarg, nullptr, 0)); break;
        default: usage(); return c == 'h' ? 0 : 2;
        }
    }
    if (xclbin.empty() && !no_load) { usage(); return 2; }

    ptp_client_config cfg{};
    unsigned m[6];
    if (std::sscanf(mac_s.c_str(), "%x:%x:%x:%x:%x:%x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) {
        std::fprintf(stderr, "bad --mac\n");
        return 2;
    }
    for (int i = 0; i < 6; i++) cfg.mac[i] = uint8_t(m[i]);
    cfg.domain = uint8_t(domain);
    cfg.exchange_timeout_ns = 500000000ull;
    cfg.echo_probes = true;

    std::unique_ptr<xrt::ip> ip;
    try {
        xrt::device dev = (device.find(':') != std::string::npos) ? xrt::device(device)
                                                                  : xrt::device(unsigned(std::stoul(device)));
        xrt::uuid uuid = no_load ? dev.get_xclbin_uuid() : dev.load_xclbin(xclbin);
        ip = std::make_unique<xrt::ip>(dev, uuid, "ptp_krnl");
    } catch (const std::exception &e) {
        std::fprintf(stderr, "XRT: %s\n", e.what());
        return 1;
    }
    const ptp_servo_io io = {reg_read, reg_write, ip.get()};

    if (info) { print_info(io); return 0; }
    if (test) return selftest(io);

    Logs logs;
    logs.samples = std::fopen((out + "/samples.csv").c_str(), "w");
    logs.board = std::fopen((out + "/board.csv").c_str(), "w");
    if (!logs.samples || !logs.board) { std::fprintf(stderr, "cannot write to %s\n", out.c_str()); return 1; }
    std::fprintf(logs.samples, "sample,host_time_ns,offset_ns,delay_ns,freq_ppm,locked,stepped,generation\n");
    std::fprintf(logs.board, "probe,board_rx_ns,board_tx_ns,rx_generation,tx_generation\n");

    static ptp_client client;   // large (probe slots): not on the stack
    client.on_sample = log_sample;
    client.on_probe = log_probe;
    client.ctx = &logs;
    const char *why = "";
    if (ptp_client_init(&client, &io, &cfg, nullptr, &why) != 0) {
        std::fprintf(stderr, "init failed: %s\n", why);
        return 1;
    }
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    std::printf("PTP slave running (MAC %s, domain %d)%s. Ctrl+C to stop.\n", mac_s.c_str(), domain,
                seconds ? (" for " + std::to_string(seconds) + " s").c_str() : "");

    const uint64_t start = now_ns();
    uint64_t next_status = start;
    bool link = false;
    while (!stop_requested && (!seconds || now_ns() - start < uint64_t(seconds) * 1000000000ull)) {
        uint64_t now = now_ns();
        if (ptp_client_poll(&client, now) == 0) sleep_us(50);
        if (now >= next_status) {
            bool up = ptp_mac_link_up(&io);
            const ptp_client_stats &s = client.stats;
            if (up != link || client.stats.samples == 0)
                std::printf("[%5.0f s] link %s, frames %u, samples %u, ignored %u, timeouts %u\n",
                            (now - start) / 1e9, up ? "up" : "DOWN", s.frames, s.samples, s.ignored, s.timeouts);
            link = up;
            next_status = now + 5000000000ull;
        }
    }
    ptp_client_flush_probes(&client);
    const ptp_client_stats &s = client.stats;
    std::printf("\nframes %u  samples %u  steps %u  stale %u  servo errors %u  ignored %u  decode failures %u\n"
                "timeouts %u  tx busy %u  probes %u (lost %u)  mailbox flags 0x%x\n",
                s.frames, s.samples, s.steps, s.stale, s.servo_errors, s.ignored, s.decode_fail, s.timeouts,
                s.tx_busy, s.probes, s.probes_lost, ptp_mac_flags(&io, false));
    std::fclose(logs.samples);
    std::fclose(logs.board);
    return 0;
}
