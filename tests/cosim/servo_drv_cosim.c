/* DPI-C side of tests/cosim/tb_servo_drv_cosim.sv: the firmware driver
 * (firmware/ptp_servo_drv.c) running against the real RTL in xsim. Register
 * accesses go through SV tasks that drive the DUT's AXI-Lite port.
 * Expected values below are worked out by hand from the RTL arithmetic
 * (ptp_servo_core: floor of the halves; PI out = -floor((kp*off + I) / 2^16)).
 */
#include "../../firmware/ptp_servo_drv.h"
#include "../../firmware/ptp_servo_regs.h"
#include <stdio.h>

/* exported from the SV testbench */
extern int sv_axil_write(int addr, int data);
extern int sv_axil_read(int addr, int *data);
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

static struct ptp_sample mk(uint64_t s1, uint32_t n1, uint64_t s2, uint32_t n2,
                            uint64_t s3, uint32_t n3, uint64_t s4, uint32_t n4, uint32_t gen)
{
    struct ptp_sample s = {0};
    s.t1.seconds = s1; s.t1.nanoseconds = n1;
    s.t2.seconds = s2; s.t2.nanoseconds = n2;
    s.t3.seconds = s3; s.t3.nanoseconds = n3;
    s.t4.seconds = s4; s.t4.nanoseconds = n4;
    s.generation = gen;
    return s;
}

int c_cosim_main(int *result)
{
    struct ptp_servo_config cfg = ptp_servo_defaults;
    struct ptp_servo_result r;
    struct ptp_sample a, b;
    enum ptp_servo_rc rc;
    uint32_t g0, g;
    long long sec;

    printf("[1] init against the real register block (VERSION PTS2, defaults)\n");
    CHECK(ptp_servo_init(&IO, NULL) == PTP_SERVO_OK);
    CHECK(io_read(0, PTP_SERVO_KP) == 3006493u && io_read(0, PTP_SERVO_CTRL) == 1u);
    g0 = ptp_servo_generation(&IO);
    CHECK(sv_tod_seconds() == 0);           /* clock starts at 0 after reset */

    printf("[2] FPGA at epoch 0, master at 1.7e9 s: servo steps the real clock\n");
    /* d21 = 500 - 1.7e18, d43 = 1.7e18 + 500 -> offset -1.7e18, delay 500 */
    a = mk(1700000000, 1000, 0, 1500, 0, 900000, 1700000000, 900500, g0);
    rc = ptp_servo_submit(&IO, &a, 1000, &r);
    CHECK(rc == PTP_SERVO_OK);
    CHECK(r.stepped && r.locked && r.offset_ns == -1700000000000000000LL && r.delay_ns == 500);
    CHECK(r.generation == g0 + 1);
    sec = sv_tod_seconds();
    printf("    clock now at %lld s, generation %u -> %u\n", sec, (unsigned)g0, (unsigned)r.generation);
    CHECK(sec == 1700000000LL);

    printf("[3] the same exchange again: its timestamps are pre-step, dropped\n");
    CHECK(ptp_servo_submit(&IO, &a, 1000, &r) == PTP_SERVO_STALE);

    printf("[4] small offset with correctionFields: PI path, exact frequency\n");
    /* t1' = 1000 + round(3.5) = 1004, t4' = 900400 - 20 = 900380
     * d21 = 596, d43 = 380 -> offset 108, delay 488
     * I = ki*108 = 139157676 (integrator was reset by the step), P = kp*108 = 324701244
     * freq = -floor(463858920 / 65536) = -7077 */
    b = mk(100, 1000, 100, 1600, 100, 900000, 100, 900400, g0 + 1);
    b.sync_correction = 3 * 65536 + 32768;
    b.response_correction = 20 * 65536;
    CHECK(ptp_servo_submit(&IO, &b, 1000, &r) == PTP_SERVO_OK);
    CHECK(r.offset_ns == 108 && r.delay_ns == 488 && !r.stepped && r.locked);
    CHECK(r.freq_scaled_ppm == -7077 && r.generation == g0 + 1);
    CHECK(io_read(0, PTP_SERVO_T(0) + PTP_SERVO_T_NS) == 1004u);
    CHECK(io_read(0, PTP_SERVO_T(3) + PTP_SERVO_T_NS) == 900380u);

    printf("[5] software control refused while the hardware servo is on\n");
    CHECK(ptp_servo_sw_freq(&IO, 1) == PTP_SERVO_NOT_ALLOWED);
    CHECK(ptp_servo_sw_step(&IO, 1, 1000, &g) == PTP_SERVO_NOT_ALLOWED);

    printf("[6] software servo mode: step +2.5 s, rejected step, frequency\n");
    cfg.enable = false;
    CHECK(ptp_servo_init(&IO, &cfg) == PTP_SERVO_OK);
    sec = sv_tod_seconds();
    CHECK(ptp_servo_sw_step(&IO, 2500000000LL, 1000, &g) == PTP_SERVO_OK);
    CHECK(g == g0 + 2);
    CHECK(sv_tod_seconds() >= sec + 2 && sv_tod_seconds() <= sec + 3);
    rc = ptp_servo_sw_step(&IO, -9000000000000000000LL, 1000, &g);  /* below 0 s */
    CHECK(rc == PTP_SERVO_CLOCK_ERROR && g == g0 + 2);
    CHECK(io_read(0, PTP_SERVO_CLK_ERR_CNT) == 1u);
    CHECK((io_read(0, PTP_SERVO_CLK_STATUS) & PTP_SERVO_CLK_CMD_ERROR) == 0);  /* cleared */
    CHECK(ptp_servo_sw_freq(&IO, 6553600) == PTP_SERVO_OK);
    CHECK(io_read(0, PTP_SERVO_FREQ_OUT) == 6553600u);

    printf("[7] measure only (servo off): offset/delay computed, clock untouched\n");
    b.generation = g;
    CHECK(ptp_servo_submit(&IO, &b, 1000, &r) == PTP_SERVO_OK);
    CHECK(r.offset_ns == 108 && r.delay_ns == 488 && !r.stepped);
    CHECK(r.freq_scaled_ppm == 6553600 && r.generation == g);

    *result = failures;
    return 0;
}
