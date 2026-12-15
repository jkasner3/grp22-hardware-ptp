/* Host test for firmware/ptp_servo_drv.c against a fake of rtl/ptp_servo_axil.sv.
 *
 *   gcc -std=c11 -Wall -Wextra -Werror firmware/ptp_servo_drv.c firmware/ptp_exchange.c \
 *       firmware/ptp_wire.c tests/servo_drv_test.c -o servo_drv_test && ./servo_drv_test
 *
 * The fake implements the register map, the servo's offset/delay arithmetic and
 * step decision (exactly as ptp_servo_core: floor of the halves), done after a few
 * STATUS polls, and a clock that is busy for a few polls per step, then bumps the
 * epoch or rejects the step. It does not model the PI arithmetic (that is checked
 * bit-for-bit against the RTL in tb/tb_ptp_servo_vectors.sv on joe/servo-rtl).
 */
#define __USE_MINGW_ANSI_STDIO 1
#include "../firmware/ptp_servo_drv.h"
#include "../firmware/ptp_servo_regs.h"
#include "../firmware/ptp_exchange.h"
#include "../firmware/ptp_wire.h"
#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(c) do { if (!(c)) { failures++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* ------------------------------------------------------------------ fake */
struct fake {
    uint32_t version, ctrl, kp, ki, max_freq, first_step, step_thresh;
    uint32_t t[4][3];
    uint32_t sw_step_lo, freq_out, count;
    int64_t offset, delay;
    bool locked, stepped, neg, done, overrun, busy_core;
    int done_in;                   /* STATUS polls until done */
    uint32_t epoch, clk_err_cnt;
    bool cmd_error, step_pending, reject_steps;
    int step_busy_in;              /* CLK_STATUS polls the step stays busy */
    bool never_done, force_overrun;
    int cmd_writes, reads, writes;
};

static int64_t ts_ns(const uint32_t t[3])
{
    return (int64_t)(((uint64_t)t[2] << 32) | t[1]) * 1000000000LL + t[0];
}

static int64_t half_floor(int64_t x) { return x >= 0 ? x / 2 : -((-x + 1) / 2); }

static void fake_step(struct fake *f)
{
    f->step_pending = true;
    f->step_busy_in = 3;
}

static void fake_cmd(struct fake *f)
{
    f->cmd_writes++;
    if (f->busy_core) { f->overrun = true; return; }
    int64_t d21 = ts_ns(f->t[1]) - ts_ns(f->t[0]);
    int64_t d43 = ts_ns(f->t[3]) - ts_ns(f->t[2]);
    f->offset = half_floor(d21 - d43);
    f->delay = half_floor(d21 + d43);
    f->neg = f->delay < 0;
    f->busy_core = true;
    f->done_in = 2;
    f->stepped = false;
    f->count++;
    if (f->force_overrun)
        f->overrun = true;
    if (!(f->ctrl & PTP_SERVO_CTRL_EN))
        return;
    uint64_t mag = f->offset < 0 ? (uint64_t)-f->offset : (uint64_t)f->offset;
    if ((!f->locked && f->first_step && mag > f->first_step) ||
        (f->locked && f->step_thresh && mag > f->step_thresh)) {
        f->stepped = true;
        fake_step(f);
    } else {
        f->freq_out = (uint32_t)(int32_t)-f->offset;   /* placeholder, not the PI */
    }
    f->locked = true;
}

static uint32_t fake_read(void *ctx, uint32_t off)
{
    struct fake *f = ctx;
    f->reads++;
    if (off >= 0x20 && off < 0x60 && (off & 0xF) < 0xC)
        return f->t[(off - 0x20) / 16][(off & 0xF) / 4];
    switch (off) {
    case PTP_SERVO_CTRL:      return f->ctrl & PTP_SERVO_CTRL_EN;
    case PTP_SERVO_STATUS:
        if (f->busy_core && !f->never_done && --f->done_in <= 0) {
            f->busy_core = false;
            f->done = true;
        }
        return (f->busy_core ? PTP_SERVO_ST_BUSY : 0) | (f->locked ? PTP_SERVO_ST_LOCKED : 0) |
               (f->stepped ? PTP_SERVO_ST_STEPPED : 0) | (f->neg ? PTP_SERVO_ST_NEG_DELAY : 0) |
               (f->done ? PTP_SERVO_ST_DONE : 0) | (f->overrun ? PTP_SERVO_ST_OVERRUN : 0);
    case PTP_SERVO_KP:        return f->kp;
    case PTP_SERVO_KI:        return f->ki;
    case PTP_SERVO_MAX_FREQ:  return f->max_freq;
    case PTP_SERVO_FIRST_STEP:  return f->first_step;
    case PTP_SERVO_STEP_THRESH: return f->step_thresh;
    case PTP_SERVO_VERSION:   return f->version;
    case PTP_SERVO_SAMPLE_CNT: return f->count;
    case PTP_SERVO_FREQ_OUT:  return f->freq_out;
    case PTP_SERVO_OFFSET_LO: return (uint32_t)(uint64_t)f->offset;
    case PTP_SERVO_OFFSET_HI: return (uint32_t)((uint64_t)f->offset >> 32);
    case PTP_SERVO_DELAY_LO:  return (uint32_t)(uint64_t)f->delay;
    case PTP_SERVO_DELAY_HI:  return (uint32_t)((uint64_t)f->delay >> 32);
    case PTP_SERVO_SW_STEP_LO: return f->sw_step_lo;
    case PTP_SERVO_CLK_EPOCH: return f->epoch;
    case PTP_SERVO_CLK_STATUS:
        if (f->step_pending && --f->step_busy_in <= 0) {
            f->step_pending = false;
            if (f->reject_steps) { f->cmd_error = true; f->clk_err_cnt++; }
            else f->epoch++;
        }
        return PTP_SERVO_CLK_TX_VALID | PTP_SERVO_CLK_RX_VALID |
               (f->step_pending ? PTP_SERVO_CLK_STEP_BUSY : 0) |
               (f->cmd_error ? PTP_SERVO_CLK_CMD_ERROR : 0);
    case PTP_SERVO_CLK_ERR_CNT: return f->clk_err_cnt;
    default:                  return 0;
    }
}

static void fake_write(void *ctx, uint32_t off, uint32_t v)
{
    struct fake *f = ctx;
    f->writes++;
    if (off >= 0x20 && off < 0x60 && (off & 0xF) < 0xC) {
        f->t[(off - 0x20) / 16][(off & 0xF) / 4] = (off & 0xF) == 8 ? (v & 0xFFFF) : v;
        return;
    }
    switch (off) {
    case PTP_SERVO_CTRL:
        f->ctrl = v & PTP_SERVO_CTRL_EN;
        if (v & PTP_SERVO_CTRL_RESET) f->locked = false;
        break;
    case PTP_SERVO_STATUS:
        if (v & PTP_SERVO_ST_DONE) f->done = false;
        if (v & PTP_SERVO_ST_OVERRUN) f->overrun = false;
        break;
    case PTP_SERVO_KP:          f->kp = v; break;
    case PTP_SERVO_KI:          f->ki = v; break;
    case PTP_SERVO_MAX_FREQ:    f->max_freq = v; break;
    case PTP_SERVO_FIRST_STEP:  f->first_step = v; break;
    case PTP_SERVO_STEP_THRESH: f->step_thresh = v; break;
    case PTP_SERVO_CMD:         if (v & 1) fake_cmd(f); break;
    case PTP_SERVO_SW_FREQ:     if (!(f->ctrl & PTP_SERVO_CTRL_EN)) f->freq_out = v; break;
    case PTP_SERVO_SW_STEP_LO:  f->sw_step_lo = v; break;
    case PTP_SERVO_SW_STEP_HI:  if (!(f->ctrl & PTP_SERVO_CTRL_EN)) fake_step(f); break;
    case PTP_SERVO_CLK_STATUS:  if (v & PTP_SERVO_CLK_CMD_ERROR) f->cmd_error = false; break;
    default: break;
    }
}

static struct fake F;
static const struct ptp_servo_io IO = { fake_read, fake_write, &F };

static void fresh(void)
{
    memset(&F, 0, sizeof F);
    F.version = PTP_SERVO_VERSION_PTS2;
    F.epoch = 7;
    CHECK(ptp_servo_init(&IO, NULL) == PTP_SERVO_OK);
}

static struct ptp_sample sample(uint64_t s1, uint32_t n1, uint64_t s2, uint32_t n2,
                                uint64_t s3, uint32_t n3, uint64_t s4, uint32_t n4)
{
    struct ptp_sample s = {0};
    s.t1 = (struct ptp_time){s1, n1};
    s.t2 = (struct ptp_time){s2, n2};
    s.t3 = (struct ptp_time){s3, n3};
    s.t4 = (struct ptp_time){s4, n4};
    s.generation = F.epoch;
    return s;
}

/* ------------------------------------------------------------------ tests */
static void test_corrections(void)
{
    struct ptp_sample s = sample(100, 500, 100, 1000, 100, 2000, 100, 2600);
    struct ptp_time t1, t4;
    printf("[1] correctionField rounding, carries and range checks\n");

    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_OK);
    CHECK(t1.seconds == 100 && t1.nanoseconds == 500 && t4.nanoseconds == 2600);

    s.sync_correction = 65536;            /* 1.0 ns  */
    s.follow_correction = 32768;          /* +0.5 ns: total 1.5 -> 2 (halves up) */
    s.response_correction = 157286;       /* 2.4 ns -> 2 */
    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_OK);
    CHECK(t1.nanoseconds == 502 && t4.nanoseconds == 2598);

    s.sync_correction = -98304; s.follow_correction = 0;    /* -1.5 -> -1 (halves up) */
    s.response_correction = -98305;                         /* -1.50002 -> -2: t4 += 2 */
    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_OK);
    CHECK(t1.nanoseconds == 499 && t4.nanoseconds == 2602);

    s = sample(99, 999999999, 100, 0, 100, 10, 100, 3);
    s.sync_correction = 3 * 65536;                          /* carry into seconds */
    s.response_correction = 5 * 65536;                      /* borrow from seconds */
    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_OK);
    CHECK(t1.seconds == 100 && t1.nanoseconds == 2);
    CHECK(t4.seconds == 99 && t4.nanoseconds == 999999998);

    s.sync_correction = 65536LL * 1000000000LL;             /* exactly +1 s */
    s.response_correction = 0;
    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_OK);
    CHECK(t1.seconds == 100 && t1.nanoseconds == 999999999);

    s = sample(0, 0, 0, 10, 0, 20, 0, 0);
    s.response_correction = 65536;                          /* t4 would go below 0 s */
    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_BAD_SAMPLE);
    s.response_correction = 0;
    s.sync_correction = INT64_MAX; s.follow_correction = 1; /* sum overflows */
    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_BAD_SAMPLE);
    s.follow_correction = 0;
    s.sync_correction = INT64_MIN;                          /* t1 below 0 s */
    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_BAD_SAMPLE);
    s = sample(0, 0, 0, 1000000000u, 0, 0, 0, 0);           /* ns field out of range */
    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_BAD_SAMPLE);
    s = sample(1ULL << 48, 0, 0, 0, 0, 0, 0, 0);            /* seconds beyond 48 bits */
    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_BAD_SAMPLE);
    s = sample((1ULL << 48) - 1, 999999999, 0, 0, 0, 0, 0, 0);
    s.sync_correction = 65536;                              /* carries past 2^48 s */
    CHECK(ptp_servo_corrected(&s, &t1, &t4) == PTP_SERVO_BAD_SAMPLE);
}

static void test_init(void)
{
    struct ptp_servo_config c = ptp_servo_defaults;
    printf("[2] init: version check, config, defaults = RTL reset values\n");
    memset(&F, 0, sizeof F);
    F.version = 0x50545331;               /* old PTS1 block */
    CHECK(ptp_servo_init(&IO, NULL) == PTP_SERVO_BAD_VERSION);
    CHECK(F.writes == 0);

    fresh();
    CHECK(F.kp == 3006493 && F.ki == 1288497 && F.max_freq == 13107200);
    CHECK(F.first_step == 20000 && F.step_thresh == 0 && F.ctrl == PTP_SERVO_CTRL_EN);
    CHECK(ptp_servo_gain(0.7) == 3006477 && ptp_servo_gain(0.3) == 1288490);
    CHECK(ptp_servo_gain(-0.5) == -2147484 && ptp_servo_gain(1e9) == INT32_MAX);

    c.kp = ptp_servo_gain(0.5); c.ki = ptp_servo_gain(0.1); c.enable = false;
    F.locked = true;
    CHECK(ptp_servo_init(&IO, &c) == PTP_SERVO_OK);
    CHECK(F.kp == 2147484 && F.ki == 429497 && F.ctrl == 0 && !F.locked);
}

static void test_submit_pi(void)
{
    struct ptp_servo_result r;
    struct ptp_sample s = sample(1700000000, 1000, 1700000000, 1600, 1700000000, 900000,
                                 1700000000, 900400);
    printf("[3] submit: registers written, offset/delay/flags read back, no step\n");
    fresh();
    s.sync_correction = 10 * 65536;       /* t1 -> 1010 */
    s.response_correction = 20 * 65536;   /* t4 -> 900380 */
    CHECK(ptp_servo_submit(&IO, &s, 100, &r) == PTP_SERVO_OK);
    CHECK(F.t[0][0] == 1010 && F.t[0][1] == 1700000000u && F.t[0][2] == 0);
    CHECK(F.t[1][0] == 1600 && F.t[2][0] == 900000 && F.t[3][0] == 900380);
    /* d21 = 590, d43 = 380 -> offset 105, delay 485 */
    CHECK(r.offset_ns == 105 && r.delay_ns == 485);
    CHECK(r.locked && !r.stepped && !r.neg_delay);
    CHECK(r.freq_scaled_ppm == -105 && r.sample_count == 1);
    CHECK(r.generation == s.generation && F.cmd_writes == 1);
    CHECK(!F.done);                       /* done cleared for the next sample */

    /* Seconds above 2^32 go to SEC_HI; a large negative 64-bit offset comes back
     * sign-correct through OFFSET_LO/HI. (S < 2^33: the RTL saturates beyond that.) */
    {
        const uint64_t S = 0x100000ABCULL;
        F.first_step = 0;                 /* measure through the PI path, no step */
        s = sample(S, 0, 0, 1000, 0, 2000, S, 3000);
        CHECK(ptp_servo_submit(&IO, &s, 100, &r) == PTP_SERVO_OK);
        CHECK(F.t[0][2] == 0x1 && F.t[0][1] == 0x00000ABCu && F.t[3][2] == 0x1);
        CHECK(r.offset_ns == -(int64_t)S * 1000000000LL && r.delay_ns == 1000);
    }
}

static void test_generation_and_steps(void)
{
    struct ptp_servo_result r;
    struct ptp_sample s = sample(1700000000, 0, 0, 1000, 0, 2000, 1700000000, 3000);
    uint32_t g0;
    printf("[4] steps: wait for the clock, new generation, stale samples dropped\n");
    fresh();
    g0 = F.epoch;

    s.generation = g0 - 1;                /* taken before some earlier step */
    CHECK(ptp_servo_submit(&IO, &s, 100, &r) == PTP_SERVO_STALE);
    CHECK(F.cmd_writes == 0 && r.generation == g0);

    s.generation = g0;                    /* slave at epoch 0: first sample steps */
    CHECK(ptp_servo_submit(&IO, &s, 100, &r) == PTP_SERVO_OK);
    CHECK(r.stepped && r.generation == g0 + 1 && F.epoch == g0 + 1);
    CHECK(!F.step_pending);               /* returned only after the step landed */

    CHECK(ptp_servo_submit(&IO, &s, 100, &r) == PTP_SERVO_STALE);   /* old timestamps */
    CHECK(F.cmd_writes == 1);

    F.step_pending = true; F.step_busy_in = 1000;                 /* step in flight */
    s.generation = F.epoch;
    CHECK(ptp_servo_submit(&IO, &s, 100, &r) == PTP_SERVO_STALE);
    F.step_pending = false;

    /* rejected step: error reported and cleared, generation unchanged */
    fresh();
    F.reject_steps = true;
    s.generation = F.epoch;
    CHECK(ptp_servo_submit(&IO, &s, 100, &r) == PTP_SERVO_CLOCK_ERROR);
    CHECK(r.stepped && r.generation == s.generation && !F.cmd_error && F.clk_err_cnt == 1);
    CHECK(r.offset_ns != 0);              /* result still filled in */

    /* a step that never finishes: bounded wait */
    fresh();
    s.generation = F.epoch;
    F.reject_steps = false;
    CHECK(ptp_servo_submit(&IO, &s, 2, &r) == PTP_SERVO_TIMEOUT);
}

static void test_faults(void)
{
    struct ptp_servo_result r;
    struct ptp_sample s = sample(100, 0, 100, 600, 100, 1000, 100, 1400);
    printf("[5] faults: done never comes, overrun, bad sample, NULL result\n");
    fresh();
    F.never_done = true;
    s.generation = F.epoch;
    CHECK(ptp_servo_submit(&IO, &s, 50, &r) == PTP_SERVO_TIMEOUT);

    fresh();
    F.force_overrun = true;
    s.generation = F.epoch;
    CHECK(ptp_servo_submit(&IO, &s, 50, &r) == PTP_SERVO_OVERRUN);
    CHECK(!F.overrun && !F.done);         /* both cleared */

    fresh();
    s.generation = F.epoch;
    s.t2.nanoseconds = 1000000000u;
    CHECK(ptp_servo_submit(&IO, &s, 50, &r) == PTP_SERVO_BAD_SAMPLE && F.cmd_writes == 0);
    s.t2.nanoseconds = 600;
    CHECK(ptp_servo_submit(&IO, &s, 50, NULL) == PTP_SERVO_OK);
    CHECK(ptp_servo_strerror(PTP_SERVO_STALE)[0] != 'u');
}

static void test_software_mode(void)
{
    struct ptp_servo_config c = ptp_servo_defaults;
    uint32_t g;
    printf("[6] software servo mode: SW_FREQ / SW_STEP only when the servo is off\n");
    fresh();
    CHECK(ptp_servo_sw_freq(&IO, 1234) == PTP_SERVO_NOT_ALLOWED);
    CHECK(ptp_servo_sw_step(&IO, -5, 50, &g) == PTP_SERVO_NOT_ALLOWED);
    c.enable = false;
    CHECK(ptp_servo_init(&IO, &c) == PTP_SERVO_OK);
    CHECK(ptp_servo_sw_freq(&IO, -6553600) == PTP_SERVO_OK && F.freq_out == (uint32_t)-6553600);
    g = 0;
    CHECK(ptp_servo_sw_step(&IO, -2500000000LL, 50, &g) == PTP_SERVO_OK);
    CHECK(g == 8 && F.sw_step_lo == (uint32_t)(uint64_t)-2500000000LL);
    F.reject_steps = true;
    CHECK(ptp_servo_sw_step(&IO, 1, 50, &g) == PTP_SERVO_CLOCK_ERROR && g == 8);
}

/* Full path through Ayush's code: wire bytes -> ptp_decode -> ptp_exchange ->
 * ptp_take -> ptp_servo_submit. */
static void wire_msg(uint8_t out[54], enum ptp_type type, uint16_t seq, bool two_step,
                     int64_t corr, uint64_t sec, uint32_t ns, const uint8_t src[10],
                     const uint8_t req[10])
{
    memset(out, 0, 54);
    out[0] = (uint8_t)type;
    out[1] = 2;
    out[3] = type == PTP_DELAY_RESP ? 54 : 44;
    out[6] = two_step ? 2 : 0;
    for (int i = 0; i < 8; i++)
        out[8 + i] = (uint8_t)((uint64_t)corr >> (56 - 8 * i));
    memcpy(out + 20, src, 10);
    out[30] = (uint8_t)(seq >> 8);
    out[31] = (uint8_t)seq;
    for (int i = 0; i < 6; i++)
        out[34 + i] = (uint8_t)(sec >> (40 - 8 * i));
    for (int i = 0; i < 4; i++)
        out[40 + i] = (uint8_t)(ns >> (24 - 8 * i));
    if (req)
        memcpy(out + 44, req, 10);
}

static void test_with_ptp_exchange(void)
{
    static const uint8_t master[10] = {0xAA, 1}, local[10] = {0xBB, 2};
    struct ptp_exchange x;
    struct ptp_message m;
    struct ptp_sample s;
    struct ptp_servo_result r;
    uint8_t buf[54];
    printf("[7] end to end with ptp_exchange: Sync + Follow_Up + Delay_Req + Delay_Resp\n");
    fresh();
    F.first_step = 0;                     /* keep it on the PI path */

    ptp_begin(&x, master, local, 0, 77, 5, ptp_servo_generation(&IO), 1000);
    wire_msg(buf, PTP_SYNC, 300, true, 3 * 65536, 0, 0, master, NULL);
    CHECK(ptp_decode(buf, 44, &m));
    ptp_receive(&x, &m, &(struct ptp_time){1700000100, 2500}, F.epoch, 1);
    wire_msg(buf, PTP_FOLLOW_UP, 300, false, 2 * 65536, 1700000100, 1000, master, NULL);
    CHECK(ptp_decode(buf, 44, &m));
    ptp_receive(&x, &m, NULL, F.epoch, 2);
    ptp_transmitted(&x, 5, (struct ptp_time){1700000100, 400000}, F.epoch, 3);
    wire_msg(buf, PTP_DELAY_RESP, 77, false, 7 * 65536, 1700000100, 401100, master, local);
    CHECK(ptp_decode(buf, 54, &m));
    ptp_receive(&x, &m, NULL, F.epoch, 4);
    CHECK(ptp_take(&x, F.epoch, 5, &s));
    CHECK(s.generation == F.epoch);       /* the generation the driver handed out */

    CHECK(ptp_servo_submit(&IO, &s, 100, &r) == PTP_SERVO_OK);
    /* t1' = 1000 + 3 + 2 = 1005, t4' = 401100 - 7 = 401093
     * d21 = 2500 - 1005 = 1495, d43 = 401093 - 400000 = 1093
     * offset = floor(402 / 2) = 201, delay = floor(2588 / 2) = 1294 */
    CHECK(F.t[0][0] == 1005 && F.t[3][0] == 401093);
    CHECK(r.offset_ns == 201 && r.delay_ns == 1294);
    CHECK(r.generation == s.generation);  /* no step: keep using the same generation */
}

int main(void)
{
    test_corrections();
    test_init();
    test_submit_pi();
    test_generation_and_steps();
    test_faults();
    test_software_mode();
    test_with_ptp_exchange();
    if (failures) {
        printf("*** servo_drv_test: %d FAILURE(S) ***\n", failures);
        return 1;
    }
    printf("*** servo_drv_test: ALL TESTS PASSED ***\n");
    return 0;
}
