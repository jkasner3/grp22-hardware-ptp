#include "ptp_servo_drv.h"
#include "ptp_servo_regs.h"
#include <stddef.h>

#define NS_PER_S 1000000000LL
#define SEC_LIMIT (1ULL << 48)            /* servo timestamps hold 48-bit seconds */

const struct ptp_servo_config ptp_servo_defaults = {
    .kp = 3006493, .ki = 1288497, .max_freq = 13107200u,
    .first_step_ns = 20000u, .step_thresh_ns = 0u, .enable = true,
};

static uint32_t rd(const struct ptp_servo_io *io, uint32_t off) { return io->read(io->ctx, off); }
static void wr(const struct ptp_servo_io *io, uint32_t off, uint32_t v) { io->write(io->ctx, off, v); }

static int64_t rd64(const struct ptp_servo_io *io, uint32_t lo)
{
    uint64_t v = rd(io, lo) | ((uint64_t)rd(io, lo + 4) << 32);
    return v <= INT64_MAX ? (int64_t)v : -1 - (int64_t)~v;
}

/* floor(a / b) for b > 0 (C division truncates toward zero) */
static int64_t floor_div(int64_t a, int64_t b)
{
    int64_t q = a / b;
    return (a % b < 0) ? q - 1 : q;
}

/* 2^-16 ns -> ns, to nearest, halves up (same for both signs) */
static int64_t round_scaled(int64_t c)
{
    int64_t q = floor_div(c, 65536);
    return (c - q * 65536 >= 32768) ? q + 1 : q;
}

static bool time_ok(const struct ptp_time *t)
{
    return t->seconds < SEC_LIMIT && t->nanoseconds < NS_PER_S;
}

/* t += delta_ns; false if the result leaves 0 .. 2^48 s. |delta_ns| <= 2^48 here. */
static bool add_ns(struct ptp_time *t, int64_t delta_ns)
{
    int64_t total = (int64_t)t->nanoseconds + delta_ns;
    int64_t dsec = floor_div(total, NS_PER_S);
    int64_t sec = (int64_t)t->seconds + dsec;      /* seconds < 2^48: no overflow */
    if (sec < 0 || (uint64_t)sec >= SEC_LIMIT)
        return false;
    t->seconds = (uint64_t)sec;
    t->nanoseconds = (uint32_t)(total - dsec * NS_PER_S);
    return true;
}

enum ptp_servo_rc ptp_servo_corrected(const struct ptp_sample *s,
                                      struct ptp_time *t1, struct ptp_time *t4)
{
    int64_t a = s->sync_correction, b = s->follow_correction;
    if (!time_ok(&s->t1) || !time_ok(&s->t2) || !time_ok(&s->t3) || !time_ok(&s->t4))
        return PTP_SERVO_BAD_SAMPLE;
    if ((b > 0 && a > INT64_MAX - b) || (b < 0 && a < INT64_MIN - b))
        return PTP_SERVO_BAD_SAMPLE;              /* forward correction overflows */
    *t1 = s->t1;
    *t4 = s->t4;
    if (!add_ns(t1, round_scaled(a + b)) || !add_ns(t4, -round_scaled(s->response_correction)))
        return PTP_SERVO_BAD_SAMPLE;
    return PTP_SERVO_OK;
}

int32_t ptp_servo_gain(double ppb_per_ns)
{
    double v = ppb_per_ns * 65.536 * 65536.0;
    if (v >= 2147483647.0)
        return INT32_MAX;
    if (v <= -2147483648.0)
        return INT32_MIN;
    return (int32_t)(v < 0 ? v - 0.5 : v + 0.5);
}

enum ptp_servo_rc ptp_servo_init(const struct ptp_servo_io *io,
                                 const struct ptp_servo_config *cfg)
{
    if (!cfg)
        cfg = &ptp_servo_defaults;
    if (rd(io, PTP_SERVO_VERSION) != PTP_SERVO_VERSION_PTS2)
        return PTP_SERVO_BAD_VERSION;
    wr(io, PTP_SERVO_CTRL, 0);                    /* servo off while reconfiguring */
    wr(io, PTP_SERVO_KP, (uint32_t)cfg->kp);
    wr(io, PTP_SERVO_KI, (uint32_t)cfg->ki);
    wr(io, PTP_SERVO_MAX_FREQ, cfg->max_freq);
    wr(io, PTP_SERVO_FIRST_STEP, cfg->first_step_ns);
    wr(io, PTP_SERVO_STEP_THRESH, cfg->step_thresh_ns);
    wr(io, PTP_SERVO_CTRL, (cfg->enable ? PTP_SERVO_CTRL_EN : 0) | PTP_SERVO_CTRL_RESET);
    wr(io, PTP_SERVO_STATUS, PTP_SERVO_ST_DONE | PTP_SERVO_ST_OVERRUN);
    wr(io, PTP_SERVO_CLK_STATUS, PTP_SERVO_CLK_CMD_ERROR);
    return PTP_SERVO_OK;
}

uint32_t ptp_servo_generation(const struct ptp_servo_io *io)
{
    return rd(io, PTP_SERVO_CLK_EPOCH);
}

/* After a step was issued (generation old): wait until the clock either applied
 * it (epoch moved, not busy) or rejected it (cmd_error). */
static enum ptp_servo_rc wait_step(const struct ptp_servo_io *io, uint32_t old,
                                   uint32_t max_polls, uint32_t *generation)
{
    for (uint32_t n = 0; n < max_polls; n++) {
        uint32_t st = rd(io, PTP_SERVO_CLK_STATUS);
        if (st & PTP_SERVO_CLK_STEP_BUSY)
            continue;
        if (st & PTP_SERVO_CLK_CMD_ERROR) {
            wr(io, PTP_SERVO_CLK_STATUS, PTP_SERVO_CLK_CMD_ERROR);
            *generation = rd(io, PTP_SERVO_CLK_EPOCH);
            return PTP_SERVO_CLOCK_ERROR;
        }
        *generation = rd(io, PTP_SERVO_CLK_EPOCH);
        if (*generation != old)
            return PTP_SERVO_OK;
    }
    *generation = rd(io, PTP_SERVO_CLK_EPOCH);
    return PTP_SERVO_TIMEOUT;
}

static void write_time(const struct ptp_servo_io *io, unsigned k, const struct ptp_time *t)
{
    wr(io, PTP_SERVO_T(k) + PTP_SERVO_T_NS, t->nanoseconds);
    wr(io, PTP_SERVO_T(k) + PTP_SERVO_T_SEC_LO, (uint32_t)t->seconds);
    wr(io, PTP_SERVO_T(k) + PTP_SERVO_T_SEC_HI, (uint32_t)(t->seconds >> 32) & 0xFFFFu);
}

enum ptp_servo_rc ptp_servo_submit(const struct ptp_servo_io *io,
                                   const struct ptp_sample *s, uint32_t max_polls,
                                   struct ptp_servo_result *out)
{
    struct ptp_servo_result r = {0};
    struct ptp_time t1, t4;
    enum ptp_servo_rc rc = ptp_servo_corrected(s, &t1, &t4);
    uint32_t st, n;

    r.generation = rd(io, PTP_SERVO_CLK_EPOCH);
    if (rc != PTP_SERVO_OK)
        goto done;
    /* Timestamps from an older generation are on the old timescale. A step still
     * in flight is about to change the generation: drop that sample too. */
    if (r.generation != s->generation ||
        (rd(io, PTP_SERVO_CLK_STATUS) & PTP_SERVO_CLK_STEP_BUSY)) {
        rc = PTP_SERVO_STALE;
        goto done;
    }

    wr(io, PTP_SERVO_STATUS, PTP_SERVO_ST_DONE | PTP_SERVO_ST_OVERRUN);
    write_time(io, 0, &t1);
    write_time(io, 1, &s->t2);
    write_time(io, 2, &s->t3);
    write_time(io, 3, &t4);
    wr(io, PTP_SERVO_CMD, 1);

    for (n = 0, st = 0; n < max_polls; n++)
        if ((st = rd(io, PTP_SERVO_STATUS)) & PTP_SERVO_ST_DONE)
            break;
    if (!(st & PTP_SERVO_ST_DONE)) {
        rc = PTP_SERVO_TIMEOUT;
        goto done;
    }
    r.offset_ns = rd64(io, PTP_SERVO_OFFSET_LO);
    r.delay_ns = rd64(io, PTP_SERVO_DELAY_LO);
    r.freq_scaled_ppm = (int32_t)rd(io, PTP_SERVO_FREQ_OUT);
    r.sample_count = rd(io, PTP_SERVO_SAMPLE_CNT);
    r.locked = (st & PTP_SERVO_ST_LOCKED) != 0;
    r.stepped = (st & PTP_SERVO_ST_STEPPED) != 0;
    r.neg_delay = (st & PTP_SERVO_ST_NEG_DELAY) != 0;
    wr(io, PTP_SERVO_STATUS, PTP_SERVO_ST_DONE | (st & PTP_SERVO_ST_OVERRUN));
    if (st & PTP_SERVO_ST_OVERRUN) {
        rc = PTP_SERVO_OVERRUN;
        goto done;
    }

    if (r.stepped) {
        rc = wait_step(io, s->generation, max_polls, &r.generation);
    } else if (rd(io, PTP_SERVO_CLK_STATUS) & PTP_SERVO_CLK_CMD_ERROR) {
        wr(io, PTP_SERVO_CLK_STATUS, PTP_SERVO_CLK_CMD_ERROR);
        rc = PTP_SERVO_CLOCK_ERROR;
    }
done:
    if (out)
        *out = r;
    return rc;
}

enum ptp_servo_rc ptp_servo_sw_freq(const struct ptp_servo_io *io, int32_t scaled_ppm)
{
    if (rd(io, PTP_SERVO_CTRL) & PTP_SERVO_CTRL_EN)
        return PTP_SERVO_NOT_ALLOWED;
    wr(io, PTP_SERVO_SW_FREQ, (uint32_t)scaled_ppm);
    return PTP_SERVO_OK;
}

enum ptp_servo_rc ptp_servo_sw_step(const struct ptp_servo_io *io, int64_t step_ns,
                                    uint32_t max_polls, uint32_t *generation)
{
    uint32_t gen;
    enum ptp_servo_rc rc;
    if (rd(io, PTP_SERVO_CTRL) & PTP_SERVO_CTRL_EN)
        return PTP_SERVO_NOT_ALLOWED;
    gen = rd(io, PTP_SERVO_CLK_EPOCH);
    wr(io, PTP_SERVO_SW_STEP_LO, (uint32_t)(uint64_t)step_ns);
    wr(io, PTP_SERVO_SW_STEP_HI, (uint32_t)((uint64_t)step_ns >> 32));
    rc = wait_step(io, gen, max_polls, &gen);
    if (generation)
        *generation = gen;
    return rc;
}

const char *ptp_servo_strerror(enum ptp_servo_rc rc)
{
    switch (rc) {
    case PTP_SERVO_OK:          return "ok";
    case PTP_SERVO_BAD_VERSION: return "servo register map is not PTS2";
    case PTP_SERVO_BAD_SAMPLE:  return "sample timestamps or corrections out of range";
    case PTP_SERVO_STALE:       return "clock stepped since the sample was taken";
    case PTP_SERVO_TIMEOUT:     return "servo or clock did not finish in time";
    case PTP_SERVO_OVERRUN:     return "servo dropped a command";
    case PTP_SERVO_CLOCK_ERROR: return "clock rejected a command";
    case PTP_SERVO_NOT_ALLOWED: return "not allowed while the hardware servo is enabled";
    }
    return "unknown";
}
