#ifndef PTP_SERVO_DRV_H
#define PTP_SERVO_DRV_H
/* Glue from a finished PTP exchange (struct ptp_sample, ptp_exchange.h) to the
 * hardware servo (rtl/ptp_servo_axil.sv). Single owner, polled, no interrupts:
 * call from the same event loop that runs ptp_exchange. Register access goes
 * through struct ptp_servo_io so the code runs unchanged on a soft processor
 * (MMIO), on a host over PCIe, or against a fake in tests/servo_drv_test.c.
 */
#include "ptp_exchange.h"
#include <stdbool.h>
#include <stdint.h>

struct ptp_servo_io {
    uint32_t (*read)(void *ctx, uint32_t offset);
    void (*write)(void *ctx, uint32_t offset, uint32_t value);
    void *ctx;
};

/* Gains and thresholds in register units (see docs/servo.md). */
struct ptp_servo_config {
    int32_t kp, ki;            /* Q16.16 scaled_ppm per ns; ptp_servo_gain(0.7) etc. */
    uint32_t max_freq;         /* scaled_ppm */
    uint32_t first_step_ns;    /* 0 = never step before lock */
    uint32_t step_thresh_ns;   /* 0 = never step after lock */
    bool enable;               /* false: measure only (software servo mode) */
};
/* The RTL reset values: linuxptp 0.7 / 0.3 ppb/ns, 200 ppm, 20 us, no re-step. */
extern const struct ptp_servo_config ptp_servo_defaults;

enum ptp_servo_rc {
    PTP_SERVO_OK = 0,
    PTP_SERVO_BAD_VERSION,     /* init: block is not the PTS2 register map */
    PTP_SERVO_BAD_SAMPLE,      /* corrections overflow, or a time leaves 0..2^48 s */
    PTP_SERVO_STALE,           /* clock stepped since the sample's timestamps: dropped */
    PTP_SERVO_TIMEOUT,         /* servo or clock did not finish within max_polls */
    PTP_SERVO_OVERRUN,         /* the servo dropped a CMD (another writer?) */
    PTP_SERVO_CLOCK_ERROR,     /* clock rejected the servo's command (CLK_STATUS[4]) */
    PTP_SERVO_NOT_ALLOWED      /* software step/frequency while the hardware servo is on */
};

struct ptp_servo_result {
    int64_t offset_ns;         /* slave - master, as measured by this sample */
    int64_t delay_ns;          /* one-way path delay */
    int32_t freq_scaled_ppm;   /* frequency the clock now runs at */
    bool locked, stepped, neg_delay;
    uint32_t generation;       /* clock generation to use for the NEXT exchange */
    uint32_t sample_count;
};

/* Corrected t1/t4 as written to the servo. Exposed for tests and logging.
 * t1 += round(sync_correction + follow_correction), t4 -= round(response_correction),
 * where corrections are in 2^-16 ns and round() is to nearest, halves up. */
enum ptp_servo_rc ptp_servo_corrected(const struct ptp_sample *s,
                                      struct ptp_time *t1, struct ptp_time *t4);

/* Q16.16 scaled_ppm/ns register value for a gain in ppb/ns. */
int32_t ptp_servo_gain(double ppb_per_ns);

/* Check VERSION, write config, reset the servo state, clear sticky flags. */
enum ptp_servo_rc ptp_servo_init(const struct ptp_servo_io *io,
                                 const struct ptp_servo_config *cfg);

/* Current clock generation: pass to ptp_begin(). */
uint32_t ptp_servo_generation(const struct ptp_servo_io *io);

/* Feed one finished exchange to the servo and wait for the result.
 * Drops the sample (PTP_SERVO_STALE) if the clock generation no longer matches
 * s->generation or a step is still being applied. On a step, waits until the
 * clock has applied it and returns the new generation. max_polls bounds every
 * wait loop (each poll is one register read); the servo needs ~11 clock cycles
 * and a step ~70, so a few hundred polls is plenty. out may be NULL.
 * On PTP_SERVO_CLOCK_ERROR, *out is still filled in. */
enum ptp_servo_rc ptp_servo_submit(const struct ptp_servo_io *io,
                                   const struct ptp_sample *s, uint32_t max_polls,
                                   struct ptp_servo_result *out);

/* Software servo mode (cfg.enable = false). Ignored by the hardware while the
 * servo is enabled. ptp_servo_sw_step waits for the step to be applied and
 * returns the new generation through *generation (may be NULL). */
enum ptp_servo_rc ptp_servo_sw_freq(const struct ptp_servo_io *io, int32_t scaled_ppm);
enum ptp_servo_rc ptp_servo_sw_step(const struct ptp_servo_io *io, int64_t step_ns,
                                    uint32_t max_polls, uint32_t *generation);

const char *ptp_servo_strerror(enum ptp_servo_rc rc);
#endif
