# Firmware

| File | What it is | Owner |
|---|---|---|
| `ptp_wire.*` | PTPv2 message decode, Delay_Req payload builder | Ayush |
| `ptp_exchange.*` | Matches Sync / Follow_Up / Delay_Req TX timestamp / Delay_Resp into one `ptp_sample` | Ayush |
| `sync_probe.*` | Echo probes for the independent accuracy measurement (`verify/`) | Ayush |
| `ptp_servo_regs.h` | Register map of the hardware servo (`rtl/ptp_servo_axil.sv`, VERSION "PTS2") | Joe |
| `ptp_servo_drv.*` | Glue: finished `ptp_sample` → servo registers → offset/delay/frequency result | Joe |
| `ptp_mac_drv.*` | Frame mailbox driver: send/receive PTP frames with CMAC timestamps (`rtl/ptp_mac_mailbox.sv`) | Joe |
| `ptp_client.*` | The slave event loop: mailbox → `ptp_exchange` → servo, Delay_Req, probe echo ([docs/cmac_top.md](../docs/cmac_top.md)) | Joe |

## Using the servo driver

`ptp_servo_drv` reaches the registers through two callbacks, so the same code runs on a soft
processor (MMIO), on a host over PCIe, or in tests:

```c
static uint32_t mmio_read(void *base, uint32_t off)            { return *(volatile uint32_t *)((char *)base + off); }
static void     mmio_write(void *base, uint32_t off, uint32_t v) { *(volatile uint32_t *)((char *)base + off) = v; }
const struct ptp_servo_io io = { mmio_read, mmio_write, SERVO_BASE };

ptp_servo_init(&io, NULL);                         /* checks VERSION, writes the defaults, enables */
uint32_t gen = ptp_servo_generation(&io);

/* each exchange */
ptp_begin(&x, master, local, domain, seq, tag, gen, now + timeout);
/* ... ptp_receive / ptp_transmitted from the packet path ... */
if (ptp_take(&x, gen, now, &sample)) {
    struct ptp_servo_result r;
    enum ptp_servo_rc rc = ptp_servo_submit(&io, &sample, 1000, &r);
    if (rc == PTP_SERVO_OK || rc == PTP_SERVO_CLOCK_ERROR)
        log_sample(r.offset_ns, r.delay_ns, r.freq_scaled_ppm, r.stepped);
    gen = r.generation;                            /* changes after a step: use it for the next ptp_begin */
}
```

What `ptp_servo_submit` does:

- **correctionField.** t1 += Sync + Follow_Up correction and t4 −= Delay_Resp correction, rounded
  to the nearest ns (halves up), with carry and borrow across seconds. Out-of-range results are
  rejected (`PTP_SERVO_BAD_SAMPLE`) instead of wrapping.
- **Steps.** If the clock generation no longer matches the sample, or a step is still in flight,
  the sample is dropped (`PTP_SERVO_STALE`). Its timestamps belong to the old timescale. After a
  sample that steps the clock, the call waits until the clock has applied the step and returns the
  new generation.
- **Errors.** A step the clock rejects (seconds would go negative or past 2^48) returns
  `PTP_SERVO_CLOCK_ERROR` with the measurement still filled in, and clears the sticky flag.
- **Bounded waits.** Every wait is capped by `max_polls` (one register read per poll). The servo
  needs ~11 clock cycles and a step ~70, so 1000 is generous.
- **Ownership.** Single owner and polled: call it only from the loop that runs `ptp_exchange`.

Software servo mode: `ptp_servo_init` with `cfg.enable = false`, then `ptp_servo_submit` only
measures. Apply corrections with `ptp_servo_sw_freq` / `ptp_servo_sw_step`, which refuse
(`PTP_SERVO_NOT_ALLOWED`) while the hardware servo is enabled.

## Tests

```
gcc -std=c11 -Wall -Wextra -Werror firmware/ptp_servo_drv.c firmware/ptp_exchange.c \
    firmware/ptp_wire.c tests/servo_drv_test.c -o servo_drv_test && ./servo_drv_test
powershell -ExecutionPolicy Bypass -File tests\cosim\run_cosim.ps1 [-Rtl <path>\rtl]
```

- `tests/servo_drv_test.c` runs host-only against a fake register file. It covers rounding,
  carries, range checks, stale/step/timeout/overrun/rejected-step handling, software mode, and an
  end-to-end exchange through `ptp_decode` → `ptp_exchange` → `ptp_servo_submit`.
- `tests/cosim/` runs the same driver inside xsim (DPI-C) against the real RTL. The servo steps
  the real clock and the PI frequency matches the hand-computed value exactly. It needs the `rtl/`
  folder from `joe/servo-rtl`.
