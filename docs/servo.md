# PTP Clock Servo (RTL)

Owner: Joe. Files:

| File | What it is |
|---|---|
| `rtl/ptp_servo_core.sv` | The servo: offset/delay math, step logic, PI controller |
| `rtl/ptp_servo_axil.sv` | AXI4-Lite register block around the core (what firmware talks to) |
| `tb/tb_ptp_servo_core.sv` | Self-checking testbench: exact math vectors + closed-loop clock model |
| `tb/tb_ptp_servo_axil.sv` | Self-checking testbench for the register block |
| `sim/run_sim.ps1` | Runs both testbenches in Vivado xsim |
| `sim/synth_check.tcl` | Out-of-context synth + place & route timing check on the U55C part |

## What it does

For each PTP exchange the servo gets four timestamps:

| | Event | Clock | Where it comes from |
|---|---|---|---|
| t1 | master sends Sync | master | Follow_Up message (firmware parses it) |
| t2 | slave receives Sync | slave (FPGA) | CMAC RX PTP timestamp |
| t3 | slave sends Delay_Req | slave (FPGA) | CMAC TX PTP timestamp |
| t4 | master receives Delay_Req | master | Delay_Resp message (firmware parses it) |

It computes

```
offset = ((t2 - t1) - (t4 - t3)) / 2     slave minus master, ns
delay  = ((t2 - t1) + (t4 - t3)) / 2     one-way path delay, ns
```

and then corrects the FPGA clock:

1. **Step** if the offset is big. Before lock, it steps when |offset| > `FIRST_STEP` (default 20 µs). After lock, it steps when |offset| > `STEP_THRESH` (default 0 = never). A step sends `step_ns = -offset` and resets the integrator.
2. **Otherwise PI**: `freq = -(kp*offset + I)`, with `I += ki*offset`. The integrator and the output are clamped to ±`MAX_FREQ` (anti-windup).

This is the same algorithm and the same default gains (0.7 / 0.3) as linuxptp's `ptp4l` PI servo, so we can compare against it directly.

### Conventions (everyone please use these)

- **Timestamps** are 80-bit PTP time of day `{seconds[47:0], nanoseconds[31:0]}`. This should be the CMAC's PTP timestamp and system-timer format (`ctl_*_systemtimerin`, `*_ptp_tstamp_out`, see PG203); **verify against PG203 when we wire the CMAC**.
- **correctionField**: firmware adds the correctionField from Sync/Follow_Up to t1 and subtracts the one in Delay_Resp from t4 before writing them. The servo doesn't look at it.
- **Offset sign**: positive offset = FPGA clock is *ahead* of the master.
- **Frequency** is in *scaled ppm* (ppm × 2^16, the unit Linux `adjfine()` uses). 1 ppb = 65.536. Positive = make the clock run *faster*. The value is the **absolute** frequency offset to run at, not a delta.
- **Step**: `step_ns` is signed 64-bit; *add* it to the clock's current time.

## Interface to the adjustable clock (Sathya)

```
freq_valid       1-cycle pulse
freq_scaled_ppm  signed 32-bit, absolute frequency offset (held until the next pulse)
step_valid       1-cycle pulse
step_ns          signed 64-bit, add to current time of day
```

Suggested clock implementation: the ToD counter adds `incr` ns every cycle, where `incr` is a fixed-point number (e.g. 32 fractional bits). Nominal is `incr0 = 1e9 / f_clk`, e.g. 3.103 ns at 322.265625 MHz. On `freq_valid`:

```
incr = incr0 * (1 + freq_scaled_ppm / 65536 / 1e6)
     = incr0 + (incr0 * freq_scaled_ppm) >> 16 / 1e6      (precompute incr0/1e6 as a constant)
```

If the clock runs in a different clock domain than the servo (e.g. CMAC TX clock vs. AXI clock), these two buses need a CDC: a handshake or pulse synchronizer with the data held stable. Pulses are at most a few per second, so a simple req/ack synchronizer is fine.

## Register map (firmware: Ayush / Arnav)

32-bit registers, byte offsets from the block's AXI base address.

| Offset | Name | Access | Description |
|---|---|---|---|
| 0x00 | CTRL | RW | [0] servo_en (reset 0). [1] servo_reset (write 1, self-clearing: unlock + clear integrator) |
| 0x04 | STATUS | R / W1C | [0] busy, [1] locked, [2] last sample stepped, [3] negative path delay, [4] done (W1C), [5] overrun (W1C) |
| 0x08 | KP | RW | Q16.16 scaled_ppm per ns. Reset 3006493 (= 0.7 ppb/ns) |
| 0x0C | KI | RW | Q16.16 scaled_ppm per ns. Reset 1288497 (= 0.3 ppb/ns) |
| 0x10 | MAX_FREQ | RW | Frequency limit, scaled_ppm. Reset 13107200 (= 200 ppm) |
| 0x14 | FIRST_STEP | RW | ns, 0 = off. Reset 20000 |
| 0x18 | STEP_THRESH | RW | ns, 0 = off. Reset 0 |
| 0x1C | VERSION | RO | 0x50545331 |
| 0x20 / 0x24 / 0x28 | T1_NS / T1_SEC_LO / T1_SEC_HI | RW | t1, SEC_HI holds seconds[47:32] |
| 0x30 / 0x34 / 0x38 | T2 … | RW | t2 |
| 0x40 / 0x44 / 0x48 | T3 … | RW | t3 |
| 0x50 / 0x54 / 0x58 | T4 … | RW | t4 |
| 0x60 | CMD | WO | write 1: process T1..T4 |
| 0x64 | SAMPLE_CNT | RO | samples processed |
| 0x68 | FREQ_OUT | RO | last frequency sent to the clock |
| 0x70 / 0x74 | OFFSET_LO / HI | RO | last offset, signed 64-bit ns |
| 0x78 / 0x7C | DELAY_LO / HI | RO | last path delay, signed 64-bit ns |
| 0x80 | SW_FREQ | WO | **servo_en = 0 only**: send this frequency to the clock |
| 0x84 | SW_STEP_LO | RW | low word of a software step |
| 0x88 | SW_STEP_HI | WO | **servo_en = 0 only**: writing it sends step {HI, LO} to the clock |

There's also a `sample_done` output pulse that can be wired to an interrupt.

### Firmware flow per PTP exchange (hardware servo)

```c
// once at startup
write(KP, ...); write(KI, ...);      // optional, defaults are linuxptp's
write(CTRL, 1);                      // enable servo

// each Sync / Delay_Req exchange, after Delay_Resp arrives
write_ts(T1, t1 + sync_correction);  // NS, SEC_LO, SEC_HI
write_ts(T2, t2);
write_ts(T3, t3);
write_ts(T4, t4 - delay_resp_correction);
write(CMD, 1);
while (!(read(STATUS) & 0x10));      // wait for done (about 11 clock cycles)
write(STATUS, 0x10);                 // clear done
log(read64(OFFSET), read64(DELAY));  // for the accuracy plots
```

### Software servo option

The professor noted that clock correction is usually done in software. The block supports that too: leave `servo_en = 0`, still use `CMD` to get hardware-computed offset/delay if you like, run the servo in firmware or on the host, and write `SW_FREQ` / `SW_STEP_*`. The clock interface is the same either way, so we can switch modes at runtime and **compare the hardware and software servos** in the final report.

## Verification

Run from the repo root (needs Vivado; default path `C:\Xilinx\Vivado\2022.2\bin`, override with `$env:VIVADO_BIN`):

```
powershell -ExecutionPolicy Bypass -File sim\run_sim.ps1        # both testbenches
```

**Core testbench** (`tb_ptp_servo_core`), all passing:

1. Exact offset/delay for hand-computed vectors: positive and negative offsets, second rollover, TAI-scale epochs (~1.7e9 s), slave at epoch 0 vs. master at 1.7e9 s, and the negative-delay flag.
2. Closed loop, +50 ppm drift with a 5 µs start offset: no step; converges in ~10 samples to **worst 6.5 ns** over the last 60 s with ±4 ns timestamp jitter.
3. Closed loop, −30 ppm drift, slave starting at epoch 0: exactly one step, then **worst 6.4 ns**.
4. +150 ppm drift with no jitter: **worst 1.1 ns**.
5. Frequency limit: output saturates exactly at −MAX_FREQ.
6. A 1 ms time jump after lock with STEP_THRESH = 100 µs: one step, re-converges to 6.4 ns.
7. servo_reset clears lock.

The closed-loop model is behavioral. The master and slave clocks have independent epochs, the slave has a frequency error, there are 500 ns of path delay, 1 Sync/s, and ±4 ns of timestamp jitter. Servo outputs are applied back to the slave clock 2 ms after each Sync.

**Register-block testbench** (`tb_ptp_servo_axil`), all passing: reset values, read-back, byte strobes, a full sample through registers, sign extension, software freq/step override, servo step + PI through registers, SW_FREQ ignored while the servo is on, overrun detection, W1C, and servo_reset.

**Implementation** (`sim/synth_check.tcl`, out-of-context on `xcu55c-fsvh2892-2L-e` at 322.27 MHz): routes with **WNS +0.353 ns**, ~1.9k LUTs, ~1.8k FFs, 16 DSP48E2 (~0.2% of the device).

## Open items

- Confirm the CMAC timestamp format and how t2/t3 come out (PG203). If t2/t3 are fed straight from hardware instead of through firmware, add a direct sample port. The core already has a valid/ready sample interface.
- Tune KP/KI against Ayush's software model and against real link jitter. The defaults are linuxptp's.
- Agree on the CDC between the servo (AXI clock) and the adjustable clock (CMAC clock) with Sathya.
- Possible extras: path-delay averaging filter, outlier rejection, a two-sample frequency estimate before lock (as linuxptp does).
