# PTP Clock Servo (RTL)

Owner: Joe. Files:

| File | What it is |
|---|---|
| `rtl/ptp_servo_core.sv` | The servo: offset/delay math, step logic, PI controller |
| `rtl/ptp_servo_axil.sv` | AXI4-Lite register block around the core (what firmware talks to) |
| `tb/tb_ptp_servo_core.sv` | Self-checking testbench: exact math vectors + closed-loop clock model |
| `tb/tb_ptp_servo_axil.sv` | Self-checking testbench for the register block |
| `tb/tb_ptp_servo_vectors.sv` | RTL vs. bit-accurate Python model, 3224 vectors (`tb/vectors/servo_core_vectors.hex`) |
| `tb/tb_ptp_cmac_clock_rxfast.sv` | Sathya's TX→RX ToD copy with the RX clock running *faster* than TX |
| `tb/tb_ptp_clock_equiv.sv` | Timing-restructured `ptp_clock` == Sathya's original, cycle for cycle |
| `model/ptp_servo_ref.py` | Bit-accurate Python model of `ptp_servo_core` (same widths, rounding, saturation) |
| `model/clock_loop.py` | Closed-loop master/slave clock plant (port of the core TB's model, plus wander) |
| `model/gen_servo_vectors.py` | Writes the RTL-vs-model vector file (`--check` = is the committed file current?) |
| `model/tune_gains.py` | KP/KI sweep on the model across jitter / wander conditions |
| `model/test_ptp_servo_ref.py` | Python unit tests for the model |
| `sim/run_sim.ps1` | Runs **all** testbenches in Vivado xsim (servo + Sathya's clock) |
| `tests/system/` | End-to-end system simulation: master + link + CMAC timestamping + real firmware (DPI-C) + RTL, closed loop ([below](#end-to-end-system-simulation)) |
| `docs/report_results.md`, `docs/figures/` | Results, tables and figures for the final report (`make_figures.py` regenerates the figures) |
| `rtl/ptp_nic_core.sv`, `rtl/ptp_mac_mailbox.sv`, `hw/`, `firmware/ptp_mac_drv.*` | CMAC top level: frames and CMAC timestamps to the firmware, one AXI4-Lite port. See [cmac_top.md](cmac_top.md) |
| `sim/synth_check.tcl` | Out-of-context synth + place & route timing check on the U55C part (servo only) |
| `sim/synth_integrated.tcl` + `sim/ptp_clock_cdc.xdc` | Same for the integrated design (servo + clock, TX and RX clocks, CDC constraints) |

Sathya's adjustable clock (`rtl/ptp_clock*.sv`, `rtl/ptp_cmac_clock.sv`, `rtl/ptp_servo_clock_top.sv`)
is described under [Integration with the adjustable clock](#integration-with-the-adjustable-clock).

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

1. **Step** if the offset is big. Before lock, it steps when |offset| > `FIRST_STEP` (default 20 µs). After lock, it steps when |offset| > `STEP_THRESH` (default 0 = never). A step sends `step_ns = -offset` and **keeps** the integrator (the learned frequency), as linuxptp does. It's already 0 before the first lock (reset and `servo_reset` clear it). So a re-step after lock, e.g. when the master's time jumps, doesn't throw away the oscillator estimate. (Until 12/14 the step cleared it; the system simulation showed the cost, see below.)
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

## Integration with the adjustable clock

Sathya's clock implements that interface. `rtl/ptp_servo_clock_top.sv` connects `ptp_servo_axil` to
`ptp_cmac_clock`, and **both run on the CMAC TX clock** (`tx_clk`, 322.265625 MHz), so there is no CDC
between servo and clock. The flip side: the AXI-Lite port is in the `tx_clk` domain too. A
processor or PCIe bridge on another clock needs an AXI clock converter, and the registers don't
respond until `tx_clk` runs and `arst` is released.

| Block | What it does |
|---|---|
| `ptp_clock` | ToD counter: `{seconds[47:0], subsecond ns Q32.32}`, adds `NOMINAL_INC_Q32 + rate` every cycle. Restructured for timing: see [Timing fixes](#timing-fixes-to-sathyas-clock). Nominal 13327413670 = 3.1030303 ns. Rate limit ±`MAX_RATE_ADJ_Q32` (else `cmd_error`). Each step bumps `phase_epoch`. |
| `ptp_clock_commands` | `freq_scaled_ppm` → per-cycle rate (one multiply by `incr0·2^16/1e6`, 2 cycles). `step_ns` → (seconds, ns) by a 64-cycle restoring divide (~200 ns); a step arriving mid-divide is dropped and sets sticky `step_overrun`. The servo sends at most one step per sample, so this can't happen in normal use. |
| `ptp_cmac_clock` | Drives `ctl_tx_systemtimerin` from the TX counter and keeps a copy on `rx_serdes_clk0` for `ctl_rx_systemtimerin`. `{epoch, rate, ToD}` crosses by req/ack handshake every `SYNC_INTERVAL` = 1024 TX cycles (and on any step/rate change), plus 5.5 cycles of latency compensation (`CDC_COMP_Q32`). The RX counter free-runs between updates. |

**RX-copy slew limit (checked here).** Within one epoch the RX copy never goes backwards. If it
is ahead at an update, it holds for one cycle. So it can be pulled back by at most one tick per
`SYNC_INTERVAL` cycles, which means the RX clock may be at most **1/1024 ≈ 977 ppm faster** than TX.
`rx_serdes_clk0` is recovered from the master's transmitter, so the real difference is the two
oscillators' error, ≤ ~200 ppm for ±100 ppm parts, with about 5× margin. `tb_ptp_cmac_clock_rxfast`
runs RX +500 ppm fast for 1.2 ms through a rate change and a step: worst |RX − TX| = 6 ns. With RX
+1500 ppm (beyond the limit) the same test fails with 34 ns of drift, as predicted. (The original
`tb_ptp_cmac_clock` covers RX slower than TX.)

`phase_epoch` is the "clock generation" that Ayush's firmware (`ptp_exchange.c`) needs to drop
samples that straddle a step. Firmware reads it as `CLK_EPOCH` (0x8C), and the clock's
health is in `CLK_STATUS` / `CLK_ERR_CNT` (see the register map).

## Register map (firmware: Ayush / Arnav)

32-bit registers, byte offsets from the block's AXI base address.

| Offset | Name | Access | Description |
|---|---|---|---|
| 0x00 | CTRL | RW | [0] servo_en (reset 0). [1] servo_reset (write 1, self-clearing: unlock + clear integrator) |
| 0x04 | STATUS | R / W1C | [0] busy, [1] locked, [2] last sample stepped, [3] negative path delay, [4] done (W1C), [5] overrun (W1C) |
| 0x08 | KP | RW | Q16.16 scaled_ppm per ns. Reset 3006493 (≈ 0.7 ppb/ns; exact would be 3006477) |
| 0x0C | KI | RW | Q16.16 scaled_ppm per ns. Reset 1288497 (≈ 0.3 ppb/ns; exact would be 1288490) |
| 0x10 | MAX_FREQ | RW | Frequency limit, scaled_ppm. Reset 13107200 (= 200 ppm) |
| 0x14 | FIRST_STEP | RW | ns, 0 = off. Reset 20000 |
| 0x18 | STEP_THRESH | RW | ns, 0 = off. Reset 0 |
| 0x1C | VERSION | RO | 0x50545332 ("PTS2"; was 0x50545331 before the CLK_* registers) |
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
| 0x8C | CLK_EPOCH | RO | clock generation: +1 on every step or set of the clock (`tx_phase_epoch`) |
| 0x90 | CLK_STATUS | R / W1C | [0] TX time valid, [1] RX time valid (synchronized), [2] step in progress, [3] step overrun (sticky until reset), [4] command rejected (W1C) |
| 0x94 | CLK_ERR_CNT | RO | number of clock commands rejected (saturates) |

There's also a `sample_done` output pulse that can be wired to an interrupt.

**Clock generation and steps.** A step reaches the clock about 70 cycles (~0.2 µs) after the servo
or `SW_STEP_HI` issues it, because of the divide by 1e9. `CLK_EPOCH` changes only once the step is
applied. So after a sample that stepped (STATUS[2]), or after a software step, wait for
`CLK_STATUS[2] == 0` before reading `CLK_EPOCH`. Any timestamp captured with an older generation
belongs to the old timescale: drop that exchange. Polling the register is fine for a few
exchanges per second. If timestamps ever come straight from the packet path, tag each with the
epoch in hardware instead.

**Rejected commands.** The clock rejects a step that would make the seconds negative or overflow
48 bits, or any step while its time is not valid. It also rejects rates beyond `MAX_RATE_ADJ_Q32`
(~3.75%), but no 32-bit `scaled_ppm` can reach that limit (max ~3.3%), so in practice only
steps are ever rejected. Before these registers existed that was silent. Now `CLK_STATUS[4]` latches and `CLK_ERR_CNT`
counts. Firmware should check them whenever it reads the offset.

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
powershell -ExecutionPolicy Bypass -File sim\run_sim.ps1                    # all 9 testbenches
powershell -ExecutionPolicy Bypass -File sim\run_sim.ps1 -Which core,vectors  # a subset
python -m unittest discover -s model -p "test_*.py"                        # Python model tests
```

`sim\run_integrated_sim.ps1` (Sathya's) still works and just calls `run_sim.ps1`. If Python is on
PATH, `run_sim.ps1` first checks that the committed vector file matches the model.

| Testbench | Covers | Result |
|---|---|---|
| `tb_ptp_servo_core` | servo math + closed loop (below) | pass |
| `tb_ptp_servo_axil` | register block (below) | pass |
| `tb_ptp_servo_vectors` | RTL == Python model, bit for bit, 3224 vectors | pass, 0 mismatches |
| `tb_ptp_clock_commands` | freq → rate, step → (s, ns) | pass |
| `tb_ptp_clock` | ToD counter, set / step / rate | pass |
| `tb_ptp_clock_equiv` | restructured `ptp_clock` vs. original, 300k random cycles × 2 increments | pass, 0 mismatches |
| `tb_ptp_servo_clock_top` | servo + clock through AXI-Lite | pass |
| `tb_ptp_cmac_clock` | TX→RX ToD copy, RX 500 ppm slower | pass |
| `tb_ptp_cmac_clock_rxfast` | TX→RX ToD copy, RX 500 ppm faster, rate change + step | pass, worst skew 6 ns |

**RTL vs. model** (`tb_ptp_servo_vectors`). `model/gen_servo_vectors.py` (fixed seed) runs one
model instance through 6 directed vectors, 7 closed-loop runs (lock-in, epoch-0 step, saturation,
first step from 1 ms, ±40 ns jitter with wander, and a 1 ms jump after lock with a learned −40 ppm
frequency), and 60 blocks of random fuzz. The fuzz covers full-range signed
gains, `max_freq` ≥ 2^31, seconds saturation, ns fields ≥ 1e9, random `servo_en` and resets. That
gives 3126 samples (1603 PI updates, 1157 steps, 366 measure-only) and 98 resets. The testbench checks
every output and the exact number of freq/step pulses. To show it can fail: vectors from a model that
truncates instead of floors the `>>> 16` mismatch (1 LSB), a single corrupted expected field is
caught, and RTL that clears the integrator on a step mismatches from line 695 (the re-step run).
Before that run was added, the fuzz never reached a re-step whose next output wasn't saturated, so
the vectors couldn't tell the two behaviors apart. After any change to `ptp_servo_core.sv`, update the model to match and rerun the
generator.

**Core testbench** (`tb_ptp_servo_core`), all passing:

1. Exact offset/delay for hand-computed vectors: positive and negative offsets, second rollover, TAI-scale epochs (~1.7e9 s), slave at epoch 0 vs. master at 1.7e9 s, and the negative-delay flag.
2. Closed loop, +50 ppm drift with a 5 µs start offset: no step; converges in ~10 samples to **worst 6.5 ns** over the last 60 s with ±4 ns timestamp jitter.
3. Closed loop, −30 ppm drift, slave starting at epoch 0: exactly one step, then **worst 6.4 ns**.
4. +150 ppm drift with no jitter: **worst 1.1 ns**.
5. Frequency limit: output saturates exactly at −MAX_FREQ.
6. A 1 ms time jump after lock with STEP_THRESH = 100 µs and +20 ppm drift: exactly one step, the learned frequency survives it (**worst 9.4 ns** over the next 10 samples; clearing the integrator would give 20 µs), then **worst 6.3 ns**.
7. servo_reset clears lock.

The closed-loop model is behavioral. The master and slave clocks have independent epochs, the slave has a frequency error, there are 500 ns of path delay, 1 Sync/s, and ±4 ns of timestamp jitter. Servo outputs are applied back to the slave clock 2 ms after each Sync.

**Register-block testbench** (`tb_ptp_servo_axil`), all passing: reset values, read-back, byte strobes, a full sample through registers, sign extension, software freq/step override, servo step + PI through registers, SW_FREQ ignored while the servo is on, overrun detection, W1C, and servo_reset.

**Implementation** (`sim/synth_check.tcl`, out-of-context on `xcu55c-fsvh2892-2L-e` at 322.27 MHz): routes with **WNS +0.353 ns**, ~1.9k LUTs, ~1.8k FFs, 16 DSP48E2 (~0.2% of the device).

**Integrated design** (`sim/synth_integrated.tcl`, servo + clock, TX and RX both at 322.27 MHz,
CDC constrained by `sim/ptp_clock_cdc.xdc`): routes with **WNS +0.065 ns (tx_clk), +0.772 ns (rx_clk)**,
WHS +0.021 ns, 3470 LUTs, 3287 FFs, 20 DSPs. Before the fixes below it failed: tx −1.537 ns
(114 endpoints), rx −0.650 ns. The CDC report has no criticals: 2 synchronized control bits (CDC-3)
and the 177-bit handshake payload (CDC-15, the expected "held stable, captured on a synchronized
enable" pattern), each crossing with set_max_delay -datapath_only of one period (slack +2.46 / +2.82 ns).
The worst TX path is now the servo's own integrator add (11 levels), not the clock.

### Timing fixes to Sathya's clock

Two paths failed and both are fixed without changing behavior that the testbenches check. **Sathya:
please review.**

1. **`ptp_clock` tick/step (tx −1.54 ns, 27 levels).** The original added the increment (and step), then
   compared with 1 s, then subtracted 1 s: three carry chains in series. The new version keeps four
   registered increments `inc_k[k] = increment − (k−1)·1 s`, updated when a rate is accepted. Each
   cycle it computes all candidates (`sub + inc_k[k] (+ step)`) in parallel and picks one by sign bits,
   so it's one adder deep plus a mux. Set, step and rate still take effect on the same edge as before.
   `tb_ptp_clock_equiv` proves it's **cycle-for-cycle identical** to the original (a verbatim copy is in
   the testbench). It covers every output on 300k random cycles of sets, steps, rate changes and
   resets, with out-of-range values, ns at the rollover and seconds at 2^48−1 (where the original wraps,
   and so does the new one), for two nominal increments. Removing the 2^48 wrap handling from the
   new version gives 140k mismatching cycles, so the test can fail.
2. **`ptp_cmac_clock` RX update (rx −0.65 ns, 19–22 levels).** The latency compensation (add, compare
   with 1 s, subtract) and the 112-bit `set_monotonic` compare fed `rx_clock_inst` in the same cycle as
   the payload capture. Now the compensation uses two parallel adders and the result, the rate, the
   epoch and the monotonic flag are registered one cycle (`rx_apply`) before they're applied.
   `rx_phase_epoch` and `rx_time_valid` change on that same edge, so they still describe what's in
   `ctl_rx_systemtimerin`. The extra cycle is added to `CDC_COMP_Q32` (4.5 → 5.5 ticks), in
   `ptp_cmac_clock` and `ptp_servo_clock_top`. Skew in `tb_ptp_cmac_clock` and `_rxfast` is the same as
   before (worst 6 ns at RX +500 ppm).

## End-to-end system simulation

`tests/system/` closes the whole loop in one simulation. It needs Vivado (xsim + xsc) and Python 3:

```
powershell -ExecutionPolicy Bypass -File tests\system\run_system.ps1           # 3 scenarios in parallel, ~4 min
powershell -ExecutionPolicy Bypass -File tests\system\run_system.ps1 -Quick    # 16 Syncs each, ~1.5 min
```

| Part | What runs |
|---|---|
| Master | Ideal clock (sim time + a TAI-scale epoch). Two-step Sync / Follow_Up, answers Delay_Req with Delay_Resp. Its frame encoder (`ms_build` in `ptp_system_fw.c`) is written from the IEEE 1588 layout, not from `ptp_wire.c`, so the firmware's decoder is tested against an independent encoder. |
| Link | Delay per direction, 0–2 ns uniform jitter; optional E2E transparent clock adding 0.2–5 µs residence, reported in `correctionField` (split between Sync and Follow_Up, and via Delay_Req → Delay_Resp) |
| CMAC (stand-in) | RX timestamp = `ctl_rx_systemtimerin` at the first `rx_serdes_clk0` edge after arrival, with `rx_phase_epoch`; TX timestamp = `ctl_tx_systemtimerin` at the departure `tx_clk` edge, with `tx_phase_epoch`, reported 500 ns later |
| Firmware | The real `ptp_wire.c`, `ptp_exchange.c`, `ptp_servo_drv.c` and `sync_probe.c` in C (DPI-C), as one event loop: Sync starts an exchange, Follow_Up sends the Delay_Req, Delay_Resp/TX timestamp completes the sample, `ptp_servo_submit` sends it to the hardware. Every register access is an AXI-Lite transaction. |
| RTL | `ptp_servo_clock_top` (servo + register block + adjustable clock + TX→RX copy) at the real 322.27 MHz. The board's TX oscillator is off by the scenario's ppm; `rx_serdes_clk0` is recovered from the master, so it runs at exactly nominal, as on the real link. |
| Verification probes | After lock the master also sends `verify/` probes; the board echoes them through `sync_probe_echo`, and both sides write `master.csv` / `board.csv` in the lab format, scored by the real `verify/score.py` |

The testbench knows true time. So the pass criterion is the **real** board error (TX and RX ToD minus
master time, sampled every 16 cycles), not the servo's own estimate. Time is compressed: one Sync every
2 ms instead of 1 s, with gains 500× linuxptp's (350 / 150 ppb/ns), so the loop gain per sample matches
1 Sync/s. The same ppm error then means 500× less drift per sample, so this checks the measurement and
correction chain with real hardware quantization and protocol handling, not the 1 s loop dynamics (that's
what the model and `tb_ptp_servo_core` do). Outputs per scenario are in `tests/system/build/<name>/`:
`samples.csv` (servo), `truth.csv` (real error per Sync interval), `master.csv` / `board.csv` (probes).

Results (45 Syncs each; "settled" = after Sync 20, or after Sync 30 for `tc`):

| Scenario | Setup | Steps | Settled board error, TX / RX | Mean error | Probe score (30 probes) |
|---|---|---|---|---|---|
| `direct` | osc +80 ppm, 50 ns each way | 1 (epoch 0 → TAI) | **≤ 2.4 / 4.1 ns** | −0.6 ns | PASS: bound (tol 100 ns) and symmetric (tol 10 ns), mean +0.4 ns |
| `tc` | osc −120 ppm, transparent clock, master time jumps 1 ms at Sync 25 | 2 | **≤ 2.7 / 4.1 ns** | −1.1 ns | PASS both, mean 0.0 ns |
| `asym` | osc +40 ppm, 80 ns master→board, 40 ns back | 1 | **≤ 3.0 / 4.6 ns** around −20 ns | −20.9 ns | PASS both, mean +0.3 ns |

What it shows:

- **The chain works end to end.** Decode, exchange assembly, correctionField handling (the measured
  delay stays ~51 ns with up to 5 µs of residence), the driver, the servo, and the clock with its RX copy.
  Accuracy is a few ns, set by the 3.1 ns clock period and 1 ns ToD resolution. The RX copy is ~1.5 ns
  worse than TX. Its latency compensation is a fixed 5.5 cycles, but the 2-flop synchronizer's real
  latency varies by a cycle (3.1 ns) with the clock phase. Running between resyncs at the oscillator's
  ppm adds only ~0.25 ns (80 ppm × 1024 cycles).
- **Path asymmetry is invisible to PTP**, as the theory says: the board settles at −(80−40)/2 = −20 ns,
  and the servo sees ~0. The symmetric probe score reports +0.3 ns too, because the probes share the same
  link. Only bound mode stays honest: it passes because the real error is inside its [L, U] bounds. In
  the lab, the link's asymmetry has to be calibrated separately.
- **It found a servo bug**, now fixed. When the master's time jumped, the re-step cleared the integrator
  (the learned −120 ppm), and the board drifted 266 ns over 8 samples while relearning it. At 1 Sync/s
  that's 120 ppm × 1 s ≈ 120 µs. The core now keeps the integrator across a step (see
  [What it does](#what-it-does)), and the excursion is gone: `tc` settles as fast as `direct`.
- **The lab measurement procedure works.** Ayush's probe echo, the CSV formats, and `score.py` run unchanged
  on simulated captures.

Simulation quirks found on the way (xsim 2022.2), in case anyone extends the testbench: xelab crashes
when a static `always` process forks task calls on its static struct variables, and on a `string`
initialized from a function call in a nested block of a task reached through a fork. Parallel xsim runs
of one snapshot share their runtime arguments, so `run_system.ps1` elaborates one snapshot per scenario.

## Gain tuning

`python model/tune_gains.py` sweeps KP/KI on the bit-accurate model in closed loop. Each cell
averages 4 seeds with random drift in ±100 ppm and a random start offset in ±10 µs, over 300 samples
at 1 Sync/s. Jitter J means each of t1..t4 gets uniform ±J ns. Wander means the slave frequency
random-walks by 1 ppb per sample. Selected rows (full tables: run the script):

| KP / KI (ppb/ns) | settle (samples) | RMS, J=4 | RMS, J=4 + wander | RMS, J=20 + wander | RMS, J=50 + wander |
|---|---|---|---|---|---|
| **0.7 / 0.3 (default, = linuxptp)** | 13 | 2.8 ns | 3.1 ns | 12.1 ns | 31.1 ns |
| 0.5 / 0.1 | 21 | 2.0 ns | 3.8 ns | 9.1 ns | 22.0 ns |
| 0.3 / 0.05 | 48 | 1.5 ns | 6.1 ns | 8.8 ns | 18.5 ns |
| 0.2 / 0.02 | 81 | 1.2 ns | 11.8 ns | 12.0 ns | 18.5 ns |

"Settle" is the worst case over seeds, in samples until |offset| stays below max(100 ns, 3J). RMS is
over the second half of the run.

- With CMAC-grade timestamps (a few ns), the **defaults are within ~1 ns RMS of the best** and settle
  fastest. Keep them as the reset values: they also keep the hardware-vs-linuxptp comparison fair.
- If the measured link jitter turns out to be tens of ns, **0.5 / 0.1** cuts RMS ~25–30% for a
  slower lock (21 vs. 13 samples). Firmware can write it to KP/KI (`ppb_to_gain(0.5)` = 2147484,
  `ppb_to_gain(0.1)` = 429497).
- Very low KI (0.02) with high KP needs >300 samples to pull in a 100 ppm drift.
- Rerun with the real jitter once the link is up: `--jitter <J>` and `--seeds 16`.

Ayush's `model/servo.py` (on the `ayush/PTP-message-handling` branch) is a **different** servo. Its gains are in ppb and scaled by
the elapsed time, it uses conditional-integration anti-windup instead of clamping the integrator,
and it rounds differently. So its gains don't transfer one-for-one, and it can't stand in for the
RTL. Use `model/ptp_servo_ref.py` for anything that should predict the hardware.

## Open items

- Confirm the CMAC timestamp format and how t2/t3 come out (PG203). If t2/t3 are fed straight from hardware instead of through firmware, add a direct sample port. The core already has a valid/ready sample interface.
- Retune KP/KI with the real link jitter (see [Gain tuning](#gain-tuning)).
- The AXI-Lite port now runs on `tx_clk`: whoever builds the block design needs an AXI clock converter from the processor/PCIe clock.
- TX timing margin in the integrated build is thin (+65 ps). If the real CMAC design adds routing pressure, pipeline the servo's integrator add first (it's the worst path now).
- Sathya to review the `ptp_clock` / `ptp_cmac_clock` timing restructure (see [Timing fixes](#timing-fixes-to-sathyas-clock)).
- Possible extras: path-delay averaging filter, outlier rejection, a two-sample frequency estimate before lock (as linuxptp does).
