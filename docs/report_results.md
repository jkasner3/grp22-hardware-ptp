# Results for the final report (servo, clock, verification)

Material for the report and slides, ready to paste: tables, figures with captions, and the claims
they support. Everything here comes from simulation and from Vivado implementation on the U55C
part. Nothing has run on the board yet; say so in the report. Design details are in
[servo.md](servo.md).

Figures are in `docs/figures/` (PNG, 200 dpi). To regenerate them from the committed data:
`python docs/figures/make_figures.py`. After a new run of `tests/system/run_system.ps1`, add `--collect`.

## 1. What was built and verified

| Block | Owner | Verified by |
|---|---|---|
| PTP servo core (offset/delay, step, PI, anti-windup) | Joe | Hand-computed vectors; closed-loop testbench; **bit-exact match with a Python model on 3224 vectors** |
| AXI-Lite register block (sample in, results/status out) | Joe | 10-part register testbench |
| Adjustable ToD clock, TX→RX copy, commands | Sathya (timing fixes: Joe) | Sathya's testbenches; **cycle-exact equivalence** of the timing-fixed clock with the original (300k random cycles); RX faster/slower than TX |
| PTP message handling, exchange assembly | Ayush | Ayush's C tests |
| Driver: finished sample → servo | Joe | C tests on a fake register file; **co-simulation against the real RTL** |
| Lab accuracy measurement (probes + `score.py`) | Ayush | Ayush's tests; **scored simulated captures end to end** |
| **Whole system, closed loop** | Joe | **End-to-end simulation: master → link → CMAC timestamps → firmware → servo → clock** |

Regression: 9 RTL testbenches (`sim/run_sim.ps1`), 3 system scenarios (`tests/system/run_system.ps1`),
plus the C and Python suites. All pass. Every new test was checked to **fail** on a deliberately
broken design (mutation testing), so a pass means something.

## 2. Implementation on the U55C (xcu55c-fsvh2892-2L-e, out-of-context, 322.27 MHz)

| Build | Worst setup slack | Hold | LUTs | FFs | DSPs |
|---|---|---|---|---|---|
| Servo + register block only | +0.353 ns | met | ~1.9k | ~1.8k | 16 |
| Servo + clock + TX→RX copy (two clock domains) | **+0.065 ns TX, +0.772 ns RX** | met (+0.021 ns) | 3470 (0.27%) | 3287 (0.13%) | 20 (0.22%) |

The integrated design first failed timing at −1.54 ns. Two of the clock's long add → compare → subtract
chains were restructured into parallel candidates. A random-stimulus testbench proves the new
clock is cycle-for-cycle identical to the original, so behavior is unchanged. The clock-domain
crossing is constrained and has no critical CDC warnings. The TX margin is thin. The CMAC is not
in this build yet; the full design needs its own timing check.

## 3. End-to-end system simulation

**Setup** (for the methods section). A PTP master with ideal time, a link with 50 ns each way plus
0–2 ns jitter, and CMAC-style timestamping on the board's 322 MHz clocks. The firmware is the real
C code, running inside the simulator. The RTL is the real design. The board's oscillator is off by
tens of ppm; the RX clock is recovered from the master, as on a real link. The simulator knows true
time, so we measure the board clock's **actual** error, not the servo's estimate of it. Time is
compressed 500× (one Sync every 2 ms, gains 500× linuxptp's 0.7 / 0.3 ppb/ns), so the loop behaves
per sample as it would at 1 Sync/s.

| Scenario | Conditions | Settled error, TX / RX ToD (worst) | Mean error |
|---|---|---|---|
| direct | oscillator +80 ppm | **2.4 / 4.1 ns** | −0.6 ns |
| tc | −120 ppm; transparent clock adds 0.2–5 µs per packet; master time jumps 1 ms mid-run | **2.7 / 4.1 ns** | −1.1 ns |
| asym | +40 ppm; 80 ns master→board, 40 ns back | 3.0 / 4.6 ns around −20 ns | −20.9 ns (theory −20 ns) |

![Lock-in](figures/fig1_lockin.png)

**Figure 1. Lock-in.** After stepping from time 0 to the master's TAI time, the board clock pulls in
from up to 250 ns of error and settles within ~8 Sync intervals (8 s at 1 Sync/s) in all three
scenarios. The asym scenario settles at −20 ns: see Figure 4.

![Settled accuracy](figures/fig2_settled.png)

**Figure 2. Settled accuracy.** True error of the TX and RX time-of-day after lock: within ±3 ns
(TX) and ±4.6 ns (RX). The floor comes from the 3.1 ns clock period and 1 ns timestamp resolution,
not from the servo. RX is slightly worse because its copy of the time crosses clock domains with a
fixed 5.5-cycle latency compensation, while the synchronizer's real latency varies by one cycle.

![Re-step fix](figures/fig3_restep.png)

**Figure 3. A bug the system simulation found.** When the master's time jumps after lock, the
servo steps the clock. The original design also cleared its integrator, the learned oscillator
frequency. The clock then drifted by up to 246 ns while relearning it, which is about 120 µs at the
real 1 Sync/s. linuxptp keeps its frequency estimate across a step, and so does the fixed design.
The unit tests had missed this because they ran without a frequency error at the time of the jump;
they now cover it.

![Asymmetry](figures/fig4_asymmetry.png)

**Figure 4. Path asymmetry.** With 80 ns out and 40 ns back, PTP measures ~0 offset, but the board
is really 20 ns behind: half the asymmetry, exactly as theory says. The lab's probe measurement
uses the same link, so its midpoint is blind too (+0.3 ns). Only the bounds, which assume nothing
about symmetry, still contain the truth. Asymmetry has to be calibrated separately in the lab.

## 4. Claims we can make, and their limits

- **Can claim:** the hardware servo and clock, driven by the real firmware, hold the board within
  ~3 ns (TX) / ~5 ns (RX) of the master in simulation, with realistic oscillator error, jitter,
  transparent clocks and a master time jump. That's well inside the ~1 µs target and the "tens of ns"
  goal from the proposal.
- **Can claim:** the design meets timing at 322 MHz on the U55C (without the CMAC) and uses <0.3% of
  the device.
- **Cannot claim yet:** any hardware measurement. The real accuracy will also include CMAC timestamp
  latency and the master NIC's timestamp quality, and any link asymmetry adds error that PTP cannot see.
- **Simulation assumptions:** time compression (per-sample loop dynamics match 1 Sync/s, but
  oscillator wander over a real second isn't modeled); ideal master; CMAC timestamps modeled as
  sampling our clock at the MAC clock edge.

## 5. Gain tuning (bit-accurate model, 1 Sync/s, ±100 ppm, 300 samples)

| KP / KI (ppb/ns) | Settle (samples) | RMS, 4 ns jitter | RMS, 20 ns jitter + wander |
|---|---|---|---|
| **0.7 / 0.3 (default, = linuxptp)** | 13 | 2.8 ns | 12.1 ns |
| 0.5 / 0.1 | 21 | 2.0 ns | 9.1 ns |
| 0.3 / 0.05 | 48 | 1.5 ns | 8.8 ns |

With hardware-grade timestamps the linuxptp defaults are within ~1 ns of the best and lock fastest.
If the real link jitter is tens of ns, 0.5 / 0.1 is ~25% better.
