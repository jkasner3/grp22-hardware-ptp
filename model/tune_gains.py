"""Sweep the servo's KP/KI on the bit-accurate model in a closed loop.

    python model/tune_gains.py                  # default sweep, prints markdown tables
    python model/tune_gains.py --jitter 4 20 --wander 0 1 --seeds 8

For every (jitter, wander) condition and every (kp, ki) pair it runs `--seeds`
closed loops (model/clock_loop.py) with a random slave drift in +/-100 ppm and a
random start offset in +/-10 us (below the 20 us first-step threshold), and reports:

  settle  samples until |true offset| stays below max(100 ns, 3*jitter) for good
          (worst over seeds; "-" if it never settles)
  rms     RMS true offset over the second half of the run (mean over seeds), ns
  peak    worst |true offset| over the second half (worst over seeds), ns

jitter: each of t1..t4 gets independent uniform integer noise in [-J, J] ns.
wander: slave frequency random walk, std-dev W ppb per sample (oscillator noise).
Gains are per sample, in ppb per ns (the RTL registers hold them as Q16.16
scaled_ppm/ns; ptp_servo_ref.ppb_to_gain converts).
"""
import argparse
import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from clock_loop import Loop                         # noqa: E402
from ptp_servo_ref import ServoCore, ppb_to_gain    # noqa: E402

DEFAULT_KP = [0.1, 0.2, 0.3, 0.5, 0.7, 1.0, 1.3]
DEFAULT_KI = [0.02, 0.05, 0.1, 0.2, 0.3, 0.5]


def run(kp, ki, jitter, wander, seed, n):
    rng = random.Random(seed)
    drift = rng.uniform(-100_000, 100_000)
    s_rel0 = rng.uniform(-10_000, 10_000)
    servo = ServoCore(kp=ppb_to_gain(kp), ki=ppb_to_gain(ki))
    loop = Loop(servo, drift, s_rel0=s_rel0, jitter_ns=jitter, wander_ppb=wander, rng=rng)
    offs = [loop.step()[0] for _ in range(n)]
    band = max(100.0, 3.0 * jitter)
    settle = next((i for i in range(n) if all(abs(o) < band for o in offs[i:])), None)
    tail = offs[n // 2:]
    return settle, math.sqrt(sum(o * o for o in tail) / len(tail)), max(map(abs, tail))


def sweep(kps, kis, jitter, wander, seeds, n):
    res = {}
    for kp in kps:
        for ki in kis:
            runs = [run(kp, ki, jitter, wander, 1000 * s + 7, n) for s in range(seeds)]
            settles = [r[0] for r in runs]
            res[kp, ki] = (None if None in settles else max(settles),
                           sum(r[1] for r in runs) / seeds, max(r[2] for r in runs))
    return res


def fmt(v):
    settle, rms, peak = v
    if settle is None:
        return "unstable" if rms > 1e4 else f"- / {rms:.1f} / {peak:.0f}"
    return f"{settle} / {rms:.1f} / {peak:.0f}"


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--kp", type=float, nargs="+", default=DEFAULT_KP)
    p.add_argument("--ki", type=float, nargs="+", default=DEFAULT_KI)
    p.add_argument("--jitter", type=int, nargs="+", default=[4, 20, 50])
    p.add_argument("--wander", type=float, nargs="+", default=[0.0, 1.0])
    p.add_argument("--seeds", type=int, default=4)
    p.add_argument("--samples", type=int, default=300)
    a = p.parse_args()

    for jitter in a.jitter:
        for wander in a.wander:
            res = sweep(a.kp, a.ki, jitter, wander, a.seeds, a.samples)
            print(f"\n### jitter +/-{jitter} ns, wander {wander} ppb/sample "
                  f"(settle samples / tail RMS ns / tail peak ns)\n")
            print("| kp \\ ki | " + " | ".join(f"{ki:g}" for ki in a.ki) + " |")
            print("|---" * (len(a.ki) + 1) + "|")
            for kp in a.kp:
                print(f"| **{kp:g}** | " + " | ".join(fmt(res[kp, ki]) for ki in a.ki) + " |")
            ok = {k: v for k, v in res.items() if v[0] is not None}
            if ok:
                best = min(ok, key=lambda k: ok[k][1])
                print(f"\nbest RMS: kp={best[0]:g} ki={best[1]:g} -> {fmt(ok[best])}; "
                      f"linuxptp default 0.7/0.3 -> {fmt(res.get((0.7, 0.3), (None, 0, 0)))}")


if __name__ == "__main__":
    main()
