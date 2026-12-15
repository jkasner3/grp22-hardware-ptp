"""Write RTL-vs-model test vectors for tb/tb_ptp_servo_vectors.sv.

    python model/gen_servo_vectors.py              # rewrites tb/vectors/servo_core_vectors.hex
    python model/gen_servo_vectors.py --check      # exit 1 if the committed file is stale

One line per operation, space-separated hex, fixed field order:

    op en kp ki max_freq first_step step_thresh
    t1_sec t1_ns t2_sec t2_ns t3_sec t3_ns t4_sec t4_ns
    exp_offset exp_delay exp_locked exp_neg_delay exp_last_was_step
    exp_freq_valid exp_freq exp_step_valid exp_step exp_sample_count

op 0 = push a sample with this config; op 1 = pulse servo_reset (timestamps are 0;
only locked and sample_count are checked). All lines run through one servo instance,
so state (integrator, lock, held outputs) carries over between lines as in the RTL.
"""
import argparse
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from clock_loop import Loop                                    # noqa: E402
from ptp_servo_ref import (FIRST_STEP_DEFAULT, KI_DEFAULT, KP_DEFAULT,  # noqa: E402
                           MAX_FREQ_DEFAULT, ServoCore)

OUT = Path(__file__).resolve().parent.parent / "tb" / "vectors" / "servo_core_vectors.hex"
SEED = 421
M32, M48, M64 = (1 << 32) - 1, (1 << 48) - 1, (1 << 64) - 1


class Writer:
    def __init__(self):
        self.servo = ServoCore()
        self.lines = []

    def config(self, **kw):
        for k, v in kw.items():
            setattr(self.servo, k, v)

    def _cfg(self, op):
        s = self.servo
        return [f"{op:x}", f"{int(s.enabled):x}", f"{s.kp & M32:08x}", f"{s.ki & M32:08x}",
                f"{s.max_freq & M32:08x}", f"{s.first_step & M32:08x}", f"{s.step_thresh & M32:08x}"]

    def record(self, ts, r):
        f = self._cfg(0)
        for sec, ns in ts:
            f += [f"{sec:012x}", f"{ns:08x}"]
        f += [f"{r.offset & M64:016x}", f"{r.delay & M64:016x}", f"{int(r.locked):x}",
              f"{int(r.neg_delay):x}", f"{int(r.last_was_step):x}", f"{int(r.freq_valid):x}",
              f"{r.freq & M32:08x}", f"{int(r.step_valid):x}", f"{r.step & M64:016x}",
              f"{r.sample_count:08x}"]
        self.lines.append(" ".join(f))

    def sample(self, *ts):
        self.record(ts, self.servo.sample(*ts))

    def reset(self):
        self.servo.reset()
        s = self.servo
        f = self._cfg(1) + ["000000000000", "00000000"] * 4
        f += ["0" * 16, "0" * 16, f"{int(s.locked):x}", "0", "0", "0", "00000000", "0",
              "0" * 16, f"{s.sample_count:08x}"]
        self.lines.append(" ".join(f))


def rand_ts(rng, base_sec, rel_ns, wild_ns):
    """base_sec + rel_ns as a timestamp; wild_ns lets the ns field go past 1e9."""
    sec = base_sec + rel_ns // 1_000_000_000
    ns = rel_ns % 1_000_000_000
    if wild_ns:
        ns = rng.randrange(1 << 32)
    return min(max(sec, 0), M48), ns


def fuzz(w, rng, blocks, per_block):
    for _ in range(blocks):
        w.config(
            enabled=rng.random() < 0.9,
            kp=rng.choice([KP_DEFAULT, rng.randrange(2 * KP_DEFAULT), rng.randrange(1 << 32),
                           -rng.randrange(1 << 20), 0]),
            ki=rng.choice([KI_DEFAULT, rng.randrange(2 * KI_DEFAULT), rng.randrange(1 << 32),
                           -rng.randrange(1 << 20), 0]),
            max_freq=rng.choice([MAX_FREQ_DEFAULT, rng.randrange(1 << 31), rng.randrange(1 << 32),
                                 rng.randrange(1, 70000), 0, M32]),
            first_step=rng.choice([0, FIRST_STEP_DEFAULT, rng.randrange(1, 1000),
                                   rng.randrange(1 << 32)]),
            step_thresh=rng.choice([0, 0, rng.randrange(1, 100000), rng.randrange(1 << 32)]),
        )
        scale = rng.choice([100, 10_000, 1_000_000, 10**10, 10**15])
        for _ in range(per_block):
            if rng.random() < 0.03:
                w.reset()
            if rng.random() < 0.05:      # unrelated epochs, incl. 0 and 2^48-1: saturation
                ts = [(rng.choice([0, M48, rng.randrange(1 << 48)]), rng.randrange(1 << 32))
                      for _ in range(4)]
            else:
                mb = rng.choice([0, 100, 1_700_000_000, M48 - 5, rng.randrange(1 << 48)])
                sb = mb if rng.random() < 0.7 else rng.randrange(1 << 48)
                wild = rng.random() < 0.05
                off, path = rng.randint(-scale, scale), rng.randint(-1000, 10_000)
                t1r = rng.randrange(2 * 10**9)
                t3r = t1r + rng.randrange(10**7)
                ts = [rand_ts(rng, mb, t1r, wild),
                      rand_ts(rng, sb, t1r + path + off + 10**12, wild),
                      rand_ts(rng, sb, t3r + off + 10**12, wild),
                      rand_ts(rng, mb, t3r + path, wild)]
            w.sample(*ts)


def closed_loop(w, rng):
    """Realistic sequences: lock-in, steps, saturation, long tracking."""
    cases = [
        dict(drift=50_000, s_base=1_700_000_000, s_rel0=5_000, n=120),        # TB test 2
        dict(drift=-30_000, s_base=0, s_rel0=0, n=120),                       # TB test 3: step
        dict(drift=150_000, s_base=1_700_000_000, s_rel0=-3_000, n=80, jitter=0),
        dict(drift=50_000, s_base=1_700_000_000, s_rel0=0, n=60,
             cfg=dict(max_freq=655_360)),                                     # saturates at 10 ppm
        dict(drift=-90_000, s_base=1_700_000_000, s_rel0=1e6, n=60,
             cfg=dict(step_thresh=100_000)),
        dict(drift=20_000, s_base=1_700_000_000, s_rel0=200, n=200, jitter=40, wander=2.0),
        # Re-step after lock with a learned frequency: the slave's time jumps 1 ms at
        # sample 40. The integrator must survive the step (TB test 6).
        dict(drift=-40_000, s_base=1_700_000_000, s_rel0=3_000, n=80, jump_at=40,
             cfg=dict(step_thresh=100_000)),
    ]
    for c in cases:
        w.config(enabled=True, kp=KP_DEFAULT, ki=KI_DEFAULT, max_freq=MAX_FREQ_DEFAULT,
                 first_step=FIRST_STEP_DEFAULT, step_thresh=0)
        w.config(**c.get("cfg", {}))
        w.reset()
        loop = Loop(w.servo, c["drift"], s_base=c["s_base"], s_rel0=c["s_rel0"],
                    jitter_ns=c.get("jitter", 4), wander_ppb=c.get("wander", 0.0), rng=rng)
        for i in range(c["n"]):
            if i == c.get("jump_at"):
                loop.s_rel += 1e6
            _, ts, r = loop.step()
            w.record(ts, r)


def directed(w):
    """The hand-checked vectors from tb_ptp_servo_core TEST 1."""
    w.config(enabled=False)
    for ts in [((100, 0), (100, 1500), (100, 5000), (100, 5600)),
               ((100, 0), (100, 200), (100, 5000), (100, 6800)),
               ((99, 999_999_900), (100, 100), (100, 1000), (100, 1200)),
               ((1_700_000_000, 10), (1_700_000_001, 10), (1_700_000_001, 50), (1_700_000_000, 50)),
               ((1_700_000_000, 0), (0, 1000), (0, 2000), (1_700_000_000, 3000)),
               ((100, 1000), (100, 900), (100, 2000), (100, 1900))]:
        w.sample(*ts)


def build():
    rng = random.Random(SEED)
    w = Writer()
    directed(w)
    closed_loop(w, rng)
    fuzz(w, rng, blocks=60, per_block=40)
    return "\n".join(w.lines) + "\n"


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--check", action="store_true", help="fail if the committed file is stale")
    a = p.parse_args()
    text = build()
    if a.check:
        if not OUT.exists() or OUT.read_text() != text:
            print(f"{OUT} is stale: rerun python model/gen_servo_vectors.py")
            return 1
        print(f"{OUT.name} up to date ({text.count(chr(10))} vectors)")
        return 0
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(text, newline="\n")
    print(f"wrote {text.count(chr(10))} vectors to {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
