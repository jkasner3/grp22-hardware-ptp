"""Report figures from the end-to-end system simulation (tests/system).

    python docs/figures/make_figures.py                 # plot from docs/figures/data
    python docs/figures/make_figures.py --collect       # first copy CSVs from tests/system/build
    python docs/figures/make_figures.py --collect-old   # copy build/tc as the old-servo run

Data: docs/figures/data/<scenario>/{truth,samples,master,board}.csv, as written by
tests/system/run_system.ps1. tc_oldservo is the tc scenario run with the servo's
pre-fix behaviour (integrator cleared on a step), kept for figure 3.
Needs matplotlib.
"""
import argparse
import csv
import shutil
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import MaxNLocator  # noqa: E402

HERE = Path(__file__).resolve().parent
DATA = HERE / "data"
BUILD = HERE.parents[1] / "tests" / "system" / "build"
SCENARIOS = ["direct", "tc", "asym"]
SETTLE = {"direct": 20, "tc": 30, "asym": 20}
BIAS = {"direct": 0.0, "tc": 0.0, "asym": -20.0}
LABEL = {
    "direct": "direct: +80 ppm oscillator",
    "tc": "tc: −120 ppm, transparent clock",
    "asym": "asym: +40 ppm, 80/40 ns path",
}

# Reference categorical palette, first three slots (validated all-pairs, light mode).
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
COLOR = {"direct": BLUE, "tc": ORANGE, "asym": AQUA}
TEXT, TEXT2, GRID, SURFACE = "#191919", "#666666", "#e6e6e6", "#ffffff"

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 10, "axes.edgecolor": GRID,
    "axes.labelcolor": TEXT2, "xtick.color": TEXT2, "ytick.color": TEXT2,
    "axes.titlecolor": TEXT, "axes.titlesize": 11, "axes.titleweight": "bold",
    "axes.titlelocation": "left", "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.8, "axes.axisbelow": True, "axes.spines.top": False,
    "axes.spines.right": False, "legend.frameon": False, "figure.facecolor": SURFACE,
    "savefig.facecolor": SURFACE, "lines.linewidth": 2.0,
})


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def truth(scn):
    rows = read(DATA / scn / "truth.csv")
    return [{k: float(v) for k, v in r.items()} for r in rows]


def collect(dest_names):
    for src, dst in dest_names:
        (DATA / dst).mkdir(parents=True, exist_ok=True)
        for name in ("truth.csv", "samples.csv", "master.csv", "board.csv"):
            shutil.copy(BUILD / src / name, DATA / dst / name)
        print(f"collected {src} -> data/{dst}")


def save(fig, name):
    fig.savefig(HERE / name, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print("wrote", HERE / name)


# ---------------------------------------------------------------- figure 1
def fig_lockin():
    fig, ax = plt.subplots(figsize=(7.5, 3.8))
    for scn in SCENARIOS:
        rows = [r for r in truth(scn) if 2 <= r["sync"] <= 20]
        x = [r["sync"] for r in rows]
        ax.fill_between(x, [r["tx_err_min_ns"] for r in rows], [r["tx_err_max_ns"] for r in rows],
                        color=COLOR[scn], alpha=0.15, linewidth=0)
        ax.plot(x, [r["tx_err_mean_ns"] for r in rows], color=COLOR[scn], label=LABEL[scn])
        dy = {"direct": 7, "tc": -6, "asym": -4}[scn]     # direct and tc both end at ~0
        ax.annotate(scn, (x[-1], rows[-1]["tx_err_mean_ns"]), xytext=(6, dy),
                    textcoords="offset points", va="center", color=TEXT, fontsize=9)
    ax.axhline(0, color=TEXT2, linewidth=0.8)
    ax.set_xlabel("Sync interval (2 ms each in simulation, 1 s at the real rate)")
    ax.set_ylabel("board clock − master time (ns)")
    ax.set_title("Lock-in after the first step: board clock error per Sync interval")
    ax.set_xticks(range(2, 21, 2))
    ax.legend(loc="lower right", fontsize=9)
    ax.text(0, -0.2, "Line: mean true error over the interval; band: min–max. "
            "Interval 1 (before the epoch-0 → TAI step) is off scale and omitted.",
            transform=ax.transAxes, fontsize=8, color=TEXT2)
    save(fig, "fig1_lockin.png")


# ---------------------------------------------------------------- figure 2
def fig_settled():
    fig, axes = plt.subplots(1, 3, figsize=(9.5, 3.4), sharey=True)
    for ax, scn in zip(axes, SCENARIOS):
        rows = [r for r in truth(scn) if r["sync"] > SETTLE[scn]]
        x = [r["sync"] for r in rows]
        b = BIAS[scn]
        for kind, col, name in (("tx", BLUE, "TX ToD"), ("rx", ORANGE, "RX ToD")):
            ax.fill_between(x, [r[f"{kind}_err_min_ns"] - b for r in rows],
                            [r[f"{kind}_err_max_ns"] - b for r in rows], color=col, alpha=0.18,
                            linewidth=0)
            ax.plot(x, [r[f"{kind}_err_mean_ns"] - b for r in rows], color=col, label=name)
        worst_tx = max(max(abs(r["tx_err_min_ns"] - b), abs(r["tx_err_max_ns"] - b)) for r in rows)
        worst_rx = max(max(abs(r["rx_err_min_ns"] - b), abs(r["rx_err_max_ns"] - b)) for r in rows)
        ax.set_title(LABEL[scn].split(":")[0], fontsize=10)
        ax.text(0.02, 0.04, f"worst |TX| {worst_tx:.1f} ns, |RX| {worst_rx:.1f} ns",
                transform=ax.transAxes, fontsize=8, color=TEXT)
        ax.axhline(0, color=TEXT2, linewidth=0.8)
        ax.set_xlabel("Sync interval")
        ax.xaxis.set_major_locator(MaxNLocator(integer=True))
        ax.set_ylim(-7, 7)
    axes[0].set_ylabel("error − expected (ns)")
    axes[0].legend(loc="upper left", fontsize=8, ncol=2)
    fig.suptitle("Settled accuracy: true board clock error, TX and RX time-of-day",
                 x=0.06, ha="left", fontsize=11, fontweight="bold", color=TEXT)
    fig.text(0.06, -0.06, "Expected = 0 ns, except asym: −20 ns (half the 40 ns path asymmetry, "
             "which PTP cannot see). Line: mean; band: min–max per interval.",
             fontsize=8, color=TEXT2)
    fig.tight_layout()
    save(fig, "fig2_settled.png")


# ---------------------------------------------------------------- figure 3
def fig_restep():
    fig, ax = plt.subplots(figsize=(7.5, 3.8))
    lo, hi = 20, 40
    for scn, col, name in (("tc_oldservo", ORANGE, "before the fix: step clears the integrator"),
                           ("tc", BLUE, "after the fix: integrator kept across the step")):
        rows = [r for r in truth(scn) if lo <= r["sync"] <= hi and r["sync"] != 25]
        x = [r["sync"] for r in rows]
        ax.fill_between(x, [r["tx_err_min_ns"] for r in rows], [r["tx_err_max_ns"] for r in rows],
                        color=col, alpha=0.15, linewidth=0)
        ax.plot(x, [r["tx_err_mean_ns"] for r in rows], color=col, label=name, marker="o",
                markersize=4)
    ax.axvline(25, color=TEXT2, linewidth=0.8, linestyle="--")
    ax.annotate("master time jumps 1 ms →\nservo steps (interval 25,\noff scale, omitted)",
                (25, -150), xytext=(-8, 0), textcoords="offset points", ha="right",
                fontsize=8, color=TEXT2)
    ax.axhline(0, color=TEXT2, linewidth=0.8)
    ax.set_xlim(lo - 0.5, hi + 0.5)
    ax.set_xticks(range(lo, hi + 1, 2))
    ax.set_xlabel("Sync interval (2 ms each in simulation, 1 s at the real rate)")
    ax.set_ylabel("board clock − master time (ns)")
    ax.set_title("Re-step after lock, −120 ppm oscillator: servo before vs. after the fix")
    ax.legend(loc="lower right", fontsize=9)
    ax.text(0, -0.2, "At the real 1 Sync/s the 'before' excursion scales ×500 "
            "(about 120 µs); after the fix the step costs nothing.",
            transform=ax.transAxes, fontsize=8, color=TEXT2)
    save(fig, "fig3_restep.png")


# ---------------------------------------------------------------- figure 4
def fig_asym():
    scn = "asym"
    t = [r for r in truth(scn) if r["sync"] > SETTLE[scn]]
    true_mean = sum(r["tx_err_mean_ns"] for r in t) / len(t)
    s = [r for r in read(DATA / scn / "samples.csv") if int(r["sample"]) > SETTLE[scn]]
    servo_mean = sum(float(r["offset_ns"]) for r in s) / len(s)
    m = {r["probe"]: r for r in read(DATA / scn / "master.csv")}
    lows, ups, mids = [], [], []
    for r in read(DATA / scn / "board.csv"):
        if r["probe"] in m and r["board_tx_ns"] and m[r["probe"]]["master_rx_ns"]:
            t1, t4 = int(m[r["probe"]]["master_tx_ns"]), int(m[r["probe"]]["master_rx_ns"])
            t2, t3 = int(r["board_rx_ns"]), int(r["board_tx_ns"])
            lo, up = t3 - t4, t2 - t1
            lows.append(lo); ups.append(up); mids.append((lo + up) / 2)
    mid_mean = sum(mids) / len(mids)
    lo_mean, up_mean = sum(lows) / len(lows), sum(ups) / len(ups)

    fig, ax = plt.subplots(figsize=(7.5, 3.0))
    rows = [("Probe bounds [L, U] (score.py bound mode)", None),
            ("Probe midpoint (score.py symmetric mode)", mid_mean),
            ("Servo's measured offset (PTP)", servo_mean),
            ("True board error (testbench)", true_mean)]
    for i, (name, v) in enumerate(rows):
        if v is None:
            ax.plot([lo_mean, up_mean], [i, i], color=BLUE, linewidth=2, solid_capstyle="round")
            ax.plot([lo_mean, up_mean], [i, i], "|", color=BLUE, markersize=12, markeredgewidth=2)
            ax.annotate(f"[{lo_mean:.0f}, {up_mean:.0f}] ns: contains the truth",
                        (up_mean, i), xytext=(6, 0), textcoords="offset points", va="center",
                        fontsize=8, color=TEXT)
        else:
            truth_row = name.startswith("True")
            col = ORANGE if truth_row else BLUE
            ax.plot([v], [i], "o", color=col, markersize=9, markeredgecolor=SURFACE,
                    markeredgewidth=2)
            # the truth label goes left, clear of the zero line
            ax.annotate(f"{v:+.1f} ns".replace("-", "−"), (v, i),
                        xytext=(-9 if truth_row else 9, 0), textcoords="offset points",
                        va="center", ha="right" if truth_row else "left", fontsize=9, color=TEXT)
    ax.set_yticks(range(len(rows)), [r[0] for r in rows], fontsize=9)
    ax.axvline(0, color=TEXT2, linewidth=0.8)
    ax.axvline(-20, color=ORANGE, linewidth=0.8, linestyle=":")
    ax.set_xlim(-80, 110)
    ax.grid(axis="y", visible=False)
    ax.set_xlabel("board clock − master time (ns)")
    ax.set_title("Path asymmetry is invisible to PTP", loc="left")
    ax.text(0, -0.32, "80 ns master→board, 40 ns back. Theory: the board settles at "
            "−(80 − 40)/2 = −20 ns (dotted), while PTP and the probe midpoint both read ~0.\n"
            "Means over the settled samples / 30 probes.", transform=ax.transAxes,
            fontsize=8, color=TEXT2, va="top")
    save(fig, "fig4_asymmetry.png")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--collect", action="store_true", help="copy CSVs from tests/system/build")
    p.add_argument("--collect-old", action="store_true", help="copy build/tc as tc_oldservo")
    a = p.parse_args()
    if a.collect:
        collect([(s, s) for s in SCENARIOS])
    if a.collect_old:
        collect([("tc", "tc_oldservo")])
    fig_lockin()
    fig_settled()
    if (DATA / "tc_oldservo" / "truth.csv").exists():
        fig_restep()
    fig_asym()


if __name__ == "__main__":
    main()
