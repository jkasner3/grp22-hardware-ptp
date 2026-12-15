"""Score a direct-link PTP holdout capture. Exit 0 pass, 1 fail, 2 unusable."""
import argparse
import csv
import json
import re
from fractions import Fraction


def load(path, columns):
    rows = {}
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != ["probe", *columns]:
            raise ValueError(f"{path}: unexpected CSV header")
        for row in reader:
            key = row.pop("probe")
            if not re.fullmatch("[0-9a-f]{32}", key) or key in rows or None in row:
                raise ValueError(f"{path}: duplicate or malformed probe on line {reader.line_num}")
            values = [None if row[k] == "" else int(row[k]) for k in columns]
            if any(v is not None and v < 0 for v in values):
                raise ValueError(f"{path}: negative timestamp or generation")
            rows[key] = values
    return rows


def score(master, board, count, tolerance, max_missing, mode):
    if len(master) != count or board.keys() - master.keys():
        raise ValueError("capture count mismatch or board IDs from another run")
    offsets, bounds, delays, minimum_errors = [], [], [], []
    missing = 0
    generation = None
    for key, (t1, t4) in master.items():
        t2, t3, g2, g3 = board.get(key, [None] * 4)
        if g2 is not None and g3 is not None and g2 != g3:
            raise ValueError("board clock stepped during a probe")
        for g in (g2, g3):
            if g is not None:
                if generation is not None and generation != g:
                    raise ValueError("board clock stepped during the run")
                generation = g
        if None in (t1, t2, t3, t4, g2, g3):
            missing += 1
            continue
        lower, upper = t3 - t4, t2 - t1
        if t4 < t1 or t3 < t2 or lower > upper:
            raise ValueError("impossible timing order or negative round-trip delay")
        offsets.append(Fraction(lower + upper, 2))
        delays.append(Fraction(upper - lower, 2))
        bounds.append(max(abs(lower), abs(upper)))
        minimum_errors.append(max(lower, -upper, 0))
    if not offsets or missing > max_missing:
        raise ValueError(f"{missing}/{count} probes incomplete; {len(offsets)} usable")
    absolute = sorted(map(abs, offsets))
    peak = absolute[-1] if mode == "symmetric" else max(bounds)
    result = "PASS" if peak <= tolerance else "FAIL"
    if mode == "bound" and peak > tolerance and max(minimum_errors) <= tolerance:
        result = "INCONCLUSIVE"
    return dict(result=result, mode=mode,
                complete=len(offsets), missing=missing, tolerance_ns=tolerance,
                mean_signed_offset_ns=float(sum(offsets) / len(offsets)),
                p95_abs_offset_ns=float(absolute[(95 * len(absolute) + 99)//100 - 1]),
                peak_abs_offset_ns=float(absolute[-1]), worst_bound_ns=max(bounds),
                max_mean_path_delay_ns=float(max(delays)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("master")
    p.add_argument("board")
    p.add_argument("--count", required=True, type=int)
    p.add_argument("--tolerance-ns", required=True, type=int)
    p.add_argument("--mode", choices=["bound", "symmetric"], default="bound")
    p.add_argument("--max-missing", type=int, default=0)
    a = p.parse_args()
    if a.count <= 0 or a.tolerance_ns < 0 or not 0 <= a.max_missing < a.count:
        p.error("invalid count, tolerance or missing budget")
    try:
        master = load(a.master, ["master_tx_ns", "master_rx_ns"])
        board = load(a.board, ["board_rx_ns", "board_tx_ns", "rx_generation", "tx_generation"])
        report = score(master, board, a.count, a.tolerance_ns, a.max_missing, a.mode)
    except (ValueError, TypeError, OSError) as e:
        p.exit(2, f"INCONCLUSIVE: {e}\n")
    print(json.dumps(report, indent=2))
    return {"PASS": 0, "FAIL": 1, "INCONCLUSIVE": 2}[report["result"]]


if __name__ == "__main__":
    raise SystemExit(main())
