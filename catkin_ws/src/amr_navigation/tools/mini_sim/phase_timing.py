#!/usr/bin/env python3
"""Phase timing for milestone-2 mini-sim mission logs.

Reads results/bounded/logs/<run>.log (phase markers) and results/bounded/<run>_pose.csv
(stand-still check, ground truth). Prints per-run table, mean/min/max table, top time sinks.

Phase = from its start marker to its end marker (sequential search, so a phase end is
the next phase start). Untimed banner lines (">>> [LEG n] ...") take the next timed line's stamp.

Run:  uv run python phase_timing.py [--dir DIR] [--runs bd5_t1r1 demo1 ...]
"""
import argparse
import csv
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_DIR = HERE / "results" / "bounded"
DEFAULT_RUNS = [
    "bd5_t1r1", "bd5_t1r2", "bd5_t1r3",
    "bd5_t2r1", "bd5_t2r2", "bd5_t2r3",
    "demo1", "demo2", "demo3",
]

LINE_RE = re.compile(r"^(\d+\.\d+)\s+(?:INFO|WARN|ERROR)\s")
TOPICS_RE = re.compile(r"\[topics:[^\]]*\]")
MISSION_START = r"STARTING MILESTONE 2 MISSION"
MISSION_END = r"SUCCESS: MILESTONE 2 MISSION COMPLETE"
LIFT_START = r"Moving lift"
LIFT_END = r"Target elevation .* reached"

# (name, start regex, end regex). Chained: end of one = start of next.
PHASES = [
    ("L1 move_base to Rack pre-stage", r"\[LEG 1\]", r"\[LEG 2\]"),
    ("L2 drive to Rack staging (facing)", r"\[LEG 2\]", r"Navigating to Rack Staging \(turn 1/2\)"),
    ("L2 Rack turn half 1", r"Navigating to Rack Staging \(turn 1/2\)", r"REACHED Rack Staging \(turn 1/2\)"),
    ("L2 Rack scan-match pause 1", r"REACHED Rack Staging \(turn 1/2\)", r"TURN MATCH Rack Staging 1/2"),
    ("L2 Rack turn half 2", r"Navigating to Rack Staging \(turn\)", r"REACHED Rack Staging \(turn\)"),
    ("L2 Rack scan-match pause 2", r"REACHED Rack Staging \(turn\)", r"TURN MATCH Rack Staging 2/2"),
    ("L2 Rack post-match to LEG 3", r"TURN MATCH Rack Staging 2/2", r"\[LEG 3\]"),
    ("L3 lift to pick height", r"\[LEG 3\]", r"STARTING PALLET REVERSE DOCKING: Rack"),
    ("L3 reverse to pre-align", r"STARTING PALLET REVERSE DOCKING: Rack", r"PRE-ALIGN"),
    ("L3 pre-align to entry check", r"PRE-ALIGN", r"Entry check passed"),
    ("L3 reverse insert to dock done", r"Entry check passed", r"PALLET DOCK COMPLETE: Rack"),
    ("L3 lift up (after dock)", r"PALLET DOCK COMPLETE: Rack", r"EXTRACTING FORKS \(UNDOCK\): Rack"),
    ("L3 undock extraction", r"EXTRACTING FORKS \(UNDOCK\): Rack", r"UNDOCK COMPLETE: Rack"),
    ("Transit to LEG 4", r"UNDOCK COMPLETE: Rack", r"\[LEG 4\]"),
    ("L4 move_base to Station pre-stage", r"\[LEG 4\]", r"\[LEG 5\]"),
    ("L5 drive to Stocker staging (facing)", r"\[LEG 5\]", r"Navigating to Stocker Staging \(on measured line\)"),
    ("L5 drive on measured line", r"Navigating to Stocker Staging \(on measured line\)", r"Navigating to Stocker Staging \(turn 1/2\)"),
    ("L5 Stocker turn half 1", r"Navigating to Stocker Staging \(turn 1/2\)", r"REACHED Stocker Staging \(turn 1/2\)"),
    ("L5 Stocker scan-match pause 1", r"REACHED Stocker Staging \(turn 1/2\)", r"TURN MATCH Stocker Staging 1/2"),
    ("L5 Stocker turn half 2", r"Navigating to Stocker Staging \(turn\)", r"REACHED Stocker Staging \(turn\)"),
    ("L5 Stocker scan-match pause 2", r"REACHED Stocker Staging \(turn\)", r"TURN MATCH Stocker Staging 2/2"),
    ("L5 post-match to LEG 6", r"TURN MATCH Stocker Staging 2/2", r"\[LEG 6\]"),
    ("L6 reverse to entry check", r"\[LEG 6\]", r"Entry check passed"),
    ("L6 reverse insert to dock done", r"Entry check passed", r"PALLET DOCK COMPLETE: Station"),
    ("L6 lift to deposit height", r"PALLET DOCK COMPLETE: Station", r"EXTRACTING FORKS \(UNDOCK\): Station"),
    ("L6 undock extraction", r"EXTRACTING FORKS \(UNDOCK\): Station", r"UNDOCK COMPLETE: Station"),
    ("L6 lift down to 0 (to mission end)", r"UNDOCK COMPLETE: Station", MISSION_END),
]

STILL_V = 0.01  # m/s, ground-truth linear speed below this = still
STILL_W = 0.02  # rad/s, ground-truth yaw rate below this = still


def load_log(path):
    """Return (lines, stamps). Untimed lines take the next timed line's stamp."""
    lines, stamps = [], []
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = LINE_RE.match(raw)
        stamps.append(float(m.group(1)) if m else None)
        lines.append(TOPICS_RE.sub("", raw))
    nxt = None
    for i in range(len(stamps) - 1, -1, -1):
        if stamps[i] is None:
            stamps[i] = nxt
        else:
            nxt = stamps[i]
    return lines, stamps


def find(lines, stamps, pat, start_idx):
    rx = re.compile(pat)
    for i in range(start_idx, len(lines)):
        if stamps[i] is not None and rx.search(lines[i]):
            return i
    return None


def segment_phases(lines, stamps):
    """Return dict name -> (t0, t1) or None, plus mission (t0, t1) and lift total."""
    res = {}
    ms = find(lines, stamps, MISSION_START, 0)
    me = find(lines, stamps, MISSION_END, ms + 1) if ms is not None else None
    if ms is None or me is None:
        return None, None, None
    mission = (stamps[ms], stamps[me])
    cursor = ms
    for name, s_pat, e_pat in PHASES:
        si = find(lines, stamps, s_pat, cursor)
        if si is None:
            res[name] = None
            continue
        ei = find(lines, stamps, e_pat, si + 1)
        if ei is None:
            res[name] = None
            continue
        res[name] = (stamps[si], stamps[ei])
        cursor = ei
    # lift motion: sum of "Moving lift" -> "Target elevation reached" pairs
    lift_total, lift_n, open_t = 0.0, 0, None
    lrx_s, lrx_e = re.compile(LIFT_START), re.compile(LIFT_END)
    for i in range(ms, me + 1):
        if stamps[i] is None:
            continue
        if open_t is None and lrx_s.search(lines[i]):
            open_t = stamps[i]
        elif open_t is not None and lrx_e.search(lines[i]):
            lift_total += stamps[i] - open_t
            lift_n += 1
            open_t = None
    res["__lift__"] = (lift_total, lift_n)
    return res, mission, None


def load_pose(path):
    """Ground-truth rows (t, x, y, yaw), duplicates by t removed."""
    out, last_t = [], None
    with path.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            t = float(row["t"])
            if last_t is not None and t <= last_t:
                continue
            out.append((t, float(row["gt_x"]), float(row["gt_y"]), float(row["gt_yaw"])))
            last_t = t
    intervals = []  # (t0, t1, is_still)
    for a, b in zip(out, out[1:]):
        dt = b[0] - a[0]
        v = math.hypot(b[1] - a[1], b[2] - a[2]) / dt
        dyaw = (b[3] - a[3] + math.pi) % (2 * math.pi) - math.pi
        w = abs(dyaw) / dt
        intervals.append((a[0], b[0], v < STILL_V and w < STILL_W))
    return intervals


def still_seconds(intervals, w0, w1):
    total = 0.0
    for t0, t1, still in intervals:
        if not still:
            continue
        ov = min(t1, w1) - max(t0, w0)
        if ov > 0:
            total += ov
    return total


def fmt(x, width=7):
    return " " * (width - 1) + "-" if x is None else f"{x:{width}.2f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", type=Path, default=DEFAULT_DIR)
    ap.add_argument("--runs", nargs="+", default=DEFAULT_RUNS)
    args = ap.parse_args()

    per_run = {}  # run -> {phase: (dur, still_s) | None, "__mission__": dur, "__lift__": (s, n)}
    for run in args.runs:
        log = args.dir / "logs" / f"{run}.log"
        pose = args.dir / f"{run}_pose.csv"
        if not log.exists():
            print(f"# WARN missing log {log}", file=sys.stderr)
            continue
        lines, stamps = load_log(log)
        phases, mission, _ = segment_phases(lines, stamps)
        if phases is None:
            print(f"# WARN no mission start/end in {run}", file=sys.stderr)
            continue
        intervals = load_pose(pose) if pose.exists() else []
        row = {"__mission__": (mission[1] - mission[0], None)}
        for name, _, _ in PHASES:
            seg = phases.get(name)
            if seg is None:
                row[name] = None
                continue
            dur = seg[1] - seg[0]
            still = still_seconds(intervals, seg[0], seg[1]) if intervals else None
            row[name] = (dur, still)
        row["__lift__"] = phases["__lift__"]
        per_run[run] = row

    runs = list(per_run)
    if not runs:
        print("# no runs parsed")
        return

    print(f"# Phase timing, {len(runs)} runs, dir {args.dir}")
    print("Times = sim seconds from log stamps. Phase = start marker -> end marker.\n")

    # 1. marker table
    print("## Phase markers")
    print("| # | phase | start marker (regex) | end marker (regex) |")
    print("|---|---|---|---|")
    for i, (name, s, e) in enumerate(PHASES, 1):
        print(f"| {i} | {name} | `{s}` | `{e}` |")
    print()

    # 2. per-run durations
    print("## Per run, duration s")
    hdr = "| phase | " + " | ".join(runs) + " | mean |"
    print(hdr)
    print("|---" * (len(runs) + 2) + "|")
    for name, _, _ in PHASES:
        vals = [per_run[r][name][0] if per_run[r][name] else None for r in runs]
        present = [v for v in vals if v is not None]
        mean = sum(present) / len(present) if present else None
        print(f"| {name} | " + " | ".join(fmt(v, 6) for v in vals) + f" | {fmt(mean, 6)} |")
    mis = [per_run[r]["__mission__"][0] for r in runs]
    print(f"| **MISSION TOTAL** | " + " | ".join(fmt(v, 6) for v in mis) + f" | {fmt(sum(mis)/len(mis), 6)} |")
    lifts = [per_run[r]["__lift__"][0] for r in runs]
    print(f"| lift motion (sum of moves) | " + " | ".join(fmt(v, 6) for v in lifts) + f" | {fmt(sum(lifts)/len(lifts), 6)} |")
    print()

    # 3. stats per phase
    print("## Per phase stats over runs")
    print("| phase | n | mean s | min s | max s | mean % mission | mean still s | still % |")
    print("|---|---|---|---|---|---|---|---|")
    stats = []
    for name, _, _ in PHASES:
        items = [per_run[r][name] for r in runs if per_run[r][name] is not None]
        if not items:
            print(f"| {name} | 0 | - | - | - | - | - | - |")
            continue
        durs = [d for d, _ in items]
        stills = [s for _, s in items if s is not None]
        mean = sum(durs) / len(durs)
        pct = sum(d / per_run[r]["__mission__"][0] for r, d in zip(
            [r for r in runs if per_run[r][name] is not None], durs)) / len(durs) * 100
        still_mean = sum(stills) / len(stills) if stills else None
        still_pct = (sum(s / d for s, d in zip(stills, durs[:len(stills)]) if d > 0) / len(stills) * 100) if stills else None
        stats.append((mean, name))
        print(f"| {name} | {len(durs)} | {mean:.2f} | {min(durs):.2f} | {max(durs):.2f} | {pct:.1f} | "
              f"{fmt(still_mean, 1).strip()} | {fmt(still_pct, 1).strip()} |")
    m_all = sum(mis) / len(mis)
    print(f"| **mission** | {len(mis)} | {m_all:.2f} | {min(mis):.2f} | {max(mis):.2f} | 100 | - | - |")
    print()

    # 4. top sinks
    print("## Top 5 time sinks (mean s, % mission)")
    for rank, (mean, name) in enumerate(sorted(stats, reverse=True)[:5], 1):
        print(f"{rank}. {name}: {mean:.2f} s ({mean / m_all * 100:.1f} %)")


if __name__ == "__main__":
    main()
