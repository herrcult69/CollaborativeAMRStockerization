#!/usr/bin/env python3
"""
Task dock-backonly R7: forward (vx > 0) and backward travel per mission phase, detection -> undock.

From a mission rosout log (milestone2_mission lines, sim time) and the pose_log.py CSV (t, gt_x, gt_y, gt_yaw deg, ...):
per phase between two log markers, the ground-truth travel along the robot heading (fwd) and against it (back), the
net displacement and the yaw change. Phases whose markers are missing (e.g. no station on-line drive) print "-".
"dock -> entry" forward = pre-align; "entry -> docked" forward = retry pull-outs.
Also the mission's still time: GT speed < 5 mm/s and yaw rate < 0.5 deg/s, mission start -> complete.

  python3 fwd_audit.py results/backonly bo_t1r1 bo_t2r1      (host: uv run --no-project python fwd_audit.py ...)
Prints one RESULT line per run (mm): rack_prealign, rack_retry, rack_undock, st_online, st_prealign, st_retry,
st_undock, fwd_total, still_s.
"""
import csv
import math
import re
import sys

R = "Rack Insertion"
S = "Station Reverse Docking"
PHASES = [  # (key, name, start regex, end regex)
    ("rack_turn", "rack 180 turn", r"PALLET DETECTED", r"REACHED Rack Staging \(turn\)"),
    ("rack_prealign", "rack dock -> entry check", r"STARTING PALLET REVERSE DOCKING: " + R,
     r"\[" + R + r"\] Entry check passed|PALLET DOCK (COMPLETE|FAILED[^:]*): " + R),
    ("rack_retry", "rack entry -> docked", r"\[" + R + r"\] Entry check passed", r"PALLET DOCK (COMPLETE|FAILED[^:]*): " + R),
    ("rack_undock", "rack undock", r"EXTRACTING FORKS \(UNDOCK\): Rack", r"UNDOCK COMPLETE: Rack"),
    ("st_online", "station on-line drive", r"Navigating to Stocker Staging \(on measured line\)",
     r"REACHED Stocker Staging \(on measured line\)"),
    ("st_turn", "station 180 turn", r"Navigating to Stocker Staging \(turn", r"REACHED Stocker Staging \(turn\)"),
    ("st_prealign", "station dock -> entry check", r"STARTING PALLET REVERSE DOCKING: " + S,
     r"\[" + S + r"\] Entry check passed|PALLET DOCK (COMPLETE|FAILED[^:]*): " + S),
    ("st_retry", "station entry -> docked", r"\[" + S + r"\] Entry check passed", r"PALLET DOCK (COMPLETE|FAILED[^:]*): " + S),
    ("st_undock", "station undock", r"EXTRACTING FORKS \(UNDOCK\): Station", r"UNDOCK COMPLETE: Station"),
]
LINE = re.compile(r"([0-9.]+) \w+ /milestone2_mission .*?\] \[topics:[^\]]*\] (.*)")


def log_lines(path):
    out = []
    for line in open(path, errors="replace"):
        m = LINE.match(line)
        if m:
            out.append((float(m.group(1)), m.group(2)))
    return out


def travel(rows):
    """(fwd m, back m, net m, yaw change deg) of GT samples."""
    fwd = back = 0.0
    for p, q in zip(rows, rows[1:]):
        h = math.radians(p["gt_yaw"])
        s = (q["gt_x"] - p["gt_x"]) * math.cos(h) + (q["gt_y"] - p["gt_y"]) * math.sin(h)
        if s > 0:
            fwd += s
        else:
            back -= s
    if len(rows) < 2:
        return fwd, back, 0.0, 0.0
    net = math.hypot(rows[-1]["gt_x"] - rows[0]["gt_x"], rows[-1]["gt_y"] - rows[0]["gt_y"])
    return fwd, back, net, (rows[-1]["gt_yaw"] - rows[0]["gt_yaw"] + 180.0) % 360.0 - 180.0


def still_time(rows, v_max=0.005, w_max=0.5):
    t = 0.0
    for p, q in zip(rows, rows[1:]):
        dt = q["t"] - p["t"]
        if dt <= 0:
            continue
        v = math.hypot(q["gt_x"] - p["gt_x"], q["gt_y"] - p["gt_y"]) / dt
        w = abs((q["gt_yaw"] - p["gt_yaw"] + 180.0) % 360.0 - 180.0) / dt
        if v < v_max and w < w_max:
            t += dt
    return t


def audit(d, run):
    lines = log_lines("%s/logs/%s.log" % (d, run))
    rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open("%s/%s_pose.csv" % (d, run)))]
    res = {}
    print("== %s" % run)
    for key, name, a, b in PHASES:
        ta = next((t for t, s in lines if re.search(a, s)), None)
        tb = next((t for t, s in lines if ta is not None and t >= ta and re.search(b, s)), None)
        if ta is None or tb is None:
            print("  %-28s -" % name)
            res[key] = 0.0
            continue
        fwd, back, net, dyaw = travel([r for r in rows if ta <= r["t"] <= tb])
        res[key] = fwd * 1000.0
        print("  %-28s t %7.2f-%7.2f (%5.2f s)  fwd %6.1f mm  back %6.1f mm  net %6.1f mm  turn %+7.1f deg"
              % (name, ta, tb, tb - ta, fwd * 1000.0, back * 1000.0, net * 1000.0, dyaw))
    t0 = next((t for t, s in lines if "STARTING MILESTONE 2 MISSION" in s), None)
    t1 = next((t for t, s in lines if "MISSION COMPLETE" in s), None)
    still = still_time([r for r in rows if t0 is not None and t1 is not None and t0 <= r["t"] <= t1])
    keys = ("rack_prealign", "rack_retry", "rack_undock", "st_online", "st_prealign", "st_retry", "st_undock")
    print("RESULT test=fwd_audit run=%s %s fwd_total=%.1f still_s=%.1f" % (
        run, " ".join("%s=%.1f" % (k, res[k]) for k in keys), sum(res[k] for k in keys), still))


if __name__ == "__main__":
    for r in sys.argv[2:]:
        audit(sys.argv[1], r)
