#!/usr/bin/env python3
"""
Diag brief (task diag-fork-amcl, R1), offline: where does the rack-insertion heading error come from?

Inputs: a mission rosout log (milestone2_mission lines), a pose_log.py CSV (sim t, GT + odom pose, 20 Hz), the GT
pallet pose (/ground_truth/pallets JSON snapshot taken before the pick, or --pallet x,y,yawdeg) and optionally
the ~turn_match_dump JSON lines. Per rack insertion it prints GT yaw / odom yaw / odom error e = odom - GT at

  T0 detection done (PALLET DETECTED)        T1 after turn half 1 (TURN MATCH ... 1/2)
  T2 after the turn (TURN MATCH ... 2/2)     T3 correction applied (dock line corrected by, = T2 time)
  T4 entry check(s) [Rack Insertion]         T5 dock stop (PALLET DOCK COMPLETE / FAILED: Rack Insertion)

and the yaw budget of the final GT heading error vs the GT pallet line (dock-yaw convention):
  final = det_err (c) + match_err (a) - reverse_drift (b) + ctrl_resid
  det_err     detected line yaw (odom, moved to world with the T0 GT/odom pair) - GT pallet dock yaw
  match_err   turn_match correction - real odom yaw change T0->T3 (e(T3) - e(T0))
  reverse_drift  e(T5) - e(T3): odom yaw drift during the reverse, never corrected
  ctrl_resid  odom yaw at T5 - locked line yaw (detected + correction)
plus drive_center and fork-tip lateral (fork_tip 0.268 m behind drive_center) vs the GT pallet line at T4 / T5.

  python3 fork_yaw_trace.py --log loop1_t1.log --pose loop1_t1_pose.csv --pallets loop1_t1_pallets.json \
      --key Mini_Pallet_A2_T1 [--dump loop1_t1_tm.jsonl] [--tag d1]
"""
import argparse
import bisect
import csv
import json
import math
import re
import sys

FORK_TIP = 0.268
NODE = "/milestone2_mission"

LINE = re.compile(r"^(\d+\.\d+)\s+(\w+)\s+(\S+)\s+\[[^\]]*\]\s+(?:\[topics:[^\]]*\]\s+)?(.*)$")
NUM = r"([-+]?\d+(?:\.\d+)?)"
DETECTED = re.compile(r">>> PALLET DETECTED \(odom\): \(" + NUM + r", " + NUM + r", " + NUM + r" deg\)")
HALF = re.compile(r">>> TURN MATCH (.+) (\d)/2: (?:odometry turn error " + NUM + r" deg|not applied \((.*)\))")
TOTAL = re.compile(r">>> TURN MATCH (.+): dock line corrected by " + NUM + r" deg")
START = re.compile(r">>> STARTING PALLET REVERSE DOCKING: (.+)$")
LOCKED = re.compile(r"Target drive_center: \(" + NUM + r", " + NUM + r"\) \| Locked Yaw: " + NUM + r" deg")
ENTRY = re.compile(r"\[(.+?)\] Entry check (passed|failed): Lateral " + NUM + r"mm \| Tips " + NUM
                   + r"mm \| YawErr " + NUM + r" deg")
DOCK = re.compile(r">>> PALLET DOCK (COMPLETE|FAILED[^:]*): (.+?) at ")


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def parse_log(lines, node=NODE):
    """rosout lines -> [(t, message)] of one node (topics block stripped)."""
    out = []
    for ln in lines:
        m = LINE.match(ln.rstrip("\n"))
        if m and m.group(3) == node:
            out.append((float(m.group(1)), m.group(4)))
    return out


def find_insertions(msgs, label="Rack Insertion"):
    """Split the node messages into rack insertions: list of event dicts (times + logged values)."""
    out, cur = [], None
    det, halves, total = None, {}, None
    for t, s in msgs:
        m = DETECTED.search(s)
        if m:
            det = dict(t=t, x=float(m.group(1)), y=float(m.group(2)), yaw=float(m.group(3)))
            halves, total = {}, None
            continue
        m = HALF.search(s)
        if m and det is not None:
            k = int(m.group(2))
            halves[k] = dict(t=t, label=m.group(1), corr=float(m.group(3)) if m.group(3) else None,
                             why=m.group(4))
            continue
        m = TOTAL.search(s)
        if m and det is not None:
            total = dict(t=t, corr=float(m.group(2)))
            continue
        m = START.search(s)
        if m:
            if m.group(1).strip() == label and det is not None and cur is None:
                cur = dict(det=det, halves=halves, total=total, locked=None, entries=[], dock=None)
            continue
        if cur is not None:
            m = LOCKED.search(s)
            if m and cur["locked"] is None:
                cur["locked"] = dict(t=t, x=float(m.group(1)), y=float(m.group(2)), yaw=float(m.group(3)))
                continue
            m = ENTRY.search(s)
            if m and m.group(1) == label:
                cur["entries"].append(dict(t=t, ok=m.group(2) == "passed", lat=float(m.group(3)),
                                           tips=float(m.group(4)), yaw=float(m.group(5))))
                continue
            m = DOCK.search(s)
            if m and m.group(2).strip() == label:
                cur["dock"] = dict(t=t, status=m.group(1))
                out.append(cur)
                cur, det = None, None
    return out


def load_pose_csv(path):
    """pose_log.py CSV -> sorted list of (t, gt_x, gt_y, gt_yaw, odom_x, odom_y, odom_yaw)."""
    with open(path) as f:
        rows = [tuple(float(v) for v in r) for r in list(csv.reader(f))[1:] if r]
    rows.sort()
    return rows


def pose_at(rows, t, max_gap=0.2):
    """Nearest sample to t (None if farther than max_gap s)."""
    ts = [r[0] for r in rows]
    i = bisect.bisect_left(ts, t)
    best = min((j for j in (i - 1, i) if 0 <= j < len(rows)), key=lambda j: abs(ts[j] - t), default=None)
    if best is None or abs(ts[best] - t) > max_gap:
        return None
    return rows[best]


def odom_to_world(sample, x, y, yaw_deg):
    """Map a pose in odom to world (GT) with the rigid transform implied by one GT/odom sample pair."""
    _, gx, gy, gyaw, ox, oy, oyaw = sample
    d = math.radians(gyaw - oyaw)
    dx, dy = x - ox, y - oy
    return (gx + dx * math.cos(d) - dy * math.sin(d), gy + dx * math.sin(d) + dy * math.cos(d),
            wrap(yaw_deg + gyaw - oyaw))


def dock_yaw(pallet_yaw, near):
    """GT pallet yaw re-expressed in the dock-yaw convention: pallet yaw + k*90 closest to `near` (deg)."""
    k = round(wrap(near - pallet_yaw) / 90.0)
    return wrap(pallet_yaw + 90.0 * k)


def lateral(px, py, line_x, line_y, line_yaw_deg):
    """Signed lateral offset of (px, py) from the line through (line_x, line_y) at line_yaw (docking convention)."""
    a = math.radians(line_yaw_deg)
    return -(px - line_x) * math.sin(a) + (py - line_y) * math.cos(a)


def tip_lateral(sample, pallet, line_yaw, fork_tip=FORK_TIP):
    """(drive_center lateral, fork-tip lateral) in m from GT pose vs the GT pallet line."""
    _, gx, gy, gyaw = sample[:4]
    a = math.radians(gyaw)
    tx, ty = gx - fork_tip * math.cos(a), gy - fork_tip * math.sin(a)
    return lateral(gx, gy, pallet[0], pallet[1], line_yaw), lateral(tx, ty, pallet[0], pallet[1], line_yaw)


def analyse(ins, rows, pallet, fork_tip=FORK_TIP):
    """One insertion -> dict(points=[...], budget={...}). pallet = (x, y, yaw_deg) GT."""
    def err(s):
        return wrap(s[6] - s[3])

    det, halves, total = ins["det"], ins["halves"], ins["total"]
    t0 = det["t"]
    t1 = halves.get(1, {}).get("t")
    t2 = halves.get(2, {}).get("t")
    t3 = total["t"] if total else t2
    if t3 is None and ins["locked"]:   # turn_match off (plain turn): the line is locked at the dock start
        t3 = ins["locked"]["t"]
    corr = total["corr"] if total else sum(h["corr"] for h in halves.values() if h.get("corr") is not None)
    entries = ins["entries"]
    t5 = ins["dock"]["t"]
    s0 = pose_at(rows, t0)
    if s0 is None or pose_at(rows, t5) is None:
        raise ValueError("pose CSV does not cover T0 / T5")
    # Detected line in world and the GT pallet line in the same (dock) yaw convention
    wx, wy, wyaw = odom_to_world(s0, det["x"], det["y"], det["yaw"])
    gline = dock_yaw(pallet[2], wyaw)
    pts = []
    marks = [("T0 detect", t0), ("T1 turn 1/2", t1), ("T2 turn 2/2", t2), ("T3 corrected", t3)]
    marks += [("T4 entry %d %s" % (k + 1, "ok" if e["ok"] else "FAIL"), e["t"]) for k, e in enumerate(entries)]
    marks.append(("T5 dock " + ins["dock"]["status"].split()[0].lower(), t5))
    for name, t in marks:
        s = pose_at(rows, t) if t is not None else None
        if s is None:
            pts.append(dict(name=name, t=t))
            continue
        p = dict(name=name, t=t, gt_yaw=s[3], odom_yaw=s[6], e=err(s), gt_line_err=wrap(s[3] - gline))
        if name.startswith(("T4", "T5")):
            dc, tip = tip_lateral(s, pallet, gline, fork_tip)
            p.update(dc_lat_mm=dc * 1000.0, tip_lat_mm=tip * 1000.0)
        pts.append(p)
    # Fork-tip lateral over the reverse (from the last passed entry check, else T3, to T5): worst sample
    ok_t = [e["t"] for e in entries if e["ok"]]
    ta = ok_t[-1] if ok_t else t3
    sweep = [(r[0],) + tip_lateral(r, pallet, gline, fork_tip) for r in rows if ta <= r[0] <= t5]
    worst = max(sweep, key=lambda v: abs(v[2])) if sweep else None
    s3, s5 = pose_at(rows, t3), pose_at(rows, t5)
    e0, e3, e5 = err(s0), err(s3), err(s5)
    halves_real = {}
    prev = s0
    for k in (1, 2):
        h = halves.get(k)
        sk = pose_at(rows, h["t"]) if h else None
        if sk is not None:
            halves_real[k] = dict(logged=h.get("corr"), real=wrap(err(sk) - err(prev)), why=h.get("why"))
            prev = sk
    locked = ins["locked"]["yaw"] if ins["locked"] else wrap(det["yaw"] + corr)
    target = wrap(det["yaw"] + corr)   # 2-decimal version of the locked line yaw
    b = dict(det_err=wrap(wyaw - gline), det_lat_mm=lateral(wx, wy, pallet[0], pallet[1], gline) * 1000.0,
             corr=corr, real_turn=wrap(e3 - e0), match_err=wrap(corr - (e3 - e0)),
             reverse_drift=wrap(e5 - e3), ctrl_resid=wrap(s5[6] - target), locked_logged=locked,
             final=wrap(s5[3] - gline), halves=halves_real, retries=sum(1 for e in entries if not e["ok"]),
             gline=gline, worst_tip=dict(t=worst[0], dc_mm=worst[1] * 1000.0, tip_mm=worst[2] * 1000.0)
             if worst else None)
    b["closure"] = wrap(b["final"] - (b["det_err"] + b["match_err"] - b["reverse_drift"] + b["ctrl_resid"]))
    return dict(points=pts, budget=b)


def verdict(b, tol=0.15):
    """Largest |term| among (a) match_err, (b) reverse_drift, (c) det_err; 'none' if all under tol deg."""
    terms = {"a": abs(b["match_err"]), "b": abs(b["reverse_drift"]), "c": abs(b["det_err"])}
    k = max(terms, key=terms.get)
    return k if terms[k] >= tol else "none"


def format_report(res, title=""):
    out = []
    if title:
        out.append("## " + title)
    out.append("| point | t (s) | GT yaw | odom yaw | e = odom-GT | GT yaw - pallet line | dc lat mm | tip lat mm |")
    out.append("|---|---|---|---|---|---|---|---|")
    for p in res["points"]:
        if "gt_yaw" not in p:
            out.append("| %s | %s | n/a | | | | | |" % (p["name"], "-" if p["t"] is None else "%.2f" % p["t"]))
            continue
        out.append("| %s | %.2f | %+.2f | %+.2f | %+.3f | %+.3f | %s | %s |" % (
            p["name"], p["t"], p["gt_yaw"], p["odom_yaw"], p["e"], p["gt_line_err"],
            "%+.1f" % p["dc_lat_mm"] if "dc_lat_mm" in p else "",
            "%+.1f" % p["tip_lat_mm"] if "tip_lat_mm" in p else ""))
    b = res["budget"]
    hv = "; ".join("half %d logged %s real %+.3f" % (k, "n/a (%s)" % h["why"] if h["logged"] is None
                                                     else "%+.2f" % h["logged"], h["real"])
                   for k, h in sorted(b["halves"].items()))
    out.append("")
    out.append("budget (deg): final %+.3f = det_err(c) %+.3f + match_err(a) %+.3f - reverse_drift(b) %+.3f "
               "+ ctrl_resid %+.3f (closure %+.3f)" % (b["final"], b["det_err"], b["match_err"],
                                                       b["reverse_drift"], b["ctrl_resid"], b["closure"]))
    out.append("turn match: correction %+.2f vs real odom turn error %+.3f (%s); detected line lateral %+.1f mm; "
               "entry retries %d; verdict %s" % (b["corr"], b["real_turn"], hv, b["det_lat_mm"], b["retries"],
                                                 verdict(b)))
    if b.get("worst_tip"):
        w = b["worst_tip"]
        out.append("reverse after the entry check: worst fork-tip lateral %+.1f mm at t %.2f (drive_center %+.1f mm)"
                   % (w["tip_mm"], w["t"], w["dc_mm"]))
    return "\n".join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--log", required=True)
    ap.add_argument("--pose", required=True)
    ap.add_argument("--pallets", help="/ground_truth/pallets JSON snapshot (with --key)")
    ap.add_argument("--key", help="pallet name in the snapshot, e.g. Mini_Pallet_A2_T1")
    ap.add_argument("--pallet", help="x,y,yawdeg GT pallet pose instead of --pallets/--key")
    ap.add_argument("--dump", help="turn_match_dump JSON lines (point counts only)")
    ap.add_argument("--fork-tip", type=float, default=FORK_TIP)
    ap.add_argument("--label", default="Rack Insertion")
    ap.add_argument("--tag", default="")
    args = ap.parse_args(argv)
    if args.pallet:
        pallet = tuple(float(v) for v in args.pallet.split(","))
    else:
        with open(args.pallets) as f:
            v = json.loads(f.read())[args.key]
        pallet = (float(v[0]), float(v[1]), float(v[3]))
    with open(args.log, errors="replace") as f:
        ins = find_insertions(parse_log(f), args.label)
    rows = load_pose_csv(args.pose)
    if args.dump:
        with open(args.dump) as f:
            for ln in f:
                d = json.loads(ln)
                print("dump %s: before %d / after %d points" % (d["label"], len(d["before"] or []),
                                                                 len(d["after"] or [])))
    if not ins:
        print("no '%s' insertion found in %s" % (args.label, args.log))
        return 1
    for k, one in enumerate(ins):
        res = analyse(one, rows, pallet, args.fork_tip)
        print(format_report(res, "%s %s insertion %d" % (args.tag, args.label, k + 1)))
        b = res["budget"]
        t5 = [p for p in res["points"] if p["name"].startswith("T5")][0]
        print("RESULT test=fork_yaw_trace tag=%s n=%d final=%.3f det_err=%.3f match_err=%.3f reverse_drift=%.3f "
              "ctrl_resid=%.3f corr=%.2f real_turn=%.3f det_lat_mm=%.1f t5_tip_lat_mm=%.1f t5_dc_lat_mm=%.1f "
              "worst_tip_mm=%.1f worst_tip_t=%.2f retries=%d verdict=%s" % (args.tag, k + 1, b["final"], b["det_err"], b["match_err"],
                                         b["reverse_drift"], b["ctrl_resid"], b["corr"], b["real_turn"],
                                         b["det_lat_mm"], t5.get("tip_lat_mm", float("nan")),
                                         t5.get("dc_lat_mm", float("nan")),
                                         b["worst_tip"]["tip_mm"] if b["worst_tip"] else float("nan"),
                                         b["worst_tip"]["t"] if b["worst_tip"] else float("nan"),
                                         b["retries"], verdict(b)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
