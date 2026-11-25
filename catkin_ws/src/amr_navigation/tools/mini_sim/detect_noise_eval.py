#!/usr/bin/env python3
"""
Offline noise evaluation of the mini pallet detectors (no ROS, no Unity).

Scans are synthesised by ray casting the Mini_Dorm scene at the scan plane (0.0775 m), from the scene builder
constants (make_placeholder_map.py: walls, rack posts, tier-1 load boxes, station, static box; tier-2 pallets,
shelves and all pallet runners are off the scan plane). The C1 is modelled like the Unity publisher: 500 rays over
360 deg, angle_min -pi, range 0.05-12 m, Gaussian range noise sigma (clamped), from laser_link = drive_center +
0.143 m forward.

For every package of config/locations_mini_dorm.yaml the robot stands where milestone2_mission measures it: the
rack stage (dock stop + rack_standoff along the dock heading), facing the pallet, plus a robot pose offset
(lateral / yaw). The pose handed to the detector ("expected", from AMCL in the mission) has a random error of
up to --exp-err m / --exp-yaw deg. Each trial takes the mission's N scans, runs the detector on each and combines
them with pallet_detect.aggregate_detections (the mission's rule), so the result is the mission's outcome.

Reported per detector configuration and sigma: detection rate (mission-style), and p95 of the errors of the
detected pallet pose against the truth: lateral, depth, yaw, and "fork": the worst lateral offset of the dock
line from the true pocket axis over the fork engagement (pallet front +0.0875 m to the tips -0.078 m).

  uv run --with pyyaml python detect_noise_eval.py [--trials 40] [--sigmas 0,0.005,0.01,0.02] [--tune] [--csv f]
"""
import argparse
import csv
import importlib.util
import math
import os
import random
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
import make_placeholder_map as scene  # noqa: E402


def _load_pallet_detect():
    """Import pallet_detect.py by path (the amr_navigation package __init__ pulls in rospy)."""
    spec = importlib.util.spec_from_file_location("pallet_detect", os.path.join(PKG, "src", "amr_navigation",
                                                                                 "pallet_detect.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


pd = _load_pallet_detect()

LASER_X = 0.143                     # drive_center -> laser_link (xstack_mini.urdf)
RAYS, RANGE_MIN, RANGE_MAX = 500, 0.05, 12.0
POCKET_FRONT, TIP_BEHIND = 0.0875, 0.078   # fork engagement around the pallet centre (pallet_dock_offset 0.19)


def scene_boxes_map():
    """Axis-aligned boxes (x0, x1, y0, y1) in the ROS map frame at the scan plane."""
    boxes = list(scene.obstacles())
    t, W, L = scene.WALL_T, scene.ARENA_W, scene.ARENA_L
    boxes += [(-t, W + t, -t, 0.0), (-t, W + t, L, L + t), (-t, 0.0, -t, L + t), (W, W + t, -t, L + t)]
    out = []
    for ax0, ax1, ay0, ay1 in boxes:
        xa, ya = scene.arena_to_map(ax0, ay0)
        xb, yb = scene.arena_to_map(ax1, ay1)
        out.append((min(xa, xb), max(xa, xb), min(ya, yb), max(ya, yb)))
    return out


def ray_box(ox, oy, dx, dy, b):
    """Distance along the ray to box b (slab method), or None."""
    tmin, tmax = -1e9, 1e9
    for o, d, lo, hi in ((ox, dx, b[0], b[1]), (oy, dy, b[2], b[3])):
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return None
            continue
        t1, t2 = (lo - o) / d, (hi - o) / d
        if t1 > t2:
            t1, t2 = t2, t1
        tmin, tmax = max(tmin, t1), min(tmax, t2)
        if tmin > tmax:
            return None
    if tmax < 0:
        return None
    return tmin if tmin > 0 else None


def cast(x, y, yaw, boxes, fov=math.radians(120)):
    """Noise-free ranges (inf = no hit / outside fov) of the C1 at robot pose (x, y, yaw)."""
    lx, ly = x + LASER_X * math.cos(yaw), y + LASER_X * math.sin(yaw)
    near = [b for b in boxes if min(abs(b[0] - lx), abs(b[1] - lx)) < 2.5 or min(abs(b[2] - ly), abs(b[3] - ly)) < 2.5]
    inc = 2 * math.pi / RAYS
    ranges = []
    for i in range(RAYS):
        a = -math.pi + i * inc
        if abs(a) > fov / 2:          # the detectors only look ahead; skip the rest for speed
            ranges.append(float("inf"))
            continue
        dx, dy = math.cos(yaw + a), math.sin(yaw + a)
        hits = [t for t in (ray_box(lx, ly, dx, dy, b) for b in near) if t is not None]
        ranges.append(min(hits) if hits else float("inf"))
    return (lx, ly), ranges


def noisy(ranges, sigma, rng):
    if sigma <= 0:
        return list(ranges)
    return [r if not math.isfinite(r) else min(max(r + rng.gauss(0.0, sigma), RANGE_MIN), RANGE_MAX)
            for r in ranges]


def stage_pose(pkg, mission, lat_m=0.0, yaw_deg=0.0, station=False):
    """Detection pose (facing the pallet / station at its stage) with a robot lateral / yaw offset."""
    a = math.radians(float(pkg["yaw"]))
    if station:
        d = float(mission["station_dock_offset"]) + float(mission["standoff"])
    else:
        d = float(mission["pallet_dock_offset"]) + float(mission["rack_standoff"])
    x = float(pkg["x"]) + d * math.cos(a) - lat_m * math.sin(a)
    y = float(pkg["y"]) + d * math.sin(a) + lat_m * math.cos(a)
    return x, y, a + math.pi + math.radians(yaw_deg)


def errors(det, truth):
    """(lateral, depth, yaw deg, fork) errors of a detected pose against the truth (x, y, yaw_deg)."""
    a = math.radians(truth[2])
    ux, uy, vx, vy = math.cos(a), math.sin(a), -math.sin(a), math.cos(a)
    dx, dy = det[0] - truth[0], det[1] - truth[1]
    lat, depth = dx * vx + dy * vy, dx * ux + dy * uy
    dyaw = (det[2] - truth[2] + 180.0) % 360.0 - 180.0
    s = math.sin(math.radians(dyaw))
    fork = max(abs(lat + POCKET_FRONT * s), abs(lat - TIP_BEHIND * s))
    return lat, depth, dyaw, fork


def make_detector(mode, mission, params):
    """detect(points, x, y, yaw) for 'rack_legs' / 'load_face' / 'station', mission_mini values overridden by params."""
    if mode == "station":
        kw = dict(mission.get("station_detect", {}))
        kw.update(params)
        return lambda pts, x, y, yaw: pd.detect_station(pts, x, y, yaw, **kw)
    if mode == "rack_legs":
        kw = dict(mission.get("rack_legs", {}))
        kw.update(params)
        return lambda pts, x, y, yaw: pd.detect_rack_legs(pts, x, y, yaw, **kw)
    kw = dict(mission.get("load_face", {}))
    kw.update(params)
    return lambda pts, x, y, yaw: pd.detect_load_face(pts, x, y, yaw, width=float(mission["load_width"]),
                                                      face_offset=float(mission["load_face_offset"]), **kw)


def p95(v):
    v = sorted(abs(x) for x in v)
    return v[min(len(v) - 1, int(math.ceil(0.95 * len(v))) - 1)] if v else float("nan")


def evaluate(cases, mission, mode, det_params, agree, sigma, trials, exp_err, exp_yaw, seed=1):
    """Mission-style outcome over cases x trials. Returns dict(rate, single, lat, depth, yaw, fork, n)."""
    rng = random.Random(seed)
    detect = make_detector(mode, mission, det_params)
    agree = dict(pd.AGREE_PARAMS, **agree)
    ok, single_ok, single_n, errs = 0, 0, 0, []
    for case in cases:
        truth, (lx, ly), yaw, ranges = case["truth"], case["laser"], case["yaw"], case["ranges"]
        for _ in range(trials):
            # AMCL error of the expected pose (same for all scans of one detection, as in the mission)
            a = math.radians(truth[2])
            el, ed = rng.uniform(-exp_err, exp_err), rng.uniform(-exp_err, exp_err)
            exp = (truth[0] + ed * math.cos(a) - el * math.sin(a), truth[1] + ed * math.sin(a) + el * math.cos(a),
                   truth[2] + rng.uniform(-exp_yaw, exp_yaw))
            found = []
            for _ in range(int(agree["scans"])):
                pts = pd.scan_to_points(noisy(ranges, sigma, rng), -math.pi, 2 * math.pi / RAYS, RANGE_MIN, RANGE_MAX,
                                        lx, ly, yaw)
                pose, _ = detect(pts, exp[0], exp[1], exp[2])
                single_n += 1
                if pose is not None:
                    single_ok += 1
                    found.append(pose)
            pose, _ = pd.aggregate_detections(found, int(agree["min_found"]), agree["max_spread"],
                                              agree["max_spread_yaw"])
            if pose is not None:
                ok += 1
                errs.append(errors(pose, truth))
    n = len(cases) * trials
    return dict(rate=ok / float(n), single=single_ok / float(max(single_n, 1)), n=n,
                lat=p95([e[0] for e in errs]), depth=p95([e[1] for e in errs]),
                yaw=p95([e[2] for e in errs]), fork=p95([e[3] for e in errs]))


def build_cases(mission, locations, lats_mm, yaws_deg, mode):
    """Cases for every package (or every station for mode 'station') x robot offsets. locations: the whole yaml."""
    boxes = scene_boxes_map()
    cases = []
    table = locations["stations"] if mode == "station" else locations["packages"]
    for name, pkg in sorted(table.items()):
        tier1 = float(pkg["height"]) <= float(mission["floor_max_height"])
        if mode == "load_face" and not tier1:
            continue          # tier-2 loads are above the scan plane: only the rack legs can be seen
        for lat in lats_mm:
            for yw in yaws_deg:
                x, y, yaw = stage_pose(pkg, mission, lat / 1000.0, yw, station=(mode == "station"))
                laser, ranges = cast(x, y, yaw, boxes)
                cases.append(dict(name=name, truth=(float(pkg["x"]), float(pkg["y"]), float(pkg["yaw"])),
                                  laser=laser, yaw=yaw, ranges=ranges))
    return cases


# Candidate settings tried by --tune (mini values are the mission_mini.yaml ones unless overridden here)
TUNE_DET = {
    "rack_legs": [dict(), dict(front_band=0.02), dict(front_band=0.03), dict(front_band=0.03, min_points=3),
                  dict(front_band=0.04, min_points=3), dict(front_band=0.04, width_tol=0.04, min_points=3)],
    "load_face": [dict(), dict(outlier=0.03), dict(outlier=0.04, max_rms=0.03), dict(outlier=0.05, max_rms=0.04),
                  dict(outlier=0.05, max_rms=0.04, width_tol=0.06)],
    "station": [dict(), dict(outlier=0.04, max_rms=0.03)],
}
TUNE_AGREE = [dict(), dict(max_spread=0.01, max_spread_yaw=3.0), dict(scans=10, min_found=6, max_spread=0.015,
              max_spread_yaw=4.0), dict(scans=10, min_found=6, max_spread=0.02, max_spread_yaw=6.0),
              dict(scans=15, min_found=8, max_spread=0.025, max_spread_yaw=8.0),
              dict(scans=30, min_found=12, max_spread=0.035, max_spread_yaw=9.0)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials", type=int, default=30)
    ap.add_argument("--sigmas", default="0,0.005,0.01,0.02")
    ap.add_argument("--lats", default="0,-20,20", help="robot lateral offsets at the stage (mm)")
    ap.add_argument("--yaws", default="0,-3,3", help="robot yaw offsets at the stage (deg)")
    ap.add_argument("--exp-err", type=float, default=0.02, help="AMCL error of the expected pose, +- m")
    ap.add_argument("--exp-yaw", type=float, default=1.0, help="AMCL yaw error of the expected pose, +- deg")
    ap.add_argument("--modes", default="rack_legs,load_face,station")
    ap.add_argument("--tune", action="store_true", help="also try the TUNE_DET x TUNE_AGREE candidates")
    ap.add_argument("--csv", default=os.path.join(HERE, "results", "detect_noise_eval.csv"))
    args = ap.parse_args()

    with open(os.path.join(PKG, "config", "mission_mini.yaml")) as f:
        mission = yaml.safe_load(f)
    with open(os.path.join(PKG, "config", "locations_mini_dorm.yaml")) as f:
        locations = yaml.safe_load(f)
    sigmas = [float(s) for s in args.sigmas.split(",")]
    lats = [float(v) for v in args.lats.split(",")]
    yaws = [float(v) for v in args.yaws.split(",")]
    mini_agree = dict(mission.get("detect_agree", {}))

    rows = []
    for mode in args.modes.split(","):
        cases = build_cases(mission, locations, lats, yaws, mode)
        dets = TUNE_DET[mode] if args.tune else [dict()]
        agrees = TUNE_AGREE if args.tune else [mini_agree]
        for dp in dets:
            for ag in agrees:
                for s in sigmas:
                    r = evaluate(cases, mission, mode, dp, ag, s, args.trials, args.exp_err, args.exp_yaw)
                    row = dict(mode=mode, det=str(dp).replace(",", ";"), agree=str(ag).replace(",", ";"), sigma=s,
                               cases=len(cases), trials=r["n"], rate=round(r["rate"], 3),
                               single_scan_rate=round(r["single"], 3), p95_lat_mm=round(r["lat"] * 1000, 2),
                               p95_depth_mm=round(r["depth"] * 1000, 2), p95_yaw_deg=round(r["yaw"], 2),
                               p95_fork_mm=round(r["fork"] * 1000, 2))
                    rows.append(row)
                    print("%-9s det=%-48s agree=%-74s sigma=%.3f rate=%5.1f%% single=%5.1f%% p95 lat %5.2f mm "
                          "depth %5.2f mm yaw %4.2f deg fork %5.2f mm" % (
                              mode, row["det"], row["agree"], s, 100 * r["rate"], 100 * r["single"],
                              row["p95_lat_mm"], row["p95_depth_mm"], row["p95_yaw_deg"], row["p95_fork_mm"]),
                          flush=True)
    if args.csv:
        os.makedirs(os.path.dirname(args.csv), exist_ok=True)
        with open(args.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main())
