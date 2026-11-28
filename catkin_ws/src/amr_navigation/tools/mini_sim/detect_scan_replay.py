#!/usr/bin/env python3
"""
Task dock-backonly R6: does detection need 40 scans, or do 20 give the same line?

capture: robot standing at a staging spot facing the rack / station (player -startPose there, mini_bringup only);
  record N raw /scan (the mission's detection topic) with the laser pose in odom (TF) to a JSON-lines file.
    python3 detect_scan_replay.py capture --out results/backonly/det_rack_t1.jsonl --n 600
replay: per scan run the mission's mini detector (config/mission_mini.yaml), then for every block of --ref scans
  (non-overlapping) compare aggregate_detections of the whole block with that of its first --test scans.
  Reports lateral / depth (mm, along the expected dock axis) and yaw (deg) differences: mean, p95, max.
    python3 detect_scan_replay.py replay results/backonly/det_rack_t1.jsonl --object package_2 [--ref 40 --test 20]
"""
import argparse
import json
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
CFG = HERE.parent.parent / "config"


def capture(args):
    import rospy
    import tf2_ros
    from sensor_msgs.msg import LaserScan
    from mini_sim_common import quat_yaw
    rospy.init_node("detect_scan_capture", anonymous=True)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf)
    rospy.sleep(2.0)
    n = 0
    with open(args.out, "w") as f:
        while n < args.n and not rospy.is_shutdown():
            m = rospy.wait_for_message("/scan", LaserScan, timeout=3.0)
            try:
                t = buf.lookup_transform("odom", m.header.frame_id, rospy.Time(0), rospy.Duration(0.5))
            except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
                continue
            f.write(json.dumps(dict(t=m.header.stamp.to_sec(), geo=[m.angle_min, m.angle_increment, m.range_min,
                                                                       m.range_max],
                                    pose=[t.transform.translation.x, t.transform.translation.y,
                                          quat_yaw(t.transform.rotation)],
                                    ranges=[r if math.isfinite(r) else None for r in m.ranges])) + "\n")
            n += 1
    print("captured %d scans -> %s" % (n, args.out))
    return 0


def stats(v):
    a = sorted(abs(x) for x in v)
    if not a:
        return "n 0"
    return "mean %.2f p95 %.2f max %.2f" % (sum(a) / len(a), a[min(len(a) - 1, int(0.95 * len(a)))], a[-1])


def replay(args):
    from amr_navigation.pallet_detect import (AGREE_PARAMS, RACK_LEG_PARAMS, STATION_PARAMS, aggregate_detections,
                                              detect_rack_legs, detect_station, detector_kwargs, scan_to_points)
    mini = yaml.safe_load((CFG / "mission_mini.yaml").read_text())
    locs = yaml.safe_load((CFG / "locations_mini_arena.yaml").read_text())
    get = lambda name, default: (mini.get(name.split("/")[0], {}) or {}).get(name.split("/")[1], default)
    agree = detector_kwargs(get, "detect_agree/", AGREE_PARAMS)
    station = args.object.startswith("station")
    if station:
        e = locs["stations"][args.object]
        kw = detector_kwargs(get, "station_detect/", STATION_PARAMS)
        det = lambda pts, x, y, yaw: detect_station(pts, x, y, yaw, **kw)
    else:
        e = locs["packages"][args.object]
        kw = detector_kwargs(get, "rack_legs/", RACK_LEG_PARAMS)
        det = lambda pts, x, y, yaw: detect_rack_legs(pts, x, y, yaw, **kw)
    ex, ey, eyaw = float(e["x"]), float(e["y"]), float(e["yaw"])
    ux, uy = math.cos(math.radians(eyaw)), math.sin(math.radians(eyaw))
    per = []
    for line in open(args.file):
        r = json.loads(line)
        rng = [float("nan") if v is None else v for v in r["ranges"]]
        pts = scan_to_points(rng, *r["geo"], *r["pose"])
        pose, why = det(pts, ex, ey, eyaw)
        per.append(pose)
    found = sum(1 for p in per if p is not None)
    print("%s: %d scans, %d detected" % (args.file, len(per), found))
    min_ref = int(agree["min_found"])
    min_test = max(1, int(round(min_ref * args.test / float(args.ref))))
    dl, dd, dy, fails = [], [], [], 0
    for k in range(0, len(per) - args.ref + 1, args.ref):
        block = per[k:k + args.ref]
        a, _ = aggregate_detections([p for p in block if p], min_ref, agree["max_spread"], agree["max_spread_yaw"])
        b, why = aggregate_detections([p for p in block[:args.test] if p], min_test, agree["max_spread"],
                                      agree["max_spread_yaw"])
        if a is None or b is None:
            fails += 1
            continue
        dx, dyy = b[0] - a[0], b[1] - a[1]
        dl.append((-dx * uy + dyy * ux) * 1000.0)
        dd.append((dx * ux + dyy * uy) * 1000.0)
        dy.append((b[2] - a[2] + 180.0) % 360.0 - 180.0)
    print("blocks %d (fails %d), %d-scan vs %d-scan (min_found %d / %d):" % (len(dl), fails, args.test, args.ref,
                                                                           min_test, min_ref))
    print("  lateral mm %s | depth mm %s | yaw deg %s" % (stats(dl), stats(dd), stats(dy)))
    print("RESULT test=detect_scan_replay file=%s ref=%d test=%d blocks=%d lat_p95_mm=%.2f lat_max_mm=%.2f "
          "yaw_p95_deg=%.3f yaw_max_deg=%.3f" % (Path(args.file).name, args.ref, args.test, len(dl),
                                                  sorted(map(abs, dl))[int(0.95 * len(dl))] if dl else -1,
                                                  max(map(abs, dl)) if dl else -1,
                                                  sorted(map(abs, dy))[int(0.95 * len(dy))] if dy else -1,
                                                  max(map(abs, dy)) if dy else -1))
    return 0


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture")
    c.add_argument("--out", required=True)
    c.add_argument("--n", type=int, default=600)
    r = sub.add_parser("replay")
    r.add_argument("file")
    r.add_argument("--object", required=True, help="package_N or station_N (locations_mini_arena.yaml)")
    r.add_argument("--ref", type=int, default=40)
    r.add_argument("--test", type=int, default=20)
    if len(sys.argv) > 1 and sys.argv[1] == "capture":
        import rospy
        return capture(ap.parse_args(rospy.myargv()[1:]))
    return replay(ap.parse_args())


if __name__ == "__main__":
    sys.exit(main())
