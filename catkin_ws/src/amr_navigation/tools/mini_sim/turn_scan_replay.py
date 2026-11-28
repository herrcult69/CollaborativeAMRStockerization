#!/usr/bin/env python3
"""
Task mini-speed-turncheck (C1/C2): how many averaged scans and how much settle the mission's turn match needs.

capture: at the robot's spot, do the mission's half turns (MoveToPointController, mission_mini.yaml speeds) and
  after each one record every raw /scan_filtered for --window sim seconds (stamp, ranges, laser pose in odom by
  TF) plus the odom - ground-truth yaw error of that half. One JSON line per half to --out.
  Needs: player (-wheelOdom 1, -startPose at a mission turn spot) + mini_bringup sim:=true only.
    python3 turn_scan_replay.py capture --out results/turncheck/rack.jsonl -90 -90 90 90 -90 -90 90 90
replay: for each (settle, scans) pair rebuild the mission's point sets (first `scans` scans stamped >= the stop
  + settle; the step before a half uses the same choice, the very first one the last `scans` of its window) and
  run scan_match.turn_correction. icp = correction (deg), resid = err + icp (dock-line error left), diff = icp -
  icp of the reference pair (first --pairs entry).
    python3 turn_scan_replay.py replay results/turncheck/*.jsonl --pairs 0.5:20 0.5:10 0.5:5 0.2:10 0.2:5
"""
import argparse
import json
import math
import sys
import threading

from amr_navigation.pallet_detect import scan_to_points
from amr_navigation.scan_match import TURN_MATCH_PARAMS, average_ranges, turn_correction


def _ranges(r):
    return [float("nan") if v is None else v for v in r]


def capture(args):
    import rospy
    import tf2_ros
    from sensor_msgs.msg import LaserScan

    from amr_navigation.move_to_point import MoveToPointController
    from mini_sim_common import load_yaml, quat_yaw
    from odom_cal_check import Integrator

    rospy.init_node("mini_turn_scan_capture", anonymous=True)
    base = load_yaml("mission_mini.yaml")
    for k in ("max_angular", "min_angular", "angular_accel"):
        rospy.set_param("~" + k, float(base[k]))
    nav = MoveToPointController(max_linear=0.15)
    odom, gt = Integrator("/odom"), Integrator("/ground_truth/odom")
    tf_buf = tf2_ros.Buffer()
    tf_lis = tf2_ros.TransformListener(tf_buf)  # noqa: F841
    lock, buf = threading.Lock(), []

    def on_scan(m):
        with lock:
            buf.append(m)
    rospy.Subscriber("/scan_filtered", LaserScan, on_scan, queue_size=50)

    def window(sec):
        """Raw scans for `sec` sim seconds from now: list of dict(t, ranges, pose) + the laser geometry."""
        with lock:
            del buf[:]
        rospy.sleep(sec)
        with lock:
            msgs = list(buf)
        out = []
        for m in msgs:
            try:
                t = tf_buf.lookup_transform("odom", m.header.frame_id, m.header.stamp, rospy.Duration(0.5))
            except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
                continue
            out.append(dict(t=m.header.stamp.to_sec(), pose=[t.transform.translation.x, t.transform.translation.y,
                                                              quat_yaw(t.transform.rotation)],
                            ranges=[v if math.isfinite(v) else None for v in m.ranges]))
        geo = msgs[-1] if msgs else None
        return out, (geo.angle_min, geo.angle_increment, geo.range_min, geo.range_max) if geo else None

    while (nav.sample is None or odom.snap()[4] < 5 or gt.snap()[4] < 5) and not rospy.is_shutdown():
        rospy.sleep(0.1)
    nav.stop()
    rospy.sleep(2.0)
    scans, geo = window(args.window)
    t_prev = rospy.get_time()
    o0, g0 = odom.snap()[0], gt.snap()[0]
    with open(args.out, "a") as f:
        f.write(json.dumps(dict(kind="start", t_stop=t_prev - args.window, scans=scans, geo=geo)) + "\n")
        for k, turn in enumerate(args.turns):
            x, y, yaw = nav.sample[:3]
            ok = nav.navigate_to(x, y, goal_yaw=math.degrees(yaw) + turn, pos_tolerance=0.08, label="half %+.0f" % turn)
            t_stop = rospy.get_time()
            scans, geo = window(args.window)
            o1, g1 = odom.snap()[0], gt.snap()[0]
            err = math.degrees((o1 - o0) - (g1 - g0))
            o0, g0 = o1, g1
            f.write(json.dumps(dict(kind="half", k=k, turn=turn, ok=ok, t_stop=t_stop, err=err,
                                    pivot=list(nav.sample[:2]), scans=scans, geo=geo)) + "\n")
            f.flush()
            rospy.loginfo("half %d %+.0f: ok %s, odom-gt %+.3f deg, %d scans", k, turn, ok, err, len(scans))
    return 0


def points(rec, settle, n, last=False):
    """Mission-style averaged point set from rec's scans (settle s after the stop, n scans)."""
    sc = rec["scans"][-n:] if last else [s for s in rec["scans"] if s["t"] >= rec["t_stop"] + settle][:n]
    if len(sc) < n:
        return None
    a_min, inc, r_min, r_max = rec["geo"]
    x, y, yaw = sc[-1]["pose"]
    return scan_to_points(average_ranges([_ranges(s["ranges"]) for s in sc]), a_min, inc, r_min, r_max, x, y, yaw)


def replay(args):
    pairs = [(float(p.split(":")[0]), int(p.split(":")[1])) for p in args.pairs]
    ref = pairs[0]
    stats = {p: [] for p in pairs}
    for path in args.files:
        recs = [json.loads(l) for l in open(path)]
        for p in pairs:
            prev = None
            for r in recs:
                if r["kind"] == "start":
                    prev = points(r, p[0], p[1], last=True)
                    continue
                cur = points(r, p[0], p[1])
                icp = None
                if prev is not None and cur is not None:
                    corr, n, rms, why = turn_correction(prev, cur, r["pivot"], **dict(TURN_MATCH_PARAMS, scans=p[1]))
                    icp = math.degrees(corr[2]) if corr is not None else None
                stats[p].append(dict(file=path, k=r["k"], err=r["err"], icp=icp))
                prev = cur
    print("settle scans  n  matched  mean|err|  mean|resid|  max|resid|  mean|diff|  max|diff|  (deg; diff vs %.1f:%d)"
          % ref)
    for p in pairs:
        rows = stats[p]
        m = [(r["err"], r["icp"], ref_r["icp"]) for r, ref_r in zip(rows, stats[ref]) if r["icp"] is not None]
        res = [abs(e + i) for e, i, _ in m]
        dif = [abs(i - j) for _, i, j in m if j is not None]
        print("%5.2f %5d %3d %7d %10.3f %12.3f %11.3f %11.3f %10.3f" % (
            p[0], p[1], len(rows), len(m), sum(abs(r["err"]) for r in rows) / max(1, len(rows)),
            sum(res) / max(1, len(res)), max(res or [0]), sum(dif) / max(1, len(dif)), max(dif or [0])))
    if args.verbose:
        for i, r in enumerate(stats[ref]):
            print("%s k%d err %+.3f  " % (r["file"].split("/")[-1], r["k"], r["err"]) + "  ".join(
                "%.1f:%d %s" % (p[0], p[1], "%+.3f" % stats[p][i]["icp"] if stats[p][i]["icp"] is not None else "  -  ")
                for p in pairs))
    return 0


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture")
    c.add_argument("turns", nargs="+", type=float, help="half turns in deg (relative)")
    c.add_argument("--out", required=True)
    c.add_argument("--window", type=float, default=3.0, help="sim seconds of raw scans after each stop")
    r = sub.add_parser("replay")
    r.add_argument("files", nargs="+")
    r.add_argument("--pairs", nargs="+", default=["0.5:20", "0.5:10", "0.5:5", "0.2:10", "0.2:5"],
                   help="settle:scans, the first is the reference")
    r.add_argument("-v", "--verbose", action="store_true")
    if len(sys.argv) > 1 and sys.argv[1] == "capture":
        import rospy
        args = ap.parse_args(rospy.myargv()[1:])
        return capture(args)
    args = ap.parse_args()
    return replay(args)


if __name__ == "__main__":
    sys.exit(main())
