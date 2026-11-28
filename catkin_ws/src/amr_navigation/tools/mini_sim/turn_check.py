#!/usr/bin/env python3
"""
ROS brief #7: odom vs ground-truth yaw change over the mission's in-place turn (MoveToPointController).

Each leg runs MoveToPointController.navigate_to(x, y, yaw + <deg>) where the robot stands, exactly like the
mission's "Rack Staging (turn)" (pos_tolerance 0.08, default yaw tolerance), then settles and compares the yaw
change integrated from /odom with /ground_truth/odom (both unwrapped every message). err = odom - gt (deg);
the dock line is held in odom, so |err| is the dock-line yaw error the turn adds (target < 0.4 deg).

Controller params: --max-angular / --min-angular / --angular-accel (rad/s, rad/s, rad/s^2; accel 0 = step
command), set as this node's private params before the controller is built (mission_mini.yaml values by
default when --mini). Appends results/turn_check.csv.

--amcl: also read AMCL's odom<-map yaw before / after each turn (warehouse_localization running) and report
amcl_d = its change (deg) and resid = err - amcl_d: the dock-line error left if the mission re-takes map->odom
after the turn (ROS #6 option b).

--icp: also average TURN_MATCH_PARAMS scans of /scan_filtered before / after each turn and run the mission's
scan-match turn correction (amr_navigation.scan_match.turn_correction): icp_d = its yaw (deg, maps post-turn odom
onto pre-turn odom, ideally -err) and icp_resid = err + icp_d, the dock-line error left after the correction.

Needs: player (-wheelOdom 1) + mini_bringup sim:=true only (nothing else on /cmd_vel), robot in open space.
  python3 turn_check.py --mini --tag ramp 180 -180 180 -180
  python3 turn_check.py --max-angular 0.5 --min-angular 0.42 --angular-accel 0 --tag old 180 -180
"""
import argparse
import math
import sys
import time

import rospy
import tf2_ros
from sensor_msgs.msg import LaserScan

from amr_navigation.move_to_point import MoveToPointController
from amr_navigation.pallet_detect import scan_to_points
from amr_navigation.scan_match import TURN_MATCH_PARAMS, average_ranges, turn_correction
from mini_sim_common import append_csv, load_yaml, result_line
from odom_cal_check import Integrator


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("turns", nargs="+", type=float, help="relative turns in deg (sign = direction)")
    ap.add_argument("--mini", action="store_true", help="take the defaults from config/mission_mini.yaml")
    ap.add_argument("--max-angular", type=float)
    ap.add_argument("--min-angular", type=float)
    ap.add_argument("--angular-accel", type=float)
    ap.add_argument("--settle", type=float, default=1.5, help="sim seconds to wait before/after each turn")
    ap.add_argument("--yaw-tol", type=float, help="turn yaw tolerance (deg), as the mission's ~turn_yaw_tol; default MoveToPoint's 4")
    ap.add_argument("--amcl", action="store_true", help="also report the AMCL map->odom yaw change")
    ap.add_argument("--amcl-settle", type=float, default=2.0, help="extra sim seconds before the AMCL read")
    ap.add_argument("--icp", action="store_true", help="also run the scan-match turn correction")
    ap.add_argument("--icp-min-pairs", type=int, default=int(TURN_MATCH_PARAMS["min_pairs"]))
    ap.add_argument("--dump", default="", help="append the before/after point sets (+ gt/odom turn) as JSON lines")
    ap.add_argument("--tag", default="")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("mini_turn_check", anonymous=True)
    base = load_yaml("mission_mini.yaml") if args.mini else {}
    params = {"max_angular": args.max_angular if args.max_angular is not None else base.get("max_angular", 0.65),
              "min_angular": args.min_angular if args.min_angular is not None else base.get("min_angular", 0.42),
              "angular_accel": (args.angular_accel if args.angular_accel is not None
                                else base.get("angular_accel", 0.0))}
    for k, v in params.items():
        rospy.set_param("~" + k, float(v))
    nav = MoveToPointController(max_linear=0.15)
    odom, gt = Integrator("/odom"), Integrator("/ground_truth/odom")
    tf_buf = tf2_ros.Buffer()
    tf_lis = tf2_ros.TransformListener(tf_buf)  # noqa: F841

    def scan_odom_points():
        """Per-beam average of TURN_MATCH_PARAMS scans of /scan_filtered, as odom points (robot standing)."""
        scans = [rospy.wait_for_message("/scan_filtered", LaserScan, timeout=3.0)
                 for _ in range(int(TURN_MATCH_PARAMS["scans"]))]
        last = scans[-1]
        t = tf_buf.lookup_transform("odom", last.header.frame_id, rospy.Time(0), rospy.Duration(1.0))
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return scan_to_points(average_ranges([s.ranges for s in scans]), last.angle_min, last.angle_increment,
                              last.range_min, last.range_max, t.transform.translation.x, t.transform.translation.y,
                              yaw)

    def amcl_yaw():
        rospy.sleep(args.amcl_settle)
        t = tf_buf.lookup_transform("odom", "map", rospy.Time(0), rospy.Duration(3.0))
        q = t.transform.rotation
        return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
    t_end = time.monotonic() + 30.0
    while (odom.snap()[4] < 5 or gt.snap()[4] < 5 or nav.sample is None) and time.monotonic() < t_end:
        time.sleep(0.1)
    if nav.sample is None or gt.snap()[4] < 5:
        result_line("turn_check", tag=args.tag, ok=False, why="no_/odom_or_/ground_truth/odom")
        return 1
    nav.stop()
    rospy.sleep(args.settle)
    ok_all = True
    for turn in args.turns:
        a0 = amcl_yaw() if args.amcl else None
        p0 = scan_odom_points() if args.icp else None
        x, y, yaw = nav.sample[:3]
        o0, g0 = odom.snap(), gt.snap()
        t0 = rospy.get_time()
        ok = nav.navigate_to(x, y, goal_yaw=math.degrees(yaw) + turn, pos_tolerance=0.08,
                             label="turn %+.0f" % turn, yaw_tolerance=args.yaw_tol)
        dur = rospy.get_time() - t0
        rospy.sleep(args.settle)
        o1, g1 = odom.snap(), gt.snap()
        d_o, d_g = math.degrees(o1[0] - o0[0]), math.degrees(g1[0] - g0[0])
        row = dict(tag=args.tag, turn=turn, done=ok, odom=d_o, gt=d_g, err=d_o - d_g,
                   drift=math.hypot(g1[2] - g0[2], g1[3] - g0[3]), time=dur, **params)
        if args.amcl:
            a1 = amcl_yaw()
            a_d = math.degrees(math.atan2(math.sin(math.radians(a1 - a0)), math.cos(math.radians(a1 - a0))))
            row.update(amcl_d=a_d, resid=d_o - d_g - a_d)
        if args.icp:
            p1 = scan_odom_points()
            corr, n, rms, why = turn_correction(p0, p1, nav.sample[:2],
                                                **dict(TURN_MATCH_PARAMS, min_pairs=args.icp_min_pairs))
            if args.dump:
                import json
                with open(args.dump, "a") as f:
                    f.write(json.dumps(dict(before=p0, after=p1, pivot=list(nav.sample[:2]), err=d_o - d_g)) + chr(10))
            if corr is None:
                row.update(icp_d="", icp_resid="", icp_n=n, icp_rms=rms if rms is not None else "", icp_why=why.replace(" ", "_"))
            else:
                row.update(icp_d=math.degrees(corr[2]), icp_resid=d_o - d_g + math.degrees(corr[2]), icp_n=n,
                           icp_rms=rms, icp_why="")
        append_csv("turn_check.csv", row)
        result_line("turn_check", **row)
        ok_all = ok_all and ok
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
