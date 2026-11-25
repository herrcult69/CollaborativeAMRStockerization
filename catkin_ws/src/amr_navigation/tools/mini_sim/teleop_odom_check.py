#!/usr/bin/env python3
"""
Plan s7 test 2: drive 1.0 m straight, then turn 360 deg in place via /cmd_vel, and compare /odom with
/ground_truth/odom after each leg. Distances / angles are closed on /odom, as on the real robot.

Needs: player + mini_bringup sim:=true only (no move_base / velocity_gate publishing /cmd_vel).
Start in open space with >= 1.3 m free ahead, e.g. player -startPose 0.3,0.0,0 (map frame).
Both odometries share the spawn origin (map frame), so they are compared directly. With -wheelOdom 0 the
odom is ground truth and the errors are ~0 (sanity); with -wheelOdom 1 they show the wheel-odom drift.

  python3 teleop_odom_check.py [--dist 1.0] [--speed 0.10] [--turn-speed 0.5] [--tag wheel1]
Prints RESULT lines, appends results/teleop_odom.csv. Exit code 0 = both legs finished (errors are reported,
not judged: the plan has no limit for them yet).
"""
import argparse
import math
import sys
import time

import rospy
from geometry_msgs.msg import Twist

from mini_sim_common import PoseTracker, append_csv, norm_angle, pose_error, result_line, stop_robot


def drive(pub, odom, v, w, done, timeout):
    """Publish (v, w) at 20 Hz until done(odom_pose) or timeout (s, sim time). Returns True if done."""
    rate = rospy.Rate(20)
    t_end = rospy.get_time() + timeout
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = v, w
    while not rospy.is_shutdown() and rospy.get_time() < t_end:
        p = odom.get()
        if p is not None and done(p):
            stop_robot(pub)
            return True
        pub.publish(cmd)
        rate.sleep()
    stop_robot(pub)
    return False


def compare(leg, odom, gt, args, extra):
    rospy.sleep(args.settle)
    o, g = odom.get(), gt.get()
    pos_err, yaw_err = pose_error(o, g)
    row = dict(tag=args.tag, leg=leg, odom_x=o[0], odom_y=o[1], odom_yaw_deg=math.degrees(o[2]),
               gt_x=g[0], gt_y=g[1], gt_yaw_deg=math.degrees(g[2]),
               pos_err_m=pos_err, yaw_err_deg=math.degrees(yaw_err), **extra)
    append_csv("teleop_odom.csv", row)
    result_line("teleop_" + leg, tag=args.tag, pos_err_m=pos_err, yaw_err_deg=math.degrees(yaw_err),
                **{k: v for k, v in extra.items()})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dist", type=float, default=1.0)
    ap.add_argument("--speed", type=float, default=0.10)
    ap.add_argument("--turn-speed", type=float, default=0.5)
    ap.add_argument("--settle", type=float, default=1.0, help="sim seconds to wait after stopping")
    ap.add_argument("--tag", default="", help="label for the CSV (e.g. wheel1)")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("mini_teleop_odom_check", anonymous=True)
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    odom, gt = PoseTracker("/odom"), PoseTracker("/ground_truth/odom")
    if odom.wait(30.0) is None or gt.wait(30.0) is None:
        result_line("teleop", tag=args.tag, ok=False, why="no_/odom_or_/ground_truth/odom")
        return 1
    stop_robot(pub)
    rospy.sleep(args.settle)

    # Leg 1: straight
    o0, g0 = odom.get(), gt.get()
    ok1 = drive(pub, odom, args.speed, 0.0, lambda p: math.hypot(p[0] - o0[0], p[1] - o0[1]) >= args.dist,
                timeout=3.0 * args.dist / args.speed + 10.0)
    g1 = gt.get()
    compare("straight", odom, gt, args, dict(done=ok1, gt_travel_m=math.hypot(g1[0] - g0[0], g1[1] - g0[1])))

    # Leg 2: 360 deg in place, yaw unwrapped from /odom
    state = {"last": odom.get()[2], "acc": 0.0}

    def turned(p):
        state["acc"] += norm_angle(p[2] - state["last"])
        state["last"] = p[2]
        return abs(state["acc"]) >= 2.0 * math.pi

    g1 = gt.get()
    ok2 = drive(pub, odom, 0.0, args.turn_speed, turned, timeout=3.0 * 2 * math.pi / args.turn_speed + 10.0)
    g2 = gt.get()
    compare("spin360", odom, gt, args, dict(done=ok2, gt_drift_m=math.hypot(g2[0] - g1[0], g2[1] - g1[1])))
    return 0 if ok1 and ok2 else 1


if __name__ == "__main__":
    sys.exit(main())
