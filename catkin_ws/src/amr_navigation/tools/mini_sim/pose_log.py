#!/usr/bin/env python3
"""
ROS brief #7: log /ground_truth/odom and /odom side by side (sim time, x, y, yaw deg) at --rate Hz to a CSV, until
killed or --duration sim seconds. Used during missions to split a docking miss into turn (odom) and detection error.
  python3 pose_log.py --out /tmp/m7_pose.csv --duration 400
"""
import argparse
import csv
import math
import sys
import threading

import rospy
from nav_msgs.msg import Odometry

from mini_sim_common import quat_yaw


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--duration", type=float, default=0.0, help="sim seconds, 0 = until killed")
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("mini_pose_log", anonymous=True)
    lock = threading.Lock()
    last = {}

    def cb(name):
        def f(m):
            p = m.pose.pose.position
            with lock:
                last[name] = (p.x, p.y, math.degrees(quat_yaw(m.pose.pose.orientation)))
        return f

    rospy.Subscriber("/ground_truth/odom", Odometry, cb("gt"), queue_size=5)
    rospy.Subscriber("/odom", Odometry, cb("odom"), queue_size=5)
    rate = rospy.Rate(args.rate)
    t0 = None
    with open(args.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "gt_x", "gt_y", "gt_yaw", "odom_x", "odom_y", "odom_yaw"])
        while not rospy.is_shutdown():
            now = rospy.get_time()
            t0 = now if t0 is None else t0
            if args.duration > 0 and now - t0 > args.duration:
                break
            with lock:
                gt, od = last.get("gt"), last.get("odom")
            if gt and od:
                w.writerow(["%.2f" % now] + ["%.4f" % v for v in gt + od])
                f.flush()
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break
    return 0


if __name__ == "__main__":
    sys.exit(main())
