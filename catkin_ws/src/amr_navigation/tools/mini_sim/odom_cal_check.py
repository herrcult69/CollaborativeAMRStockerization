#!/usr/bin/env python3
"""
Unity brief #6: UMBmark-style wheel-odometry calibration check (in place spins + straight runs).

For each requested leg it drives via /cmd_vel and integrates /odom and /ground_truth/odom (yaw unwrapped
in the callbacks, every message), closing the leg on ground truth so every run covers exactly the same motion:
  spin:<deg>@<rad/s>     in-place spin, sign of deg = direction (e.g. spin:360@0.35, spin:-720@0.5)
  step:<deg>@<rad/s>     same, but a step command with a hard stop closed on /odom, like the mission's in-place
                         turn controller (start/stop transients included; the soft-stopped spin: legs isolate the track)
  line:<m>@<m/s>         straight run, sign of m = direction (e.g. line:0.8@0.1, line:-0.8@0.1)
Per leg it prints a RESULT line with odom vs ground-truth turn / travel, the ratio, the error per 360 deg (spins)
or the relative error (lines), and the effective track width / wheel radius that would null it:
  track_eff = track * odom_turn / gt_turn            (spin; dtheta_odom = r * (dphi_r - dphi_l) / track)
  radius_eff = radius * gt_dist / odom_dist          (line)
Appends results/odom_cal.csv (spin: odom/gt deg, err deg per 360, drift m; line: odom/gt m,
err %, drift = yaw drift deg).

Needs: player (-wheelOdom 1) + mini_bringup sim:=true only (no move_base / velocity_gate on /cmd_vel), robot in
open space (spins need ~0.3 m radius, lines the run length ahead/behind), e.g. player -startPose 0.3,0.0,0.

  python3 odom_cal_check.py --track 0.200 --radius 0.0325 --tag before spin:360@0.35 spin:-360@0.35 line:0.8@0.1
"""
import argparse
import math
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from mini_sim_common import append_csv, norm_angle, quat_yaw, result_line, stop_robot


class Integrator:
    """Unwrapped yaw and accumulated path length of an Odometry topic, updated on every message."""

    def __init__(self, topic):
        self.lock = threading.Lock()
        self.last = None
        self.yaw = 0.0      # unwrapped
        self.path = 0.0     # signed along heading
        self.x = self.y = 0.0
        self.count = 0
        rospy.Subscriber(topic, Odometry, self._cb, queue_size=50)

    def _cb(self, m):
        p = m.pose.pose.position
        yaw = quat_yaw(m.pose.pose.orientation)
        with self.lock:
            if self.last is not None:
                lx, ly, lyaw = self.last
                self.yaw += norm_angle(yaw - lyaw)
                dx, dy = p.x - lx, p.y - ly
                self.path += dx * math.cos(lyaw) + dy * math.sin(lyaw)
            self.last = (p.x, p.y, yaw)
            self.x, self.y = p.x, p.y
            self.count += 1

    def snap(self):
        with self.lock:
            return self.yaw, self.path, self.x, self.y, self.count


def drive(pub, v, w, done, timeout):
    rate = rospy.Rate(50)
    t_end = rospy.get_time() + timeout
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = v, w
    while not rospy.is_shutdown() and rospy.get_time() < t_end:
        if done():
            stop_robot(pub)
            return True
        pub.publish(cmd)
        rate.sleep()
    stop_robot(pub)
    return False


def run_leg(spec, pub, odom, gt, args):
    kind, rest = spec.split(":")
    amount, speed = (float(s) for s in rest.split("@"))
    o0, g0 = odom.snap(), gt.snap()
    if kind == "step":
        target = math.radians(amount)
        sign = 1.0 if target >= 0 else -1.0
        ok = drive(pub, 0.0, sign * speed, lambda: abs(odom.snap()[0] - o0[0]) >= abs(target),
                   timeout=3.0 * abs(target) / speed + 10.0)
    elif kind == "spin":
        target = math.radians(amount)
        sign = 1.0 if target >= 0 else -1.0
        # close on ground truth, slowing for the last 10 deg so the overshoot stays small
        ok = drive(pub, 0.0, sign * speed, lambda: abs(gt.snap()[0] - g0[0]) >= abs(target) - math.radians(10),
                   timeout=3.0 * abs(target) / speed + 10.0)
        ok = ok and drive(pub, 0.0, sign * min(speed, 0.1), lambda: abs(gt.snap()[0] - g0[0]) >= abs(target),
                          timeout=30.0)
    elif kind == "line":
        sign = 1.0 if amount >= 0 else -1.0
        ok = drive(pub, sign * speed, 0.0, lambda: abs(gt.snap()[1] - g0[1]) >= abs(amount) - 0.02,
                   timeout=3.0 * abs(amount) / speed + 10.0)
        ok = ok and drive(pub, sign * min(speed, 0.03), 0.0, lambda: abs(gt.snap()[1] - g0[1]) >= abs(amount),
                          timeout=30.0)
    else:
        raise ValueError("leg must be spin|step:<deg>@<w> or line:<m>@<v>, got " + spec)
    rospy.sleep(args.settle)
    o1, g1 = odom.snap(), gt.snap()
    # one column set for both kinds: odom/gt in deg (spin) or m (line); err = deg per 360 deg (spin) or % (line)
    if kind in ("spin", "step"):
        d_o, d_g = o1[0] - o0[0], g1[0] - g0[0]
        ratio = d_o / d_g
        row = dict(tag=args.tag, leg=spec, done=ok, odom=math.degrees(d_o), gt=math.degrees(d_g), ratio=ratio,
                   err=math.degrees(d_o - d_g) * 360.0 / abs(math.degrees(d_g)),
                   drift=math.hypot(g1[2] - g0[2], g1[3] - g0[3]), track_eff=args.track * ratio, radius_eff="")
    else:
        d_o, d_g = o1[1] - o0[1], g1[1] - g0[1]
        ratio = d_o / d_g
        row = dict(tag=args.tag, leg=spec, done=ok, odom=d_o, gt=d_g, ratio=ratio, err=100.0 * (d_o - d_g) / abs(d_g),
                   drift=math.degrees((o1[0] - o0[0]) - (g1[0] - g0[0])), track_eff="", radius_eff=args.radius / ratio)
    append_csv("odom_cal.csv", row)
    result_line("odom_cal", **row)
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("legs", nargs="+")
    ap.add_argument("--track", type=float, default=0.200, help="track width the player integrates with (m)")
    ap.add_argument("--radius", type=float, default=0.0325, help="wheel radius the player integrates with (m)")
    ap.add_argument("--settle", type=float, default=1.0, help="sim seconds to wait after each leg")
    ap.add_argument("--tag", default="")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("mini_odom_cal_check", anonymous=True)
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    odom, gt = Integrator("/odom"), Integrator("/ground_truth/odom")
    t_end = time.monotonic() + 30.0
    while (odom.snap()[4] < 5 or gt.snap()[4] < 5) and time.monotonic() < t_end:
        time.sleep(0.1)
    if odom.snap()[4] < 5 or gt.snap()[4] < 5:
        result_line("odom_cal", tag=args.tag, ok=False, why="no_/odom_or_/ground_truth/odom")
        return 1
    stop_robot(pub)
    rospy.sleep(args.settle)
    ok = True
    for spec in args.legs:
        ok = run_leg(spec, pub, odom, gt, args) and ok
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
