#!/usr/bin/env python3
"""
Plan s7 test 4: send N move_base goals across the free arena and record, after each goal, the AMCL pose
(TF map->drive_center, i.e. AMCL map->odom + odom) against ground truth (/ground_truth/odom) and ground truth against the goal. Target: final
ground-truth position within --tol (0.06 m) of the goal.

Needs: player (-obstacle 0 recommended) + mini_bringup sim:=true + warehouse_localization + warehouse_navigation,
all robot_profile:=mini, AMCL initialised at the player's -startPose (initial_pose_x/y/a args, or --set-initial).
  python3 amcl_goal_sweep.py [--goals goals_mini_arena.yaml] [--n 10] [--tol 0.06] [--set-initial 0,0,0] [--tag gt]
Prints one RESULT line per goal + a summary, appends results/amcl_goals.csv. Exit code 0 = every goal passed.
"""
import argparse
import math
import os
import sys
import threading

import actionlib
import rospy
import tf2_ros
import yaml
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal

from mini_sim_common import HERE, PoseTracker, append_csv, norm_angle, quat_yaw, result_line


class AmclPose:
    def __init__(self):
        self.lock, self.pose = threading.Lock(), None
        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self._cb, queue_size=1)

    def _cb(self, msg):
        p = msg.pose.pose.position
        c = msg.pose.covariance
        with self.lock:
            self.pose = (p.x, p.y, quat_yaw(msg.pose.pose.orientation), math.sqrt(max(c[0], 0) + max(c[7], 0)))

    def get(self):
        with self.lock:
            return self.pose


def set_initial(x, y, yaw_deg):
    pub = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1, latch=True)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = rospy.Time.now()
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2.0)
    msg.pose.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2.0)
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.0025
    msg.pose.covariance[35] = 0.003
    rospy.sleep(0.5)
    pub.publish(msg)
    rospy.sleep(2.0)


class TrackLog:
    """--track: localisation error over the whole run, 5 Hz. TF map->drive_center is looked up AT the ground-truth
    stamp, so driving does not add timing error. A sample is 'moving' when ground truth moved > 2 cm/s or turned
    > 3 deg/s since the previous sample."""

    def __init__(self, gt, tf_buf, tag):
        self.gt, self.tf_buf, self.tag = gt, tf_buf, tag
        self.rows, self.prev = [], None
        self.timer = rospy.Timer(rospy.Duration(0.2), self._tick)

    def _tick(self, _):
        g = self.gt.get()
        if g is None or (self.prev is not None and g[3] <= self.prev[3]):
            return
        try:
            t = self.tf_buf.lookup_transform("map", "drive_center", rospy.Time.from_sec(g[3]), rospy.Duration(0.1))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return
        m = (t.transform.translation.x, t.transform.translation.y, quat_yaw(t.transform.rotation))
        moving = False
        if self.prev is not None:
            dt = g[3] - self.prev[3]
            moving = (math.hypot(g[0] - self.prev[0], g[1] - self.prev[1]) / dt > 0.02
                      or abs(norm_angle(g[2] - self.prev[2])) / dt > math.radians(3.0))
        self.prev = g
        self.rows.append(dict(tag=self.tag, t=g[3], gt_x=g[0], gt_y=g[1], gt_yaw_deg=math.degrees(g[2]),
                              err_m=math.hypot(m[0] - g[0], m[1] - g[1]),
                              yaw_err_deg=math.degrees(norm_angle(m[2] - g[2])), moving=moving))

    def summary(self):
        out = {}
        for name, sel in (("moving", True), ("still", False)):
            e = [r["err_m"] for r in self.rows if r["moving"] == sel]
            y = [abs(r["yaw_err_deg"]) for r in self.rows if r["moving"] == sel]
            out[name + "_n"] = len(e)
            out[name + "_max_mm"] = 1000 * max(e) if e else float("nan")
            out[name + "_mean_mm"] = 1000 * sum(e) / len(e) if e else float("nan")
            out[name + "_yaw_max_deg"] = max(y) if y else float("nan")
            out[name + "_yaw_mean_deg"] = sum(y) / len(y) if y else float("nan")
        return out

    def save(self):
        self.timer.shutdown()       # freeze the sample set: summary() and the CSV see the same rows
        for r in list(self.rows):
            append_csv("amcl_track.csv", r)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--goals", default=os.path.join(HERE, "goals_mini_arena.yaml"))
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--tol", type=float, default=0.06)
    ap.add_argument("--timeout", type=float, default=90.0, help="per goal, sim seconds")
    ap.add_argument("--settle", type=float, default=1.5)
    ap.add_argument("--set-initial", default="", help="x,y,yawdeg published on /initialpose first")
    ap.add_argument("--tag", default="")
    ap.add_argument("--track", action="store_true",
                    help="also log the localisation error at 5 Hz for the whole run (results/amcl_track.csv) and "
                         "print max/mean while moving and while still")
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("mini_amcl_goal_sweep", anonymous=True)

    with open(args.goals) as f:
        goals = yaml.safe_load(f)["goals"]
    goals = [goals[i % len(goals)] for i in range(args.n if args.n > 0 else len(goals))]   # --n 0: the whole file
    gt, amcl = PoseTracker("/ground_truth/odom"), AmclPose()
    tf_buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buf)
    if gt.wait(30.0) is None:
        result_line("amcl_goals", tag=args.tag, ok=False, why="no_/ground_truth/odom")
        return 1
    if args.set_initial:
        set_initial(*[float(v) for v in args.set_initial.split(",")])
    track = TrackLog(gt, tf_buf, args.tag) if args.track else None
    client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
    if not client.wait_for_server(rospy.Duration(30.0)):
        result_line("amcl_goals", tag=args.tag, ok=False, why="no_move_base")
        return 1

    passed = 0
    for k, (x, y, yaw) in enumerate(goals):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x, goal.target_pose.pose.position.y = x, y
        goal.target_pose.pose.orientation.z = math.sin(math.radians(yaw) / 2.0)
        goal.target_pose.pose.orientation.w = math.cos(math.radians(yaw) / 2.0)
        t0 = rospy.get_time()
        client.send_goal(goal)
        finished = client.wait_for_result(rospy.Duration(args.timeout))
        if not finished:
            client.cancel_goal()
            client.wait_for_result(rospy.Duration(2.0))
        state = actionlib.get_name_of_constant(GoalStatus, client.get_state())
        duration = rospy.get_time() - t0
        rospy.sleep(args.settle)
        g, a = gt.get(), amcl.get()
        goal_err = math.hypot(g[0] - x, g[1] - y)
        goal_yaw_err = math.degrees(norm_angle(g[2] - math.radians(yaw)))
        # Localisation error = what navigation uses: TF map -> drive_center (AMCL map->odom applied to the current
        # odom). /amcl_pose only changes on an AMCL update, so after the robot stops it lags by up to update_min_d.
        try:
            t = tf_buf.lookup_transform("map", "drive_center", rospy.Time(0), rospy.Duration(1.0))
            m = (t.transform.translation.x, t.transform.translation.y, quat_yaw(t.transform.rotation))
            amcl_err = math.hypot(m[0] - g[0], m[1] - g[1])
            amcl_yaw_err = math.degrees(norm_angle(m[2] - g[2]))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            amcl_err = amcl_yaw_err = float("nan")
        amcl_pose_err = math.hypot(a[0] - g[0], a[1] - g[1]) if a else float("nan")
        ok = state == "SUCCEEDED" and goal_err <= args.tol
        passed += ok
        row = dict(tag=args.tag, goal=k, goal_x=float(x), goal_y=float(y), goal_yaw=float(yaw), state=state,
                   time_s=duration, gt_x=g[0], gt_y=g[1], gt_yaw_deg=math.degrees(g[2]),
                   goal_err_m=goal_err, goal_yaw_err_deg=goal_yaw_err, amcl_err_m=amcl_err,
                   amcl_yaw_err_deg=amcl_yaw_err, amcl_pose_err_m=amcl_pose_err,
                   amcl_sigma_m=a[3] if a else float("nan"), ok=ok)
        append_csv("amcl_goals.csv", row)
        result_line("amcl_goal", **row)
    result_line("amcl_goals", tag=args.tag, ok=passed == len(goals), passed=passed, total=len(goals))
    if track:
        track.save()
        result_line("amcl_track", tag=args.tag, **track.summary())
    return 0 if passed == len(goals) else 1


if __name__ == "__main__":
    sys.exit(main())
