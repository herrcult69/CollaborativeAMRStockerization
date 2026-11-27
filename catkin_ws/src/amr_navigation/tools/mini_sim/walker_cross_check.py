#!/usr/bin/env python3
"""
Safety check (brief #6, Unity finding 1): the robot must never touch the walker (Mini_Obstacle, a 0.10 m cylinder that
walks across Mini_Arena at map x 2.60, y -1.35..+1.35, and stops ~2 cm before touching anything in its path).

Sends move_base goals back and forth across the walker line (default (2.00, y) <-> (3.40, y) for a few lanes y, both
headings) and counts, from /ground_truth/fork_contacts, every new contact between a robot link and Mini_Obstacle.
Pass = 0 robot|Mini_Obstacle contacts and every goal SUCCEEDED (the robot holds while the walker blocks, then
continues when it leaves; the walker turns back after 3 s).

Needs: player with -obstacle 1 + mini_bringup + warehouse_localization + warehouse_navigation (robot_profile:=mini).
  python3 walker_cross_check.py [--rounds 4] [--lanes "-0.6,-0.3,0.0"] [--timeout 120] [--tag t]
Prints RESULT lines, appends results/walker_cross.csv. Exit code 0 = pass.
"""
import argparse
import math
import sys
import time

import actionlib
import rospy
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal

import gt_json
from mini_sim_common import JsonTopic, PoseTracker, append_csv, result_line

WALKER = "Mini_Obstacle"


def walker_contacts(counts):
    return {p: n for p, n in (counts or {}).items() if p.split("|", 1)[1].startswith(WALKER)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rounds", type=int, default=4, help="goals per lane")
    ap.add_argument("--lanes", default="-0.6,-0.3,0.0", help="map y of the drive lanes (>= 0.36 m from Box 1)")
    ap.add_argument("--x0", type=float, default=2.00)
    ap.add_argument("--x1", type=float, default=3.40)
    ap.add_argument("--timeout", type=float, default=120.0, help="per goal, sim seconds")
    ap.add_argument("--tag", default="")
    ap.add_argument("--goals", default="", help="instead of lanes: x,y,yawdeg;x,y,yawdeg;... visited --rounds times")
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("mini_walker_cross_check", anonymous=True)

    gt = PoseTracker("/ground_truth/odom")
    contacts = JsonTopic("/ground_truth/fork_contacts", gt_json.parse_contacts)
    client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
    if gt.wait(30.0) is None or not client.wait_for_server(rospy.Duration(30.0)):
        result_line("walker_cross", tag=args.tag, ok=False, why="no_ground_truth_or_move_base")
        return 1
    c0 = contacts.fresh(3.0)
    if c0 is None:
        result_line("walker_cross", tag=args.tag, ok=False, why="no_/ground_truth/fork_contacts")
        return 1
    if args.goals:
        tour = [tuple(float(v) for v in g.split(",")) for g in args.goals.split(";")]
        plan = [(g[1], g[0], math.radians(g[2])) for _ in range(args.rounds) for g in tour]
    else:
        plan = [(lane, args.x1, 0.0) if k % 2 == 0 else (lane, args.x0, math.pi)
                for lane in [float(v) for v in args.lanes.split(",")] for k in range(args.rounds)]
    total_new, failed, n = {}, 0, 0
    for lane, x, yaw in plan:
        if True:
            goal = MoveBaseGoal()
            goal.target_pose.header.frame_id = "map"
            goal.target_pose.header.stamp = rospy.Time.now()
            goal.target_pose.pose.position.x, goal.target_pose.pose.position.y = x, lane
            goal.target_pose.pose.orientation.z, goal.target_pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            t0 = rospy.get_time()
            before = walker_contacts((contacts.fresh(1.0) or c0)["counts"])
            client.send_goal(goal)
            if not client.wait_for_result(rospy.Duration(args.timeout)):
                client.cancel_goal()
                client.wait_for_result(rospy.Duration(2.0))
            state = actionlib.get_name_of_constant(GoalStatus, client.get_state())
            time.sleep(0.5)
            after = walker_contacts((contacts.fresh(1.5) or c0)["counts"])
            new = gt_json.new_contacts(before, after)
            for p, c in new.items():
                total_new[p] = total_new.get(p, 0) + c
            g = gt.get()
            n += 1
            failed += state != "SUCCEEDED"
            row = dict(tag=args.tag, lane=lane, goal_x=x, state=state, time_s=rospy.get_time() - t0,
                       gt_x=g[0], gt_y=g[1], walker_contacts=gt_json.format_pairs(new), ok=state == "SUCCEEDED" and not new)
            append_csv("walker_cross.csv", row)
            result_line("walker_cross_goal", **row)
    ok = not total_new and failed == 0
    result_line("walker_cross", tag=args.tag, ok=ok, goals=n, failed_goals=failed,
                walker_contacts=gt_json.format_pairs(total_new))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
