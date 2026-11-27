#!/usr/bin/env python3
"""
Diagnostic (task mini-arena6 B2): on every velocity_gate `teb reinit (bulge|detour|cusp ...)` log line, save the TEB
local plan, the NavFn plan (both as received, with their frames) and the ground-truth pose, one JSON line each, so
the band monitor's decision can be replayed offline with gate_logic.band_health.

  python3 reinit_capture.py --out results/reinit_capture.jsonl     (runs until killed; alongside a sweep)
"""
import argparse
import json
import threading

import rospy
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Log


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="results/reinit_capture.jsonl")
    ap.add_argument("--local", default="/move_base/TebLocalPlannerROS/local_plan")
    ap.add_argument("--plan", default="/move_base/NavfnROS/plan")
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("mini_reinit_capture", anonymous=True)
    lock, last = threading.Lock(), {"local": None, "plan": None, "gt": None}

    def path(msg):
        return {"frame": msg.header.frame_id, "stamp": msg.header.stamp.to_sec(),
                "xy": [(round(p.pose.position.x, 4), round(p.pose.position.y, 4)) for p in msg.poses]}

    def on_local(msg):
        with lock:
            last["local"] = path(msg)

    def on_plan(msg):
        with lock:
            last["plan"] = path(msg)

    def on_gt(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        with lock:
            last["gt"] = (p.x, p.y, q.z, q.w, msg.header.stamp.to_sec())

    out = open(args.out, "a")

    def on_log(msg):
        if "teb reinit (" in msg.msg and "override" not in msg.msg:
            with lock:
                rec = dict(t=msg.header.stamp.to_sec(), why=msg.msg, **last)
            out.write(json.dumps(rec) + "\n")
            out.flush()

    rospy.Subscriber(args.local, Path, on_local, queue_size=1)
    rospy.Subscriber(args.plan, Path, on_plan, queue_size=1)
    rospy.Subscriber("/ground_truth/odom", Odometry, on_gt, queue_size=1)
    rospy.Subscriber("/rosout_agg", Log, on_log, queue_size=100)
    rospy.spin()


if __name__ == "__main__":
    main()
