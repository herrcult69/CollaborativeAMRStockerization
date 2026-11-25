#!/usr/bin/env python3
"""
Plan s7 test 6: watch one full mini mission (milestone2_mission, launched by
`warehouse_autonav.launch robot_profile:=mini launch_mission:=true package:=<p>`) and judge it.

Start this BEFORE (or right after) the autonav launch. It follows the mission node's log on /rosout_agg and
ground truth, records the time of every leg, and ends at "SUCCESS: MILESTONE 2 MISSION COMPLETE!", at the first
"Mission aborted ..." / "... FAILED" error, or at --timeout.

Success = the mission logged SUCCESS and, at the end, ground truth puts drive_center back at the station stage
(within --stage-tol of station dock stop + standoff, as the mission computes it). If the player publishes pallet
poses (--pallet-topic), the picked pallet must end within --deposit-tol of the station centre; otherwise the
deposit is reported as "n/a" (check it in the player / a screenshot).
  python3 mission_check.py --package package_2 [--station station_1] [--timeout 900] [--tag tier1]
Prints RESULT lines, appends results/mission.csv. Exit code 0 = success.
"""
import argparse
import math
import sys
import threading
import time

import rospy
from rosgraph_msgs.msg import Log

from mini_sim_common import PoseTracker, append_csv, load_yaml, result_line

END_OK = "SUCCESS: MILESTONE 2 MISSION COMPLETE"
END_FAIL = ("Mission aborted", "MOVE_BASE FAILED", "DETECTION FAILED", "SNAPSHOT FAILED", "move_base not running",
            "needs a", "slot is empty")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--package", required=True)
    ap.add_argument("--station", default="station_1")
    ap.add_argument("--node", default="/milestone2_mission")
    ap.add_argument("--timeout", type=float, default=900.0, help="wall seconds")
    ap.add_argument("--stage-tol", type=float, default=0.10)
    ap.add_argument("--deposit-tol", type=float, default=0.03)
    ap.add_argument("--pallet-topic", default="")
    ap.add_argument("--tag", default="")
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("mini_mission_check", anonymous=True)

    loc = load_yaml("locations_mini_dorm.yaml")
    mission = load_yaml("mission_mini.yaml")
    st = loc["stations"][args.station]
    pk = loc["packages"][args.package]
    yaw = math.radians(float(st["yaw"]))
    d = float(mission["station_dock_offset"]) + float(mission["standoff"])
    stage = (float(st["x"]) + d * math.cos(yaw), float(st["y"]) + d * math.sin(yaw))

    gt = PoseTracker("/ground_truth/odom")
    state = {"legs": [], "end": None, "why": "", "t0": time.monotonic()}
    lock = threading.Lock()

    def on_log(msg):
        if msg.name != args.node:
            return
        text = msg.msg.strip()
        with lock:
            if ">>> [LEG" in text:
                state["legs"].append((text.split("]")[0].split("[")[-1], time.monotonic() - state["t0"]))
                print("  %6.1fs %s" % (state["legs"][-1][1], text), flush=True)
            if state["end"] is None and END_OK in text:
                state["end"] = True
            elif state["end"] is None and msg.level >= Log.WARN and any(m in text for m in END_FAIL):
                state["end"], state["why"] = False, text[:120]

    rospy.Subscriber("/rosout_agg", Log, on_log, queue_size=200)
    pallet_pose = {}
    if args.pallet_topic:
        import rostopic
        cls, real, _ = rostopic.get_topic_class(args.pallet_topic, blocking=True)

        def on_pallet(msg):
            p = getattr(msg, "pose", msg)
            p = getattr(p, "pose", p)
            pallet_pose["p"] = (p.position.x, p.position.y, p.position.z)
        rospy.Subscriber(real, cls, on_pallet, queue_size=1)

    t_end = time.monotonic() + args.timeout
    while not rospy.is_shutdown() and time.monotonic() < t_end:
        with lock:
            if state["end"] is not None:
                break
        time.sleep(0.2)
    rospy.sleep(1.0)
    g = gt.get()
    duration = time.monotonic() - state["t0"]
    stage_err = math.hypot(g[0] - stage[0], g[1] - stage[1]) if g else float("nan")
    deposit = "n/a"
    if "p" in pallet_pose:
        deposit = math.hypot(pallet_pose["p"][0] - float(st["x"]), pallet_pose["p"][1] - float(st["y"]))
    ok = bool(state["end"]) and stage_err <= args.stage_tol and (deposit == "n/a" or deposit <= args.deposit_tol)
    why = state["why"] or ("timeout" if state["end"] is None else "")
    row = dict(tag=args.tag, package=args.package, tier=("2" if float(pk["height"]) > 0.09 else "1"),
               station=args.station, mission_ok=bool(state["end"]), time_s=duration,
               legs=";".join("%s@%.0f" % leg for leg in state["legs"]), stage_err_m=stage_err,
               deposit_err_m=deposit, ok=ok, why=why.replace(",", " "))
    append_csv("mission.csv", row)
    result_line("mission", **{k: (str(v).replace(" ", "_") if isinstance(v, str) else v) for k, v in row.items()})
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
