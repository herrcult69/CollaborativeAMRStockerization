#!/usr/bin/env python3
"""
Plan s7 test 6: watch one full mini mission (milestone2_mission, launched by
`warehouse_autonav.launch robot_profile:=mini launch_mission:=true package:=<p>`) and judge it.

Start this BEFORE (or right after) the autonav launch. It follows the mission node's log on /rosout_agg and
ground truth, records the time of every leg, and ends at "SUCCESS: MILESTONE 2 MISSION COMPLETE!", at the first
"Mission aborted ..." / "... FAILED" error, or at --timeout.

Success = the mission logged SUCCESS, at the end ground truth puts drive_center back at the station stage
(within --stage-tol of station dock stop + standoff, as the mission computes it), and the picked pallet rests on
the station: /ground_truth/pallets (JSON, key = locations `unity:` without "Pallets/") centre within --deposit-tol
of the station centre and base within 10 mm of the station top. Without that topic (older player) the deposit is
"n/a". --pallet-topic switches to a legacy Odometry / PoseStamped pose topic. Fork / body contacts over the run
(/ground_truth/fork_contacts): during the insertions (from the docking node's "STARTING PALLET REVERSE DOCKING" to
"PALLET DOCK COMPLETE/FAILED", rack pick and station deposit) the dock_trial insert rules apply and a bad contact
fails the mission (fork|*Runner_*, *|*LoadBox, mast_link|*, fork_carriage_link|*, *|*Post_*); contacts over the rest
of the run (driving, lifting, carrying: fork|TopDeck) are reported only.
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

import gt_json
from dock_trial import PoseTopicPallet
from mini_sim_common import JsonTopic, PoseTracker, append_csv, load_yaml, result_line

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
    ap.add_argument("--pallet-topic", default="", help="legacy pose topic (default: JSON /ground_truth/pallets)")
    ap.add_argument("--tag", default="")
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("mini_mission_check", anonymous=True)

    loc = load_yaml("locations_mini_arena.yaml")
    mission = load_yaml("mission_mini.yaml")
    st = loc["stations"][args.station]
    pk = loc["packages"][args.package]
    yaw = math.radians(float(st["yaw"]))
    d = float(mission["station_dock_offset"]) + float(mission["standoff"])
    stage = (float(st["x"]) + d * math.cos(yaw), float(st["y"]) + d * math.sin(yaw))

    gt = PoseTracker("/ground_truth/odom")
    state = {"legs": [], "end": None, "why": "", "t0": time.monotonic()}
    lock = threading.Lock()
    contacts = JsonTopic("/ground_truth/fork_contacts", gt_json.parse_contacts)
    # rack pick + station deposit reverses (docking node log lines); the carried pallet rides on the forks
    windows = gt_json.InsertionWindows(carried=gt_json.unity_key(pk))

    def on_log(msg):
        if msg.name != args.node:
            return
        text = msg.msg.strip()
        with lock:
            latest = contacts.value
            windows.feed(text, latest["counts"] if latest else None)
            if ">>> [LEG" in text:
                state["legs"].append((text.split("]")[0].split("[")[-1], time.monotonic() - state["t0"]))
                print("  %6.1fs %s" % (state["legs"][-1][1], text), flush=True)
            if state["end"] is None and END_OK in text:
                state["end"] = True
            elif state["end"] is None and msg.level >= Log.WARN and any(m in text for m in END_FAIL):
                state["end"], state["why"] = False, text[:120]

    rospy.Subscriber("/rosout_agg", Log, on_log, queue_size=200)
    key = gt_json.unity_key(pk)
    if args.pallet_topic:
        pallets = PoseTopicPallet(args.pallet_topic)
    else:
        pallets = JsonTopic("/ground_truth/pallets", gt_json.parse_pallets)
    c0 = contacts.fresh(3.0)

    def pallet_now():
        if isinstance(pallets, PoseTopicPallet):
            return pallets.fresh(1.5)
        table = pallets.fresh(1.5)
        return table.get(key) if table else None
    p0 = pallet_now()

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
    # Deposit: the picked pallet resting on the station top (centre within --deposit-tol, base at the top height)
    p1 = pallet_now()
    deposit, deposit_dz, deposit_ok = "n/a", "n/a", "n/a"
    if p1 is not None:
        deposit, deposit_dz, deposit_ok = gt_json.deposit_check(p1, st, xy_tol=args.deposit_tol)
    # Contacts: during the insertions (rack pick, station deposit) judged with the dock_trial insert rules and
    # failing the mission; over the rest of the run (driving, lifting, carrying on the deck) only reported.
    c1 = contacts.fresh(3.0)
    with lock:
        windows.close(c1["counts"] if c1 else None)
        insert_new, insert_bad = windows.new(), windows.bad()
    new = gt_json.new_contacts(c0["counts"], c1["counts"]) if c0 and c1 else None
    other = gt_json.bad_contacts(new, "lift") if new is not None else None
    have_contacts = c0 is not None and c1 is not None
    ok = (bool(state["end"]) and stage_err <= args.stage_tol and deposit_ok is not False
          and not (have_contacts and insert_bad))
    why = state["why"] or ("timeout" if state["end"] is None else "")
    if deposit_ok is False and not why:
        why = "pallet not on the station"
    if have_contacts and insert_bad and not why:
        why = "bad contact during insertion"
    row = dict(tag=args.tag, package=args.package, tier=("2" if float(pk["height"]) > 0.09 else "1"),
               station=args.station, mission_ok=bool(state["end"]), time_s=duration,
               legs=";".join("%s@%.0f" % leg for leg in state["legs"]), stage_err_m=stage_err,
               pallet_start=("%.3f/%.3f/%.3f" % p0[:3]) if p0 else "n/a",
               pallet_end=("%.3f/%.3f/%.3f" % p1[:3]) if p1 else "n/a",
               deposit_err_m=deposit, deposit_dz_m=deposit_dz, deposit_ok=deposit_ok,
               insertions=len(windows.windows),
               insert_contacts=gt_json.format_pairs(insert_new) if have_contacts else "n/a",
               insert_bad_contacts=gt_json.format_pairs(insert_bad) if have_contacts else "n/a",
               new_contacts=gt_json.format_pairs(new) if new is not None else "n/a",
               other_flagged_contacts=gt_json.format_pairs(other) if other is not None else "n/a",
               max_impulse=c1["max_impulse"] if c1 else "n/a", ok=ok, why=why.replace(",", " "))
    append_csv("mission.csv", row)
    result_line("mission", **{k: (str(v).replace(" ", "_") if isinstance(v, str) else v) for k, v in row.items()})
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
