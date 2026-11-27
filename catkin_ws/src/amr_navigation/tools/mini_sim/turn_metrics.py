#!/usr/bin/env python3
"""
Turn / path-shape metrics per move_base goal (task mini-arena6 B2, user: "the mini turns too wide").

For every goal it sends, it records:
  - ground-truth path (/ground_truth/odom, map frame = spawn) and the FIRST NavFn plan after the goal was sent
    (--plan-topic, default /move_base/NavfnROS/plan);
  - path_ratio  = GT path length / straight line start -> goal;
  - lat_max_m   = max distance of the GT path from that plan;
  - turn_dev_m  = the same, only for GT points whose nearest plan segment lies in a turn (plan heading changes
    > --turn-deg over +-0.3 m of plan length); nan if the plan has no turn;
  - time_s, v_flips (sign changes of /cmd_vel v, |v| > 0.01) and w_flips (sign changes of w, |w| > 0.05);
  - nose_gap_m (closest /scan_filtered return ahead of the nose within the chassis width) and fp_clear_m
    (closest return to the footprint rectangle), both minima over the goal: the stop-margin check;
  - counts from /rosout_agg during the goal: `teb reinit (` (velocity_gate band monitor / override end, split into
    bulge / detour / cusp / override), "not feasible", "Control loop missed", "possible oscillation".
Appends results/turn_metrics.csv, prints one `RESULT test=turn_metrics ...` line per goal and a summary line.

Goal files: yaml `goals: [[x, y, yaw_deg], [x, y, yaw_deg, "label"], ...]` (map frame); several files run in order.
Needs: player + mini_bringup + warehouse_localization + warehouse_navigation (robot_profile:=mini), or autonav.
  python3 turn_metrics.py --goals goals_mini_arena.yaml goals_mini_turns.yaml --tag base1
The math is pure (no rospy at import) and unit-tested in tests/test_mini_harness.py.
"""
import math

NOSE_X, TAIL_X, HALF_W, LASER_X = 0.175, 0.27, 0.115, 0.143   # robot_mini.yaml footprint, laser mount


# ---------------------------------------------------------------- pure math
def path_length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:]))


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    t = 0.0 if n <= 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))


def nearest_segment(p, poly):
    """(distance, segment index) from point p to polyline poly (>= 2 points)."""
    best = (float("inf"), 0)
    for i in range(len(poly) - 1):
        d = seg_dist(p, poly[i], poly[i + 1])
        if d < best[0]:
            best = (d, i)
    return best


def turn_mask(poly, window=0.3, turn_deg=45.0):
    """Per segment of poly: True when the plan heading changes by > turn_deg between window m before and after it."""
    n = len(poly) - 1
    if n < 1:
        return []
    s = [0.0]
    for a, b in zip(poly[:-1], poly[1:]):
        s.append(s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    heads = [math.atan2(poly[i + 1][1] - poly[i][1], poly[i + 1][0] - poly[i][0]) for i in range(n)]
    mids = [(s[i] + s[i + 1]) / 2.0 for i in range(n)]

    def heading_at(arc):
        j = min(range(n), key=lambda k: abs(mids[k] - arc))
        return heads[j]

    out = []
    for i in range(n):
        d = heading_at(mids[i] + window) - heading_at(mids[i] - window)
        out.append(abs(math.atan2(math.sin(d), math.cos(d))) > math.radians(turn_deg))
    return out


def shape_metrics(gt, plan, start, goal, turn_deg=45.0):
    """path_ratio, lat_max_m, turn_dev_m for a GT path (list of (x, y)) against a plan polyline."""
    straight = math.hypot(goal[0] - start[0], goal[1] - start[1])
    ratio = path_length(gt) / straight if straight > 0.05 and len(gt) > 1 else float("nan")
    if len(plan) < 2 or not gt:
        return ratio, float("nan"), float("nan")
    mask = turn_mask(plan, turn_deg=turn_deg)
    lat, turn = 0.0, None
    for p in gt:
        d, i = nearest_segment(p, plan)
        lat = max(lat, d)
        if mask[i]:
            turn = d if turn is None else max(turn, d)
    return ratio, lat, (float("nan") if turn is None else turn)


def sign_flips(values, deadband):
    """Sign changes in values, ignoring |v| <= deadband (a pause between two equal signs is not a flip)."""
    flips, last = 0, 0
    for v in values:
        if abs(v) <= deadband:
            continue
        s = 1 if v > 0 else -1
        if last and s != last:
            flips += 1
        last = s
    return flips


def scan_clearance(points):
    """(nose_gap, footprint clearance) for drive_center-frame scan points: nose gap = closest point ahead of the nose
    within the chassis width; clearance = distance from the footprint rectangle to the nearest point."""
    nose, fp = float("inf"), float("inf")
    for x, y in points:
        if x >= NOSE_X and abs(y) <= HALF_W:
            nose = min(nose, x - NOSE_X)
        dx = max(-TAIL_X - x, 0.0, x - NOSE_X)
        dy = max(abs(y) - HALF_W, 0.0)
        fp = min(fp, math.hypot(dx, dy))
    return nose, fp


REINIT_KINDS = ("bulge", "detour", "cusp", "override end")


def classify_log(text):
    """Log line -> counter key or None."""
    if "teb reinit (" in text:
        for k in REINIT_KINDS:
            if "teb reinit (" + k in text:
                return "reinit_" + k.split()[0]
        return "reinit_other"
    if "not feasible" in text:
        return "not_feasible"
    if "Control loop missed its desired rate" in text:
        return "loop_miss"
    if "possible oscillation" in text:
        return "oscillation"
    return None


# ---------------------------------------------------------------- ROS runner
def main():
    import argparse
    import os
    import sys
    import json
    import threading

    import actionlib
    import rospy
    import yaml
    from actionlib_msgs.msg import GoalStatus
    from geometry_msgs.msg import Twist
    from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
    from nav_msgs.msg import Odometry, Path
    from rosgraph_msgs.msg import Log
    from sensor_msgs.msg import LaserScan

    from mini_sim_common import HERE, PoseTracker, append_csv, norm_angle, result_line

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--goals", nargs="+", default=[os.path.join(HERE, "goals_mini_arena.yaml"),
                                                    os.path.join(HERE, "goals_mini_turns.yaml")])
    ap.add_argument("--plan-topic", default="/move_base/NavfnROS/plan")
    ap.add_argument("--timeout", type=float, default=90.0, help="per goal, sim seconds")
    ap.add_argument("--settle", type=float, default=1.0)
    ap.add_argument("--turn-deg", type=float, default=45.0)
    ap.add_argument("--tol", type=float, default=0.06, help="GT within this of the goal = ok")
    ap.add_argument("--tag", default="")
    ap.add_argument("--dump", default="", help="also write each goal's GT path + first plan as JSON lines to this file")
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("mini_turn_metrics", anonymous=True)

    goals = []
    for f in args.goals:
        with open(f if os.path.isabs(f) else os.path.join(HERE, f)) as fh:
            for k, g in enumerate(yaml.safe_load(fh)["goals"]):
                label = g[3] if len(g) > 3 else "%s_%d" % (os.path.splitext(os.path.basename(f))[0], k)
                goals.append((float(g[0]), float(g[1]), float(g[2]), str(label)))

    lock = threading.Lock()
    rec = {"on": False, "gt": [], "plan": None, "v": [], "w": [], "nose": float("inf"), "fp": float("inf"), "log": {}}

    def on_gt(msg):
        with lock:
            if rec["on"]:
                p = msg.pose.pose.position
                rec["gt"].append((p.x, p.y))

    def on_plan(msg):
        with lock:
            if rec["on"] and rec["plan"] is None and len(msg.poses) > 1:
                rec["plan"] = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]

    def on_cmd(msg):
        with lock:
            if rec["on"]:
                rec["v"].append(msg.linear.x)
                rec["w"].append(msg.angular.z)

    def on_scan(msg):
        pts, a = [], msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max:
                pts.append((LASER_X + r * math.cos(a), r * math.sin(a)))
            a += msg.angle_increment
        nose, fp = scan_clearance(pts)
        with lock:
            if rec["on"]:
                rec["nose"], rec["fp"] = min(rec["nose"], nose), min(rec["fp"], fp)

    def on_log(msg):
        key = classify_log(msg.msg)
        if key:
            with lock:
                if rec["on"]:
                    rec["log"][key] = rec["log"].get(key, 0) + 1

    gt = PoseTracker("/ground_truth/odom")
    rospy.Subscriber("/ground_truth/odom", Odometry, on_gt, queue_size=50)
    rospy.Subscriber(args.plan_topic, Path, on_plan, queue_size=1)
    rospy.Subscriber("/cmd_vel", Twist, on_cmd, queue_size=50)
    rospy.Subscriber("/scan_filtered", LaserScan, on_scan, queue_size=1)
    rospy.Subscriber("/rosout_agg", Log, on_log, queue_size=200)
    if gt.wait(30.0) is None:
        result_line("turn_metrics", tag=args.tag, ok=False, why="no_/ground_truth/odom")
        return 1
    client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
    if not client.wait_for_server(rospy.Duration(30.0)):
        result_line("turn_metrics", tag=args.tag, ok=False, why="no_move_base")
        return 1

    rows = []
    for k, (x, y, yaw, label) in enumerate(goals):
        s = gt.get()
        with lock:
            rec.update(on=True, gt=[(s[0], s[1])], plan=None, v=[], w=[], nose=float("inf"), fp=float("inf"), log={})
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x, goal.target_pose.pose.position.y = x, y
        goal.target_pose.pose.orientation.z = math.sin(math.radians(yaw) / 2.0)
        goal.target_pose.pose.orientation.w = math.cos(math.radians(yaw) / 2.0)
        t0 = rospy.get_time()
        client.send_goal(goal)
        if not client.wait_for_result(rospy.Duration(args.timeout)):
            client.cancel_goal()
            client.wait_for_result(rospy.Duration(2.0))
        state = actionlib.get_name_of_constant(GoalStatus, client.get_state())
        duration = rospy.get_time() - t0
        rospy.sleep(args.settle)
        with lock:
            rec["on"] = False
            r = {kk: (list(vv) if isinstance(vv, list) else (dict(vv) if isinstance(vv, dict) else vv))
                 for kk, vv in rec.items()}
        g = gt.get()
        ratio, lat, turn = shape_metrics(r["gt"], r["plan"] or [], (s[0], s[1]), (x, y), args.turn_deg)
        goal_err = math.hypot(g[0] - x, g[1] - y)
        row = dict(tag=args.tag, goal=k, label=label, goal_x=x, goal_y=y, goal_yaw=yaw, state=state, time_s=duration,
                   goal_err_m=goal_err, goal_yaw_err_deg=math.degrees(norm_angle(g[2] - math.radians(yaw))),
                   ok=state == "SUCCEEDED" and goal_err <= args.tol,
                   path_ratio=ratio, lat_max_m=lat, turn_dev_m=turn, plan_len_m=path_length(r["plan"] or []),
                   gt_len_m=path_length(r["gt"]), v_flips=sign_flips(r["v"], 0.01), w_flips=sign_flips(r["w"], 0.05),
                   nose_gap_m=r["nose"], fp_clear_m=r["fp"],
                   **{key: r["log"].get(key, 0) for key in ("reinit_bulge", "reinit_detour", "reinit_cusp",
                                                            "reinit_override", "reinit_other", "not_feasible",
                                                            "loop_miss", "oscillation")})
        rows.append(row)
        append_csv("turn_metrics.csv", row)
        if args.dump:
            with open(args.dump, "a") as fh:
                fh.write(json.dumps(dict(tag=args.tag, goal=k, label=label, start=s[:3], gt=r["gt"][::4],
                                         plan=(r["plan"] or [])[::4])) + "\n")
        result_line("turn_metrics", **row)

    def mean(key, sel=lambda q: True):
        v = [q[key] for q in rows if sel(q) and not math.isnan(q[key])]
        return sum(v) / len(v) if v else float("nan")

    reinits = sum(q[c] for q in rows for c in ("reinit_bulge", "reinit_detour", "reinit_cusp", "reinit_override",
                                               "reinit_other"))
    result_line("turn_metrics_summary", tag=args.tag, goals=len(rows), ok=sum(q["ok"] for q in rows),
                ratio_mean=mean("path_ratio"), lat_mean_m=mean("lat_max_m"),
                lat_max_m=max(q["lat_max_m"] for q in rows if not math.isnan(q["lat_max_m"])),
                turn_dev_mean_m=mean("turn_dev_m"), time_sum_s=sum(q["time_s"] for q in rows),
                v_flips=sum(q["v_flips"] for q in rows), w_flips=sum(q["w_flips"] for q in rows),
                reinits=reinits, goals_with_reinit=sum(1 for q in rows if any(
                    q[c] for c in ("reinit_bulge", "reinit_detour", "reinit_cusp", "reinit_override", "reinit_other"))),
                not_feasible=sum(q["not_feasible"] for q in rows), loop_miss=sum(q["loop_miss"] for q in rows),
                min_nose_gap_m=min(q["nose_gap_m"] for q in rows), min_fp_clear_m=min(q["fp_clear_m"] for q in rows))
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(main())
