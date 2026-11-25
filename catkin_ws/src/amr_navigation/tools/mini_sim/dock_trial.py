#!/usr/bin/env python3
"""
Plan s7 test 5, one trial of the docking sweep. The robot pose is reset per trial by restarting the Unity
player with -startPose (dock_sweep.ps1 does that on the Windows host):

  1. python3 dock_trial.py <package> --lat-mm L --yaw-deg Y --print-start-pose
       -> prints "x,y,yawdeg": the rack stage pose of <package> (standoff in front of the dock stop,
          heading = dock heading) shifted L mm to the left of the pallet axis and turned Y deg. No ROS needed.
  2. start the player with -startPose <that>
  3. python3 dock_trial.py <package> --lat-mm L --yaw-deg Y [--tag wheel0] [--pick-level 1|2]
       -> waits for the player, runs the existing docking path
          `roslaunch amr_navigation test_dock_reverse.launch robot_profile:=mini skip_staging:=true
           stop_after_insert:=true package:=<package>` (lift to entry height, reverse with the line controller,
          entry check + retries), stops after the insertion and judges it from ground truth.

Success (all of):
  - the docking node reported COMPLETE (its own odom-based checks passed),
  - ground truth: drive_center lateral error |lat| <= --clearance (5 mm per side) AND the fork tips' lateral
    error <= --clearance (both ends of the tines inside the pocket), yaw error <= --max-yaw-deg,
  - depth: drive_center within --depth-tol of the dock stop (forks fully in: tips 10 mm past the pallet back),
  - pallet not pushed: only if --pallet-topic is given (moved <= --clearance); otherwise reported as "n/a".
Prints one RESULT line, appends results/dock_sweep.csv. Exit code 0 = success.
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import threading
import time

from mini_sim_common import append_csv, load_yaml, result_line


def start_pose(package, lat_mm, yaw_deg):
    loc = load_yaml("locations_mini_dorm.yaml")["packages"][package]
    mission = load_yaml("mission_mini.yaml")
    yaw = math.radians(float(loc["yaw"]))
    ux, uy = math.cos(yaw), math.sin(yaw)
    d = float(mission["pallet_dock_offset"]) + float(mission["standoff"])  # test_dock_reverse: stop + standoff
    x = float(loc["x"]) + d * ux - lat_mm / 1000.0 * uy                    # +lat = left of the axis
    y = float(loc["y"]) + d * uy + lat_mm / 1000.0 * ux
    return x, y, float(loc["yaw"]) + yaw_deg, loc, mission


class LaunchWatch:
    """Run a roslaunch, echo its output, remember marker lines."""
    MARKERS = ("PALLET DOCK COMPLETE", "PALLET DOCK FAILED", "INSERT DONE", "Docking test aborted",
               "Entry check failed", "SUCCESS:")

    def __init__(self, cmd, log_path):
        self.seen = []
        self.done = threading.Event()
        self.log = open(log_path, "w")
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     universal_newlines=True, preexec_fn=os.setsid)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.proc.stdout:
            self.log.write(line)
            self.log.flush()
            for m in self.MARKERS:
                if m in line:
                    self.seen.append(m)
                    if m in ("INSERT DONE", "Docking test aborted", "SUCCESS:"):
                        self.done.set()
        self.done.set()

    def count(self, marker):
        return self.seen.count(marker)

    def stop(self):
        if self.proc.poll() is None:
            os.killpg(os.getpgid(self.proc.pid), signal.SIGINT)
            try:
                self.proc.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
        self.log.close()


class PalletWatch:
    """Optional pallet pose (nav_msgs/Odometry, geometry_msgs/PoseStamped or Pose) from the player."""

    def __init__(self, topic):
        import rospy
        import rostopic
        self.pose = None
        cls, real_topic, _ = rostopic.get_topic_class(topic, blocking=False)
        if cls is None:
            return

        def cb(msg):
            p = getattr(msg, "pose", msg)
            p = getattr(p, "pose", p)
            self.pose = (p.position.x, p.position.y, p.position.z)
        rospy.Subscriber(real_topic, cls, cb, queue_size=1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("package")
    ap.add_argument("--lat-mm", type=float, default=0.0)
    ap.add_argument("--yaw-deg", type=float, default=0.0)
    ap.add_argument("--print-start-pose", action="store_true")
    ap.add_argument("--pick-level", default="", help="1 / 2 (default: from the package height)")
    ap.add_argument("--tag", default="", help="label for the CSV, e.g. gt / wheel")
    ap.add_argument("--clearance", type=float, default=0.005, help="fork-to-pocket clearance per side (m)")
    ap.add_argument("--depth-tol", type=float, default=0.02)
    ap.add_argument("--max-yaw-deg", type=float, default=2.0)
    ap.add_argument("--timeout", type=float, default=180.0, help="wall seconds for the docking run")
    ap.add_argument("--connect-timeout", type=float, default=90.0, help="wall seconds to wait for the player")
    ap.add_argument("--pallet-topic", default="", help="pallet pose topic if the player publishes one")
    args, _ = ap.parse_known_args()

    sx, sy, syaw, loc, mission = start_pose(args.package, args.lat_mm, args.yaw_deg)
    if args.print_start_pose:
        print("%.4f,%.4f,%.3f" % (sx, sy, syaw))
        return 0

    import rospy
    from amr_navigation.docking import compute_dock_target_pose, reverse_line_command
    from mini_sim_common import RESULTS, PoseTracker

    rospy.init_node("mini_dock_trial", anonymous=True)
    gt = PoseTracker("/ground_truth/odom")
    pallet = PalletWatch(args.pallet_topic) if args.pallet_topic else None
    base = dict(tag=args.tag, package=args.package, lat_mm=args.lat_mm, yaw_deg=args.yaw_deg)

    # Wait for the (re)started player to publish ground truth at the requested start pose
    t_end, g0 = time.monotonic() + args.connect_timeout, None
    while time.monotonic() < t_end and not rospy.is_shutdown():
        g = gt.wait(1.0)
        if g and math.hypot(g[0] - sx, g[1] - sy) < 0.03:
            g0 = g
            break
    if g0 is None:
        g = gt.get()
        result_line("dock_trial", ok=False, why="player_not_at_start_pose", gt=str(g), **base)
        return 2
    time.sleep(2.0)  # let the robot settle on its wheels
    p0 = pallet.pose if pallet else None

    pick_level = args.pick_level or ("2" if float(loc["height"]) > float(mission["floor_max_height"]) else "1")
    os.makedirs(RESULTS, exist_ok=True)
    log = os.path.join(RESULTS, "dock_%s_lat%+g_yaw%+g_%s.log" % (args.package, args.lat_mm, args.yaw_deg, args.tag or "run"))
    cmd = ["roslaunch", "amr_navigation", "test_dock_reverse.launch", "robot_profile:=mini",
           "package:=" + args.package, "pick_level:=" + pick_level, "skip_staging:=true", "stop_after_insert:=true"]
    t_start = time.monotonic()
    run = LaunchWatch(cmd, log)
    finished = run.done.wait(args.timeout)
    duration = time.monotonic() - t_start
    run.stop()
    time.sleep(1.0)

    g = gt.get()
    dock_yaw = float(loc["yaw"])
    tx, ty = compute_dock_target_pose(float(loc["x"]), float(loc["y"]), dock_yaw, float(mission["pallet_dock_offset"]))
    _, _, along, e_lat, e_yaw = reverse_line_command(g[0], g[1], g[2], tx, ty, math.radians(dock_yaw), 0.05)
    tip_lat = e_lat - float(mission["fork_tip"]) * math.sin(e_yaw)
    node_ok = "PALLET DOCK COMPLETE" in run.seen and "INSERT DONE" in run.seen
    pushed = "n/a"
    if pallet is not None and p0 is not None and pallet.pose is not None:
        pushed = math.hypot(pallet.pose[0] - p0[0], pallet.pose[1] - p0[1])
    ok = (finished and node_ok and abs(e_lat) <= args.clearance and abs(tip_lat) <= args.clearance
          and abs(math.degrees(e_yaw)) <= args.max_yaw_deg and abs(along) <= args.depth_tol
          and (pushed == "n/a" or pushed <= args.clearance))
    row = dict(base, start_x=sx, start_y=sy, start_yaw=syaw, pick_level=pick_level, finished=finished,
               node_ok=node_ok, retries=run.count("Entry check failed"), time_s=duration,
               lat_err_mm=e_lat * 1000.0, tip_lat_err_mm=tip_lat * 1000.0, yaw_err_deg=math.degrees(e_yaw),
               depth_err_mm=along * 1000.0,
               pallet_moved_mm=(pushed * 1000.0) if pushed != "n/a" else "n/a", ok=ok, log=os.path.basename(log))
    append_csv("dock_sweep.csv", row)
    result_line("dock_trial", **row)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
