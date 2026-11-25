#!/usr/bin/env python3
"""
Plan s7 test 3: the robot stands still in open space (nothing real within --near of the lidar, e.g. player
-startPose 1.0,0.0,0). From N scans of /scan (raw) and /scan_filtered:
  - raw self-hits: finite returns < --near and -inf ("closer than range_min") rays, with their angles grouped
    into sectors (the robot's own standoffs / mast / heatsink as the C1 sees them),
  - filtered: there must be NO finite return < --near (pass/fail),
  - blind arc: degrees of rays the filter masked (range_max + 1 from the angular filter, or NaN), and the
    remaining clear field.
  python3 scan_selfhit_check.py [--scans 20] [--near 0.25] [--tag noise0]
Prints RESULT lines, appends results/scan_selfhit.csv. Exit code 0 = pass.
"""
import argparse
import math
import sys

import rospy
from sensor_msgs.msg import LaserScan

from mini_sim_common import append_csv, result_line


def collect(topic, n, timeout):
    scans = []
    t_end = rospy.get_time() + timeout
    while len(scans) < n and not rospy.is_shutdown():
        remaining = t_end - rospy.get_time()
        if remaining <= 0:
            break
        try:
            scans.append(rospy.wait_for_message(topic, LaserScan, timeout=max(remaining, 0.1)))
        except rospy.ROSException:
            break
    return scans


def sectors(angles_deg, step_deg):
    """Group sorted angles into contiguous sectors [(start, end), ...] (deg)."""
    out = []
    for a in sorted(angles_deg):
        if out and a - out[-1][1] <= 1.5 * step_deg:
            out[-1][1] = a
        else:
            out.append([a, a])
    return [(round(s, 1), round(e, 1)) for s, e in out]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scans", type=int, default=20)
    ap.add_argument("--near", type=float, default=0.25)
    ap.add_argument("--timeout", type=float, default=30.0)
    ap.add_argument("--tag", default="")
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("mini_scan_selfhit_check", anonymous=True)

    raw, filt = collect("/scan", args.scans, args.timeout), collect("/scan_filtered", args.scans, args.timeout)
    if not raw or not filt:
        result_line("scan_selfhit", tag=args.tag, ok=False, why="no_scan(raw=%d,filtered=%d)" % (len(raw), len(filt)))
        return 1
    s0 = raw[0]
    step = math.degrees(s0.angle_increment)

    def angle(scan, i):
        return math.degrees(scan.angle_min + i * scan.angle_increment)

    self_angles = set()
    raw_hits = 0
    for s in raw:
        for i, r in enumerate(s.ranges):
            if (math.isfinite(r) and r < args.near) or r == float("-inf"):
                raw_hits += 1
                self_angles.add(round(angle(s, i), 2))
    filt_near = sum(1 for s in filt for r in s.ranges if math.isfinite(r) and r < args.near)
    f0 = filt[-1]
    masked = [i for i, r in enumerate(f0.ranges) if math.isnan(r) or (math.isfinite(r) and r > f0.range_max)]
    blind_deg = len(masked) * math.degrees(f0.angle_increment)
    rays = len(f0.ranges)
    clear_deg = (rays - len(masked)) * math.degrees(f0.angle_increment)
    masked_sectors = sectors([angle(f0, i) for i in masked], math.degrees(f0.angle_increment))
    ok = filt_near == 0

    append_csv("scan_selfhit.csv", dict(tag=args.tag, raw_scans=len(raw), filtered_scans=len(filt), rays=rays,
                                        angle_min_deg=math.degrees(s0.angle_min), step_deg=step,
                                        raw_selfhits_per_scan=raw_hits / float(len(raw)),
                                        raw_selfhit_sectors=str(sectors(self_angles, step)),
                                        filtered_near=filt_near, blind_arc_deg=blind_deg, clear_field_deg=clear_deg,
                                        masked_sectors=str(masked_sectors), ok=ok))
    result_line("scan_selfhit", tag=args.tag, ok=ok, rays=rays, raw_selfhits_per_scan=raw_hits / float(len(raw)),
                raw_selfhit_sectors=str(sectors(self_angles, step)).replace(" ", ""),
                filtered_near=filt_near, blind_arc_deg=blind_deg, clear_field_deg=clear_deg)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
