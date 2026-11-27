#!/usr/bin/env python3
"""
Diag brief (task diag-fork-amcl, R2), live in the container, robot standing still: does the scan placed at the
GT pose line up with the map?

Averages --scans /scan_filtered scans per beam, reads /ground_truth/odom (map frame, drive_center) and the AMCL
belief (TF map -> drive_center, = what navigation uses; /amcl_pose noted too), places the scan on /map at both
poses (drive_center -> laser from TF) and prints per pose the mean / p90 distance from each beam end to the
nearest occupied cell (edge: centre distance - half a cell). Beam runs > --off m off (>= 3 beams) are listed with
their map coordinates (scan at GT). --icp aligns the GT-placed scan to the map (point-to-occupied-cell ICP): the
offset it finds is the map error at that spot (~0 = map right). Saves results/diag_fork_amcl/<tag>.png (map,
both projections, clusters) and <tag>.json.

  python3 scan_map_overlay.py --tag g4_L1 [--scans 20] [--icp]
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results", "diag_fork_amcl")


# ---------- pure helpers (no ROS) ----------
def average_ranges(scans, rmin, rmax):
    """list of range lists -> per-beam mean of the valid readings (nan where none)."""
    a = np.array(scans, dtype=float)
    a[~np.isfinite(a) | (a < rmin) | (a >= rmax)] = np.nan
    with np.errstate(invalid="ignore"):
        cnt = np.sum(np.isfinite(a), axis=0)
        mean = np.nansum(np.nan_to_num(a, nan=0.0), axis=0) / np.maximum(cnt, 1)
    mean[cnt == 0] = np.nan
    return mean


def beam_points(ranges, angle_min, inc, laser_pose):
    """Beam ends in the map frame for a laser at laser_pose (x, y, yaw rad): (idx, pts Nx2)."""
    idx = np.nonzero(np.isfinite(ranges))[0]
    a = angle_min + idx * inc + laser_pose[2]
    r = ranges[idx]
    return idx, np.stack([laser_pose[0] + r * np.cos(a), laser_pose[1] + r * np.sin(a)], axis=1)


def compose(a, b):
    """2D pose composition a * b, poses (x, y, yaw rad)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


class GridMap:
    """Occupancy grid (row 0 = origin y) with the nearest occupied cell per cell (cv2 distance transform)."""

    def __init__(self, data, width, height, res, origin, occ=65):
        import cv2
        self.res, self.ox, self.oy, self.w, self.h = res, origin[0], origin[1], width, height
        g = np.array(data, dtype=np.int16).reshape(height, width)
        self.occ = g >= occ
        self.grid = g
        free = np.where(self.occ, 0, 255).astype(np.uint8)
        _, labels = cv2.distanceTransformWithLabels(free, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
        oy_, ox_ = np.nonzero(self.occ)                      # label k (1-based) = k-th zero pixel, row-major
        self.lab_xy = np.zeros((len(ox_) + 1, 2))
        self.lab_xy[1:, 0] = self.ox + (ox_ + 0.5) * res
        self.lab_xy[1:, 1] = self.oy + (oy_ + 0.5) * res
        self.labels = labels

    def nearest(self, pts):
        """(nearest occupied cell centres Nx2, edge distance N m); points off the map -> nan."""
        cx = np.floor((pts[:, 0] - self.ox) / self.res).astype(int)
        cy = np.floor((pts[:, 1] - self.oy) / self.res).astype(int)
        inside = (cx >= 0) & (cx < self.w) & (cy >= 0) & (cy < self.h)
        near = np.full(pts.shape, np.nan)
        near[inside] = self.lab_xy[self.labels[cy[inside], cx[inside]]]
        d = np.hypot(pts[:, 0] - near[:, 0], pts[:, 1] - near[:, 1]) - self.res / 2.0
        return near, np.maximum(d, 0.0)


def stats(d):
    d = d[np.isfinite(d)]
    if not len(d):
        return dict(n=0, mean=float("nan"), p90=float("nan"), frac_off=float("nan"))
    return dict(n=int(len(d)), mean=float(np.mean(d)), p90=float(np.percentile(d, 90)))


def clusters(idx, pts, d, off=0.03, gap=2, min_beams=3):
    """Runs of beams (index gap <= gap) with d > off: list of dicts (beams, centroid, mean / max d)."""
    out, run = [], []
    bad = [k for k in range(len(idx)) if np.isfinite(d[k]) and d[k] > off]
    for k in bad:
        if run and idx[k] - idx[run[-1]] > gap:
            out.append(run)
            run = []
        run.append(k)
    if run:
        out.append(run)
    res = []
    for r in out:
        if len(r) < min_beams:
            continue
        p = pts[r]
        res.append(dict(beams=len(r), first=int(idx[r[0]]), last=int(idx[r[-1]]), x=float(p[:, 0].mean()),
                        y=float(p[:, 1].mean()), mean_mm=float(d[r].mean() * 1000), max_mm=float(d[r].max() * 1000)))
    return res


def icp(gm, pts, origin, iters=30, reject=0.10):
    """Rigid transform moving pts onto the occupied cells, reported as the shift of `origin` (the robot):
    (dx, dy, dyaw rad, moved pts)."""
    Rt, tt = np.eye(2), np.zeros(2)
    cur = pts.copy()
    for _ in range(iters):
        near, d = gm.nearest(cur)
        m = np.isfinite(d) & (d < reject)
        if m.sum() < 10:
            break
        a, b = cur[m], near[m]
        ca, cb = a.mean(axis=0), b.mean(axis=0)
        H = (a - ca).T @ (b - cb)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        R = np.array([[math.cos(dth), -math.sin(dth)], [math.sin(dth), math.cos(dth)]])
        t = cb - R @ ca
        cur = cur @ R.T + t
        Rt, tt = R @ Rt, R @ tt + t
        if abs(dth) < 1e-6 and np.hypot(*t) < 1e-6:
            break
    o = np.array(origin[:2])
    shift = Rt @ o + tt - o
    return float(shift[0]), float(shift[1]), math.atan2(Rt[1, 0], Rt[0, 0]), cur


def save_png(path, gm, gt_pts, am_pts, gt_pose, am_pose, cl, title, margin=0.8):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    xs = np.concatenate([gt_pts[:, 0], am_pts[:, 0], [gt_pose[0]]])
    ys = np.concatenate([gt_pts[:, 1], am_pts[:, 1], [gt_pose[1]]])
    x0, x1 = max(gm.ox, xs.min() - margin), min(gm.ox + gm.w * gm.res, xs.max() + margin)
    y0, y1 = max(gm.oy, ys.min() - margin), min(gm.oy + gm.h * gm.res, ys.max() + margin)
    fig, ax = plt.subplots(figsize=(12, 7), dpi=110)
    img = np.where(gm.occ, 0.0, np.where(gm.grid < 0, 0.75, 1.0))
    ax.imshow(img, cmap="gray", vmin=0, vmax=1, origin="lower", interpolation="nearest",
              extent=[gm.ox, gm.ox + gm.w * gm.res, gm.oy, gm.oy + gm.h * gm.res])
    ax.plot(gt_pts[:, 0], gt_pts[:, 1], ".", ms=3, color="tab:green", label="scan at GT")
    ax.plot(am_pts[:, 0], am_pts[:, 1], ".", ms=3, color="tab:red", alpha=0.7, label="scan at AMCL")
    for p, c in ((gt_pose, "tab:green"), (am_pose, "tab:red")):
        ax.arrow(p[0], p[1], 0.15 * math.cos(p[2]), 0.15 * math.sin(p[2]), width=0.01, color=c)
    for k, c in enumerate(cl):
        ax.add_patch(plt.Circle((c["x"], c["y"]), 0.08, fill=False, color="tab:orange", lw=1.5))
        ax.text(c["x"] + 0.09, c["y"], "C%d %.0f mm" % (k + 1, c["mean_mm"]), color="tab:orange", fontsize=8)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_title(title, fontsize=9)
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


# ---------- live ----------
def main():
    import rospy
    import tf2_ros
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import LaserScan
    from mini_sim_common import quat_yaw, result_line

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--scans", type=int, default=20)
    ap.add_argument("--topic", default="/scan_filtered")
    ap.add_argument("--off", type=float, default=0.03, help="beam counted off the map beyond this (m)")
    ap.add_argument("--icp", action="store_true")
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("mini_scan_map_overlay", anonymous=True)
    os.makedirs(OUT, exist_ok=True)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf)

    m = rospy.wait_for_message("/map", OccupancyGrid, timeout=10.0)
    gm = GridMap(m.data, m.info.width, m.info.height, m.info.resolution,
                 (m.info.origin.position.x, m.info.origin.position.y))
    msgs = [rospy.wait_for_message(args.topic, LaserScan, timeout=3.0) for _ in range(args.scans)]
    gt_msg = rospy.wait_for_message("/ground_truth/odom", Odometry, timeout=3.0)
    try:
        amcl_msg = rospy.wait_for_message("/amcl_pose", PoseWithCovarianceStamped, timeout=1.0)
    except rospy.ROSException:
        amcl_msg = None
    last = msgs[-1]
    t_l = buf.lookup_transform("drive_center", last.header.frame_id, rospy.Time(0), rospy.Duration(2.0))
    lz = (t_l.transform.translation.x, t_l.transform.translation.y, quat_yaw(t_l.transform.rotation))
    t_m = buf.lookup_transform("map", "drive_center", rospy.Time(0), rospy.Duration(2.0))
    am = (t_m.transform.translation.x, t_m.transform.translation.y, quat_yaw(t_m.transform.rotation))
    p = gt_msg.pose.pose
    gt = (p.position.x, p.position.y, quat_yaw(p.orientation))
    ap_pose = None
    if amcl_msg is not None:
        q = amcl_msg.pose.pose
        ap_pose = (q.position.x, q.position.y, quat_yaw(q.orientation))

    ranges = average_ranges([s.ranges for s in msgs], last.range_min, last.range_max)
    idx, gt_pts = beam_points(ranges, last.angle_min, last.angle_increment, compose(gt, lz))
    _, am_pts = beam_points(ranges, last.angle_min, last.angle_increment, compose(am, lz))
    _, d_gt = gm.nearest(gt_pts)
    _, d_am = gm.nearest(am_pts)
    s_gt, s_am = stats(d_gt), stats(d_am)
    cl = clusters(idx, gt_pts, d_gt, off=args.off)
    cl_am = clusters(idx, am_pts, d_am, off=args.off)
    err = dict(dx=am[0] - gt[0], dy=am[1] - gt[1], dyaw=math.degrees(math.atan2(math.sin(am[2] - gt[2]),
                                                                                  math.cos(am[2] - gt[2]))))
    rec = dict(tag=args.tag, stamp=last.header.stamp.to_sec(), gt=gt, amcl_tf=am, amcl_pose=ap_pose,
               amcl_err_mm=math.hypot(err["dx"], err["dy"]) * 1000, amcl_err=err, laser=lz,
               beams=len(idx), at_gt=s_gt, at_amcl=s_am, clusters_gt=cl, clusters_amcl=cl_am)
    if args.icp:
        dx, dy, dth, cur = icp(gm, gt_pts, gt)
        _, d_icp = gm.nearest(cur)
        rec["icp"] = dict(dx_mm=dx * 1000, dy_mm=dy * 1000, dyaw_deg=math.degrees(dth), after=stats(d_icp))
    title = ("%s  GT (%.3f, %.3f, %.1f)  AMCL err %.0f mm %+.2f deg | mean/p90 mm: GT %.1f/%.1f  AMCL %.1f/%.1f"
             % (args.tag, gt[0], gt[1], math.degrees(gt[2]), rec["amcl_err_mm"], err["dyaw"],
                s_gt["mean"] * 1000, s_gt["p90"] * 1000, s_am["mean"] * 1000, s_am["p90"] * 1000))
    png = os.path.join(OUT, args.tag + ".png")
    save_png(png, gm, gt_pts, am_pts, gt, am, cl, title)
    with open(os.path.join(OUT, args.tag + ".json"), "w") as f:
        json.dump(rec, f, indent=1)
    for k, c in enumerate(cl):
        print("cluster C%d (scan at GT): %d beams [%d..%d] at map (%.3f, %.3f), mean %.0f mm, max %.0f mm"
              % (k + 1, c["beams"], c["first"], c["last"], c["x"], c["y"], c["mean_mm"], c["max_mm"]))
    fields = dict(tag=args.tag, gt_x=gt[0], gt_y=gt[1], gt_yaw=math.degrees(gt[2]), amcl_err_mm=rec["amcl_err_mm"],
                  amcl_dx_mm=err["dx"] * 1000, amcl_dy_mm=err["dy"] * 1000, amcl_dyaw=err["dyaw"], beams=len(idx),
                  gt_mean_mm=s_gt["mean"] * 1000, gt_p90_mm=s_gt["p90"] * 1000, amcl_mean_mm=s_am["mean"] * 1000,
                  amcl_p90_mm=s_am["p90"] * 1000, clusters_gt=len(cl), clusters_amcl=len(cl_am))
    if args.icp:
        fields.update(icp_dx_mm=rec["icp"]["dx_mm"], icp_dy_mm=rec["icp"]["dy_mm"], icp_dyaw=rec["icp"]["dyaw_deg"],
                      icp_mean_mm=rec["icp"]["after"]["mean"] * 1000)
    fields["png"] = os.path.relpath(png, HERE)
    result_line("scan_map_overlay", **fields)
    return 0


if __name__ == "__main__":
    sys.exit(main())
