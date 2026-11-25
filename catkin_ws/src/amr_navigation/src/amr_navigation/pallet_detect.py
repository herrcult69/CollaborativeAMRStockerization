"""
Load-face pallet detection from a 2D laser scan.

The front lidar (~0.13 m) passes over the pallet blocks and hits the load box. The box front face
is a straight segment of known width centred on the pallet, so fitting a line to it gives the
pallet centre and heading in the scan's target frame (odom), independent of AMCL.
Pure functions only: any sensor that yields 2D points can feed detect_load_face().

Rack-leg detection (detect_rack_legs): with the lidar lowered under the bottom plank (~0.04 m), the scan hits
the two floor runners flanking the bay instead, which works for full and empty bays alike.
"""
import math

# Detector settings a mission may override with ROS params (~load_face/<k>, ~rack_legs/<k>, ~station_detect/<k>).
# Values equal the function defaults below (tests check this); robot profiles change them in a yaml.
# The load face width / face_offset come from the mission's existing ~load_width / ~load_face_offset.
LOAD_FACE_PARAMS = dict(min_gap=0.03, roi_lateral=0.30, roi_depth=0.20, max_rms=0.01, outlier=0.015, width_tol=0.05,
                        min_points=10)
RACK_LEG_PARAMS = dict(span=0.42, leg_width=0.08, leg_offset=0.19, min_gap=0.03, front_band=0.012, width_tol=0.03,
                       min_points=4, face_median=0.0)
STATION_PARAMS = dict(width=0.60, face_offset=0.40, outlier=0.015, max_rms=0.01)   # last two: detect_load_face
# How a mission combines repeated scans (~detect_agree/<k>, milestone2_mission.detect_pallet): scans taken, how many
# must detect, and how far a single scan's pose may lie from their mean (m / deg). Defaults = the old hardcoded values.
AGREE_PARAMS = dict(scans=5, min_found=3, max_spread=0.005, max_spread_yaw=1.0)


def detector_kwargs(get_param, prefix, defaults):
    """{name: float(get_param(prefix + name, default))} for keyword arguments of a detector."""
    return {k: float(get_param(prefix + k, v)) for k, v in defaults.items()}


def aggregate_detections(found, min_found=3, max_spread=0.005, max_spread_yaw=1.0):
    """
    Combine per-scan detections [(x, y, yaw_deg), ...] (robot standing still) into one pose.
    :return: ((x, y, yaw_deg) mean, None), or (None, reason) when fewer than min_found scans detected it or a
             single scan lies more than max_spread (m) / max_spread_yaw (deg) from the mean.
    """
    if len(found) < min_found:
        return None, "%d scans found it (need %d)" % (len(found), min_found)
    n = float(len(found))
    mx, my = sum(p[0] for p in found) / n, sum(p[1] for p in found) / n
    myaw = sum(p[2] for p in found) / n
    spread = max(math.hypot(p[0] - mx, p[1] - my) for p in found)
    spread_yaw = max(abs(p[2] - myaw) for p in found)
    if spread > max_spread or spread_yaw > max_spread_yaw:
        return None, "scans disagree (%.1f mm, %.2f deg)" % (spread * 1000.0, spread_yaw)
    return (mx, my, myaw), None


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, tx, ty, tyaw):
    """Laser ranges -> list of (x, y) in the frame where the laser sits at (tx, ty, tyaw rad)."""
    c, s = math.cos(tyaw), math.sin(tyaw)
    pts = []
    for i, r in enumerate(ranges):
        if not (range_min < r < range_max) or math.isinf(r) or math.isnan(r):
            continue
        a = angle_min + i * angle_increment
        lx, ly = r * math.cos(a), r * math.sin(a)
        pts.append((tx + c * lx - s * ly, ty + s * lx + c * ly))
    return pts


def _fit_line(pts):
    """Least-squares line through pts: (centroid, unit direction, rms perpendicular residual)."""
    n = float(len(pts))
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    ang = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    dx, dy = math.cos(ang), math.sin(ang)
    res = [-(p[0] - mx) * dy + (p[1] - my) * dx for p in pts]
    rms = math.sqrt(sum(r * r for r in res) / n)
    return (mx, my), (dx, dy), res, rms


def detect_load_face(points, exp_x, exp_y, exp_dock_yaw_deg, width=0.35, face_offset=0.15,
                     roi_lateral=0.30, roi_depth=0.20, width_tol=0.05, outlier=0.015, min_gap=0.03,
                     max_rms=0.01, max_offset=0.10, max_yaw_deg=5.0, min_points=10):
    """
    Find the load face of the pallet expected at (exp_x, exp_y), docked with heading exp_dock_yaw_deg
    (the robot heading while reversing in; it points from the pallet toward the robot at the stage).
    Neighbouring loads in the rack row lie on the same line; the face is split at gaps > min_gap
    (rays through a gap hit the rack behind and drop out) and the segment nearest the expectation is kept.

    :return: ((pallet_x, pallet_y, dock_yaw_deg), None) on success, or (None, reason) on failure.
    """
    ux, uy = math.cos(math.radians(exp_dock_yaw_deg)), math.sin(math.radians(exp_dock_yaw_deg))
    vx, vy = -uy, ux
    fx, fy = exp_x + face_offset * ux, exp_y + face_offset * uy  # expected face centre

    roi = [p for p in points
           if abs((p[0] - fx) * vx + (p[1] - fy) * vy) <= roi_lateral
           and abs((p[0] - fx) * ux + (p[1] - fy) * uy) <= roi_depth]
    if len(roi) < min_points:
        return None, "only %d scan points near the expected load face" % len(roi)

    # Seed on the median depth: the face holds most ROI points, while the side walls of neighbouring loads
    # (rays into the gaps) would pull a plain least-squares fit ~2 cm behind the face.
    depth = lambda p: (p[0] - fx) * ux + (p[1] - fy) * uy
    med = sorted(depth(p) for p in roi)[len(roi) // 2]
    pts = [p for p in roi if abs(depth(p) - med) <= 0.03]  # 0.03 m covers a 5 deg tilt across the ROI
    if len(pts) < min_points:
        return None, "only %d points at the load face depth" % len(pts)
    for _ in range(2):  # fit, drop points off the face (rack posts, background), refit
        _, _, res, _ = _fit_line(pts)
        kept = [p for p, r in zip(pts, res) if abs(r) <= outlier]
        if len(kept) < min_points:
            return None, "only %d points on a straight face" % len(kept)
        pts = kept

    # Split the line at gaps between neighbouring loads; keep the segment closest to the expected face
    (cx, cy), (dx, dy), _, _ = _fit_line(pts)
    pts = sorted(pts, key=lambda p: (p[0] - cx) * dx + (p[1] - cy) * dy)
    segments, seg = [], [pts[0]]
    for a, b in zip(pts, pts[1:]):
        if (b[0] - a[0]) * dx + (b[1] - a[1]) * dy > min_gap:
            segments.append(seg)
            seg = []
        seg.append(b)
    segments.append(seg)

    def seg_dist(s):
        mx, my = 0.5 * (s[0][0] + s[-1][0]), 0.5 * (s[0][1] + s[-1][1])
        return abs((mx - fx) * vx + (my - fy) * vy)

    pts = min(segments, key=seg_dist)
    if len(pts) < min_points:
        return None, "only %d points on the load face segment" % len(pts)
    (cx, cy), (dx, dy), _, rms = _fit_line(pts)
    if rms > max_rms:
        return None, "face not straight (rms %.1f mm)" % (rms * 1000.0)

    along = [(p[0] - cx) * dx + (p[1] - cy) * dy for p in pts]
    lo, hi = min(along), max(along)
    seen = hi - lo
    if abs(seen - width) > width_tol:
        return None, "face width %.3f m, expected %.3f m" % (seen, width)

    # Face normal pointing toward the robot side (same sense as the dock heading)
    nx, ny = -dy, dx
    if nx * ux + ny * uy < 0.0:
        nx, ny = -nx, -ny
    mid = 0.5 * (lo + hi)
    face_x, face_y = cx + mid * dx, cy + mid * dy
    px, py = face_x - face_offset * nx, face_y - face_offset * ny
    yaw_deg = math.degrees(math.atan2(ny, nx))

    off = math.hypot(px - exp_x, py - exp_y)
    lat = (px - exp_x) * vx + (py - exp_y) * vy    # + = left of the dock line, seen from the robot reversing in
    depth = (px - exp_x) * ux + (py - exp_y) * uy  # + = toward the robot (shallower)
    dyaw = (yaw_deg - exp_dock_yaw_deg + 180.0) % 360.0 - 180.0
    if off > max_offset or abs(dyaw) > max_yaw_deg:
        return None, "detected pallet %.3f m (lateral %+.3f, depth %+.3f) / %+.1f deg from expected" % (
            off, lat, depth, dyaw)
    return (px, py, exp_dock_yaw_deg + dyaw), None


def detect_station(points, exp_x, exp_y, exp_dock_yaw_deg, width=0.60, face_offset=0.40, max_offset=0.20, **kw):
    """
    Find the workbench (station) expected at (exp_x, exp_y): a solid box 0.80 m deep from the floor to 0.225 m,
    so the low lidar sees its aisle-side face as one straight segment 0.60 m wide, 0.40 m in front of the centre.
    AMCL is looser in the station room (7-10 cm seen) and workbenches stand 3 m apart, so a station may be up
    to 0.20 m from its expected pose (racks keep 0.10 m: their bays are 0.42 m apart).
    Same frame and return convention as detect_load_face().
    """
    # Keep the whole face in the window even when it sits max_offset to one side
    kw.setdefault("roi_lateral", 0.5 * width + max_offset + 0.05)
    return detect_load_face(points, exp_x, exp_y, exp_dock_yaw_deg, width=width, face_offset=face_offset,
                            max_offset=max_offset, **kw)


def detect_rack_legs(points, exp_x, exp_y, exp_dock_yaw_deg, span=0.42, leg_width=0.08, leg_offset=0.19,
                     roi_lateral=0.36, roi_depth=0.15, min_gap=0.03, front_band=0.012, width_tol=0.03,
                     span_tol=0.03, max_offset=0.10, max_yaw_deg=5.0, min_points=4, face_median=0.0):
    """
    Find the bay of the pallet expected at (exp_x, exp_y) from the two floor runners ("legs") flanking it
    (Rack-DetectReady2: 0.08 m wide, 0.42 m pitch, under the bottom plank). The laser scans below the plank,
    so the signature is the same whether the bay holds a pallet or is empty.
    leg_offset: runner front faces, measured from the pallet centre toward the aisle.
    face_median: 0 (default) takes each leg's face as the points within front_band of its frontmost point and
    averages them; with range noise that frontmost point is an outlier and the depth comes out biased toward the
    robot. 1 uses the median depth of the leg's points as the face and the median of the face points as its depth
    (robust; the mini rack's 30 mm posts under 1-2 cm noise, tools/mini_sim/detect_noise_eval.py).
    Same frame and return convention as detect_load_face().

    :return: ((pallet_x, pallet_y, dock_yaw_deg), None) on success, or (None, reason) on failure.
    """
    ux, uy = math.cos(math.radians(exp_dock_yaw_deg)), math.sin(math.radians(exp_dock_yaw_deg))
    vx, vy = -uy, ux
    fx, fy = exp_x + leg_offset * ux, exp_y + leg_offset * uy  # expected centre between the front faces
    lat = lambda p: (p[0] - fx) * vx + (p[1] - fy) * vy
    depth = lambda p: (p[0] - fx) * ux + (p[1] - fy) * uy     # + = toward the robot

    roi = sorted((p for p in points if abs(lat(p)) <= roi_lateral and abs(depth(p)) <= roi_depth), key=lat)
    if len(roi) < 2 * min_points:
        return None, "only %d scan points near the expected rack legs" % len(roi)

    # Rays through the bay throat pass under the plank and leave the ROI, so runners are split by lateral gaps
    clusters, cl = [], [roi[0]]
    for a, b in zip(roi, roi[1:]):
        if lat(b) - lat(a) > min_gap:
            clusters.append(cl)
            cl = []
        cl.append(b)
    clusters.append(cl)

    # Keep only each runner's front face: its 0.40 m long sides add points along the inner edge only
    legs = []
    def median(v):
        v = sorted(v)
        n = len(v)
        return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])

    for cl in clusters:
        if face_median:
            front = median([depth(p) for p in cl])
            face = [p for p in cl if abs(depth(p) - front) <= front_band]
        else:
            front = max(depth(p) for p in cl)
            face = [p for p in cl if depth(p) >= front - front_band]
        if len(face) < min_points:
            continue
        lo, hi = lat(face[0]), lat(face[-1])
        if abs((hi - lo) - leg_width) > width_tol:
            continue
        d = median([depth(p) for p in face]) if face_median else sum(depth(p) for p in face) / len(face)
        m = 0.5 * (lo + hi)
        legs.append((fx + m * vx + d * ux, fy + m * vy + d * uy, m))
    pairs = [(a, b) for i, a in enumerate(legs) for b in legs[i + 1:]
             if abs(math.hypot(b[0] - a[0], b[1] - a[1]) - span) <= span_tol]
    if not pairs:
        return None, "no leg pair %.2f m apart among %d leg candidates" % (span, len(legs))
    left, right = min(pairs, key=lambda ab: abs(ab[0][2] + ab[1][2]))  # pair centred closest to expected

    # Bay normal toward the aisle: perpendicular to the leg-to-leg line, same sense as the dock heading
    dx, dy = right[0] - left[0], right[1] - left[1]
    nx, ny = -dy, dx
    if nx * ux + ny * uy < 0.0:
        nx, ny = -nx, -ny
    n = math.hypot(nx, ny)
    nx, ny = nx / n, ny / n
    px = 0.5 * (left[0] + right[0]) - leg_offset * nx
    py = 0.5 * (left[1] + right[1]) - leg_offset * ny
    yaw_deg = math.degrees(math.atan2(ny, nx))

    off = math.hypot(px - exp_x, py - exp_y)
    dyaw = (yaw_deg - exp_dock_yaw_deg + 180.0) % 360.0 - 180.0
    if off > max_offset or abs(dyaw) > max_yaw_deg:
        return None, "detected bay %.3f m (lateral %+.3f, depth %+.3f) / %+.1f deg from expected" % (
            off, (px - exp_x) * vx + (py - exp_y) * vy, (px - exp_x) * ux + (py - exp_y) * uy, dyaw)
    return (px, py, exp_dock_yaw_deg + dyaw), None
