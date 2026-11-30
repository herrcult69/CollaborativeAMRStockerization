"""
2D scan-to-scan matching (point-to-line ICP), pure Python.

Used to measure how far odometry drifted in yaw over an in-place turn: points seen before the turn and points
seen after it, both expressed in odom, should coincide; the rigid transform that maps the "after" points onto the
"before" points is the odometry error of the turn (ROS brief #7). Only the parts of the scene both scans see
(for a 180 deg turn with a 212 deg front field: two wedges at the sides) take part; the matching distance trims
the rest. Pure functions: a grid hash gives the nearest neighbours, no numpy / scipy.
"""
import math

# Mission params (~turn_match/<k>): defaults used when a robot profile enables the turn correction.
# scans: averaged per beam while standing (1 cm range noise / sqrt(20) ~ 2 mm, which the line normals need).
# Tuned on 8 live mini-sim 90 deg turn halves at the tier-2 rack stage (brief #7: |residual| <= 0.31 deg, rms 0.13;
# 130-155 point pairs from ~300 beams). The mission turns 180 deg in two matched halves (turn_matched).
TURN_MATCH_PARAMS = dict(scans=20, max_dist=0.08, final_dist=0.03, iters=30, min_pairs=40, max_rms=0.02,
                         normal_radius=0.10, max_corr_deg=3.0)


def average_ranges(scans, min_valid=0.5):
    """Per-beam mean of several equal-length range lists (robot standing still); NaN where under min_valid of the
    scans gave a finite range."""
    out = []
    n = len(scans)
    for beam in zip(*scans):
        vals = [r for r in beam if math.isfinite(r)]
        out.append(sum(vals) / len(vals) if vals and len(vals) >= min_valid * n else float("nan"))
    return out


def turn_correction(before, after, pivot, max_dist=0.08, final_dist=0.03, iters=30, min_pairs=40, max_rms=0.02,
                    normal_radius=0.10, max_corr_deg=3.0, scans=None):
    """
    Odometry yaw error of an in-place turn from points (odom frame) seen before and after it.
    Rigid point-to-line ICP of after -> before; only its rotation is kept, applied about pivot (the robot's odom
    position after the turn): an in-place turn hardly drifts in translation, while along a corridor the ICP
    translation is weakly constrained.
    :return: (transform mapping post-turn odom coordinates to pre-turn ones, n_pairs, rms, why) - transform None
             with why if the match is not trusted.
    """
    t, n, rms = icp_2d(after, before, max_dist=max_dist, final_dist=final_dist, iters=int(iters),
                       min_pairs=int(min_pairs), normal_radius=normal_radius)
    if t is None:
        return None, n, rms, "too few matched points (%d)" % n
    if rms > max_rms:
        return None, n, rms, "match rms %.1f mm > %.1f mm" % (rms * 1000.0, max_rms * 1000.0)
    th = t[2]
    if abs(math.degrees(th)) > max_corr_deg:
        return None, n, rms, "correction %.2f deg > %.1f deg" % (math.degrees(th), max_corr_deg)
    c, s = math.cos(th), math.sin(th)
    return (pivot[0] - c * pivot[0] + s * pivot[1], pivot[1] - s * pivot[0] - c * pivot[1], th), n, rms, ""


def transform_points(pts, dx, dy, dth):
    """Rotate pts by dth about the origin, then translate by (dx, dy)."""
    c, s = math.cos(dth), math.sin(dth)
    return [(dx + c * x - s * y, dy + s * x + c * y) for x, y in pts]


def compose(a, b):
    """a after b, both (dx, dy, dth): p -> a(b(p))."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def invert(t):
    c, s = math.cos(t[2]), math.sin(t[2])
    return (-(c * t[0] + s * t[1]), -(-s * t[0] + c * t[1]), -t[2])


def apply_to_pose(t, x, y, yaw_deg):
    """Map a pose (x, y, yaw deg) through the rigid transform t."""
    (px, py), = transform_points([(x, y)], *t)
    return px, py, yaw_deg + math.degrees(t[2])


class _Grid:
    def __init__(self, pts, cell):
        self.cell = cell
        self.cells = {}
        for p in pts:
            self.cells.setdefault((int(math.floor(p[0] / cell)), int(math.floor(p[1] / cell))), []).append(p)

    def nearest(self, q, max_dist):
        cx, cy = int(math.floor(q[0] / self.cell)), int(math.floor(q[1] / self.cell))
        reach = int(math.ceil(max_dist / self.cell))
        best, best_d2 = None, max_dist * max_dist
        for ix in range(cx - reach, cx + reach + 1):
            for iy in range(cy - reach, cy + reach + 1):
                for p in self.cells.get((ix, iy), ()):
                    d2 = (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2
                    if d2 <= best_d2:
                        best, best_d2 = p, d2
        return best, best_d2


def _normals(pts, grid, radius):
    """Unit normal of the local line fit (PCA over neighbours within radius) per point, or None if too few."""
    out = []
    r2 = radius * radius
    reach = int(math.ceil(radius / grid.cell))
    for q in pts:
        cx, cy = int(math.floor(q[0] / grid.cell)), int(math.floor(q[1] / grid.cell))
        nb = [p for ix in range(cx - reach, cx + reach + 1) for iy in range(cy - reach, cy + reach + 1)
              for p in grid.cells.get((ix, iy), ()) if (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 <= r2]
        if len(nb) < 5:
            out.append(None)
            continue
        n = float(len(nb))
        mx = sum(p[0] for p in nb) / n
        my = sum(p[1] for p in nb) / n
        sxx = sum((p[0] - mx) ** 2 for p in nb)
        syy = sum((p[1] - my) ** 2 for p in nb)
        sxy = sum((p[0] - mx) * (p[1] - my) for p in nb)
        ang = 0.5 * math.atan2(2.0 * sxy, sxx - syy)     # line direction
        out.append((-math.sin(ang), math.cos(ang)))
    return out


def _solve3(a, b):
    """Solve the 3x3 system a x = b (Gaussian elimination, partial pivoting); None if singular."""
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for c in range(3):
        piv = max(range(c, 3), key=lambda r: abs(m[r][c]))
        if abs(m[piv][c]) < 1e-12:
            return None
        m[c], m[piv] = m[piv], m[c]
        for r in range(3):
            if r != c:
                f = m[r][c] / m[c][c]
                for k in range(c, 4):
                    m[r][k] -= f * m[c][k]
    return [m[i][3] / m[i][i] for i in range(3)]


def icp_2d(src, dst, guess=(0.0, 0.0, 0.0), max_dist=0.10, final_dist=0.03, iters=30, min_pairs=30,
           normal_radius=0.05, pivot=None):
    """
    Rigid transform (dx, dy, dth) that maps src points onto dst points: point-to-line ICP (each moved src point is
    pulled onto the local line through its nearest dst point, so straight walls constrain the rotation and do not
    pin points along themselves). The matching distance shrinks from max_dist to final_dist over the first half of
    the iterations. pivot=(x, y): solve only a rotation about that point (an in-place turn; along a corridor the
    translation would be weakly constrained and soak up error).
    :return: (transform, n_pairs, rms) with rms = point-to-line residual over the final pairs, or
             (None, n_pairs, None) if too few pairs.
    """
    grid = _Grid(dst, max(final_dist, 0.02))
    normals = dict(zip(dst, _normals(dst, grid, normal_radius)))
    t = tuple(guess)

    def pair_up(dist):
        out = []
        for q in transform_points(src, *t):
            p, _ = grid.nearest(q, dist)
            if p is not None and normals.get(p) is not None:
                out.append((q, p, normals[p]))
        return out

    for k in range(iters):
        frac = min(1.0, k / max(1.0, iters / 2.0))
        pairs = pair_up(max_dist + (final_dist - max_dist) * frac)
        if len(pairs) < min_pairs:
            return None, len(pairs), None
        # linearised step about the moved points' centroid: r = n . (q + [dx - th*(qy-cy), dy + th*(qx-cx)] - p)
        if pivot is not None:
            num = den = 0.0
            for q, p, n in pairs:
                j = -(q[1] - pivot[1]) * n[0] + (q[0] - pivot[0]) * n[1]
                num -= j * (n[0] * (q[0] - p[0]) + n[1] * (q[1] - p[1]))
                den += j * j
            if den < 1e-12:
                return None, len(pairs), None
            th = num / den
            c, s = math.cos(th), math.sin(th)
            t = compose((pivot[0] - c * pivot[0] + s * pivot[1], pivot[1] - s * pivot[0] - c * pivot[1], th), t)
            if k >= iters / 2.0 and abs(th) < 1e-7:
                break
            continue
        cx = sum(q[0] for q, _, _ in pairs) / len(pairs)
        cy = sum(q[1] for q, _, _ in pairs) / len(pairs)
        ata = [[0.0] * 3 for _ in range(3)]
        atb = [0.0] * 3
        for q, p, n in pairs:
            j = (n[0], n[1], -(q[1] - cy) * n[0] + (q[0] - cx) * n[1])
            r = n[0] * (q[0] - p[0]) + n[1] * (q[1] - p[1])
            for a in range(3):
                atb[a] -= j[a] * r
                for b in range(3):
                    ata[a][b] += j[a] * j[b]
        # light damping: a direction the scene does not constrain (along a corridor) stays put instead of singular
        lam = 1e-3 * (ata[0][0] + ata[1][1] + ata[2][2]) / 3.0 + 1e-12
        for a in range(3):
            ata[a][a] += lam
        x = _solve3(ata, atb)
        if x is None:
            return None, len(pairs), None
        # step = rotate by x[2] about (cx, cy), then translate by (x[0], x[1])
        c, s = math.cos(x[2]), math.sin(x[2])
        step = (cx - c * cx + s * cy + x[0], cy - s * cx - c * cy + x[1], x[2])
        t = compose(step, t)
        if k >= iters / 2.0 and abs(x[2]) < 1e-7 and math.hypot(x[0], x[1]) < 1e-7:
            break
    pairs = pair_up(final_dist)
    if len(pairs) < min_pairs:
        return None, len(pairs), None
    res = [(n[0] * (q[0] - p[0]) + n[1] * (q[1] - p[1])) ** 2 for q, p, n in pairs]
    return t, len(pairs), math.sqrt(sum(res) / len(res))


# Task station-lineup 2b fallback B: scan-to-map ICP of the AMCL map->odom snapshot (mini: ~station_map_icp).
# max_corr / max_corr_deg: a bigger correction is not trusted (AMCL around the station is 1-11 cm off, 2a).
# scans: averaged per beam while standing; radius: map surface points used around the robot (m).
MAP_ICP_PARAMS = dict(scans=20, radius=2.5, max_dist=0.10, final_dist=0.03, iters=30, min_pairs=60, max_rms=0.015,
                      normal_radius=0.06, max_corr=0.15, max_corr_deg=3.0)


def occupancy_face_points(data, width, height, resolution, origin, center, radius, occupied=65):
    """Map-frame points on the faces of occupied cells (nav_msgs/OccupancyGrid row-major data, origin (x, y), no
    origin yaw) within radius of center: one point per occupied cell side that borders a free cell (0 <= v < occupied),
    at the side's middle. Cell centres would sit half a cell (12.5 mm at 0.025 m) behind the surface the laser sees."""
    ox, oy = origin
    cx, cy = center
    i0 = max(0, int((cx - radius - ox) / resolution) - 1)
    i1 = min(width - 1, int((cx + radius - ox) / resolution) + 1)
    j0 = max(0, int((cy - radius - oy) / resolution) - 1)
    j1 = min(height - 1, int((cy + radius - oy) / resolution) + 1)
    h = 0.5 * resolution

    def free(i, j):
        if not (0 <= i < width and 0 <= j < height):
            return False
        v = data[j * width + i]
        return 0 <= v < occupied

    out = []
    for j in range(j0, j1 + 1):
        for i in range(i0, i1 + 1):
            if data[j * width + i] < occupied:
                continue
            x, y = ox + (i + 0.5) * resolution, oy + (j + 0.5) * resolution
            if math.hypot(x - cx, y - cy) > radius:
                continue
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                if free(i + di, j + dj):
                    out.append((x + di * h, y + dj * h))
    return out


def map_correction(odom_pts, odom_from_map, faces, max_dist=0.10, final_dist=0.03, iters=30,
                   min_pairs=60, max_rms=0.015, normal_radius=0.06, max_corr=0.15, max_corr_deg=3.0):
    """
    Correct a frozen odom<-map transform (dx, dy, dth: map point -> odom, as map_pose_to_odom uses) with one ICP of
    the scan (odom points, robot standing) onto map surface points (occupancy_face_points).
    :return: (corrected odom<-map, correction in map (dx, dy, dth) or None, n_pairs, rms, why) - the input
             transform unchanged with why when the match is not trusted.
    """
    to_map = invert(odom_from_map)
    src = transform_points(odom_pts, *to_map)
    t, n, rms = icp_2d(src, faces, max_dist=max_dist, final_dist=final_dist, iters=int(iters),
                       min_pairs=int(min_pairs), normal_radius=normal_radius)
    if t is None:
        return odom_from_map, None, n, rms, "too few matched points (%d)" % n
    if rms > max_rms:
        return odom_from_map, None, n, rms, "match rms %.1f mm > %.1f mm" % (rms * 1000.0, max_rms * 1000.0)
    if math.hypot(t[0], t[1]) > max_corr or abs(math.degrees(t[2])) > max_corr_deg:
        return odom_from_map, None, n, rms, "correction %.0f mm / %.2f deg too big" % (
            1000.0 * math.hypot(t[0], t[1]), math.degrees(t[2]))
    # true map point = t(to_map(odom point)) -> corrected odom<-map = inverse of that
    return invert(compose(t, to_map)), t, n, rms, ""
