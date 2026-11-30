"""
Dedicated AMR Pallet Docking & Insertion Module.

Performs constrained straight-line docking maneuvers (reverse insertion and forward extraction)
into pallet pockets with active heading stabilization and ZERO in-place spinning.
"""
import math
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from amr_navigation.move_to_point import normalize_angle, deg_to_rad


def compute_dock_target_pose(pallet_x, pallet_y, dock_yaw_deg, dock_offset):
    """
    drive_center stop pose for docking at an object (pallet or station) centred at (pallet_x, pallet_y).
    Forks are mounted on the robot's rear (-X axis); /odom tracks drive_center (X = -0.10 m from base_link).
    The robot reverses in along dock_yaw_deg and stops dock_offset in front of the object centre:

        target_x = pallet_x + dock_offset * cos(yaw)
        target_y = pallet_y + dock_offset * sin(yaw)

    dock_offset (Milestone_3, measured on odom ground truth):
      - pallet_dock_offset  0.342 m: forks ~85-90% into the StandardPallet pocket
      - station_dock_offset 0.54 m : pallet centred over the Workbench deck

    :param pallet_x: Object centre X (meters), e.g. a package or station from config/locations_*.yaml
    :param pallet_y: Object centre Y (meters)
    :param dock_yaw_deg: Robot orientation during reverse docking in degrees (e.g. 270.0)
    :param dock_offset: Distance from the object centre to drive_center when docked (meters)
    :return: (target_drive_x, target_drive_y)
    """
    yaw_rad = deg_to_rad(dock_yaw_deg)
    tx = float(pallet_x) + float(dock_offset) * math.cos(yaw_rad)
    ty = float(pallet_y) + float(dock_offset) * math.sin(yaw_rad)
    return tx, ty


# Backward compatibility alias
compute_dock_base_pose = compute_dock_target_pose


def compute_prestage_pose(stage_x, stage_y, dock_yaw_deg, approach=0.6):
    """
    move_base goal handed over to MoveToPoint: `approach` m further along the dock heading,
    nose turned back toward the stage, so MoveToPoint only drives straight then turns once.
    :return: (x, y, yaw_deg)
    """
    yaw_rad = deg_to_rad(dock_yaw_deg)
    return (float(stage_x) + approach * math.cos(yaw_rad),
            float(stage_y) + approach * math.sin(yaw_rad),
            (float(dock_yaw_deg) + 180.0) % 360.0)


def map_pose_to_odom(x, y, yaw_deg, dx, dy, dth):
    """
    Express a map-frame pose in odom using a frozen odom<-map transform
    (translation dx, dy and rotation dth in radians, as returned by lookup_transform("odom", "map")).
    :return: (x, y, yaw_deg) in odom
    """
    c, s = math.cos(dth), math.sin(dth)
    return dx + c * x - s * y, dy + s * x + c * y, float(yaw_deg) + math.degrees(dth)


# Dock / undock path settings sized for the full-size XStack. Missions read them as private params (~<name>);
# the defaults are the values the mission scripts used to hardcode. config/mission_mini.yaml overrides them.
DOCK_PATH_DEFAULTS = dict(
    dock_pos_tolerance=0.04,   # dock_reverse arrival tolerance (m)
    entry_lat_tol=0.008,       # dock_reverse entry / final lateral limit (m), below the fork-to-block clearance
    entry_along=0.50,          # remaining travel (m) at which the entry check runs (just before the tips reach the pocket)
    fork_tip=0.54,             # drive_center -> fork tips (m)
    undock_speed=0.10,         # forward extraction speed (m/s)
    undock_tolerance=0.05,     # extraction arrival tolerance (m)
    stage_tolerance=0.05,      # MoveToPoint tolerance at the staging poses (m)
    entry_lift_speed=0.06,     # lift speed to the pocket entry height (m/s)
    fine_lift_speed=0.04,      # lift speed for pick / deposit moves at the rack or station (m/s)
    handover_radius=0.50,      # move_base -> MoveToPoint handover distance to the pre-stage goal (m)
    lat_gain=2.5,              # dock_reverse line controller: tilt = atan(lat_gain * lateral error)
    pre_align_tol=0.0,         # dock_reverse pre-align: lateral offset (m) above which it first drives forward
                               # along the dock line to line up (0 = off)
    pre_align_yaw=2.0,         # pre-align also when the heading is this far off the line (deg)
    pre_align_max=0.30,        # forward travel limit of the pre-align (m)
    dock_max_tilt=10.0,        # reverse line controller tilt clamp (deg)
    lat_gain_inner=-1.0,       # lat_gain once the entry check passed (tips at the pocket); < 0 = keep lat_gain
    pre_align_speed=-1.0,      # forward speed of the pre-align / bounded pull-out (m/s); <= 0 = undock_speed
    bound_pre_stage=0.0,       # 1 = no forward move in dock_reverse past the pre-stage point (standoff + approach
                               # from the dock target); 0 = off (pre_align_max bound, pull-out to the start pose)
    pre_align_stop=-1.0,       # pre-align stops once lateral <= this (m); < 0 = pre_align_tol / 2
    pre_align_need=0.0,        # 1 = cap the pre-align travel at the need: |lateral| / tan(PRE_ALIGN_TILT) + margin
    undock_dist=0.0,           # undock this far (m) from the dock target along the line; 0 = back to the stage pose
    retry_runway=0.0,          # bounded retry pull-out goes only to along entry_along + this (m); 0 = to the reverse start
    station_pre_align_tol=-1.0,  # station dock only: pre_align_tol for it; < 0 = the shared pre_align_tol
    station_entry_lat_tol=-1.0,  # station dock only: entry_lat_tol for it; < 0 = the shared entry_lat_tol
)

PRE_ALIGN_TILT = math.radians(10.0)   # tilt clamp of the forward pre-align (not inside the pallet, so no fork limit)
FORWARD_LIMIT_MARGIN = 0.02           # forward moves stop this far (m) before dock_reverse's forward_limit
PRE_ALIGN_NEED_MARGIN = 0.03          # pre_align_need: travel cap = |lateral| / tan(PRE_ALIGN_TILT) + this (m)


def pre_stage_limit(standoff, approach, on):
    """dock_reverse forward_limit: the pre-stage point's distance from the dock target (standoff + approach), 0 = off."""
    return float(standoff) + float(approach) if float(on) > 0.0 else 0.0


def dock_path_params(get_param):
    """{name: float(get_param("~" + name, default))} for DOCK_PATH_DEFAULTS."""
    return {k: float(get_param("~" + k, v)) for k, v in DOCK_PATH_DEFAULTS.items()}


def reverse_line_command(x, y, yaw, tx, ty, line_yaw, v_max, k_lat=2.5, max_tilt=math.radians(10.0)):
    """
    Control law for reversing onto the pallet axis: the line through (tx, ty) along line_yaw.

    Reversing gives d(e_lat)/dt = v * sin(e_yaw) with v < 0, so a small tilt of
    atan(k_lat * e_lat) toward the offset side brings drive_center back onto the axis;
    the tilt itself vanishes as e_lat -> 0, leaving the robot straight.

    :return: (v, w, along, e_lat, e_yaw); along > 0 while the target is still behind the robot,
             e_lat > 0 when drive_center is left of the axis (seen facing line_yaw).
    """
    ux, uy = math.cos(line_yaw), math.sin(line_yaw)
    rx, ry = x - tx, y - ty
    along = rx * ux + ry * uy
    e_lat = -rx * uy + ry * ux
    e_yaw = normalize_angle(yaw - line_yaw)
    yaw_des = max(-max_tilt, min(max_tilt, math.atan(k_lat * e_lat)))
    # Minimum creep of 0.07 m/s breaks Unity wheel stiction cleanly
    v = -min(v_max, max(0.07, 0.70 * abs(along)))
    # Tight clamp so the robot cannot swing the forks sideways
    w = max(-0.18, min(0.18, 1.6 * (yaw_des - e_yaw)))
    return v, w, along, e_lat, e_yaw


def pre_align_command(x, y, yaw, tx, ty, line_yaw, v, k_lat, max_tilt=PRE_ALIGN_TILT):
    """
    Forward line-following onto the same axis as reverse_line_command (driving away from the target, facing
    line_yaw): d(e_lat)/dt = v * sin(e_yaw) with v > 0, so the tilt is away from the offset side.
    :return: (v, w, e_lat, e_yaw)
    """
    ux, uy = math.cos(line_yaw), math.sin(line_yaw)
    e_lat = -(x - tx) * uy + (y - ty) * ux
    e_yaw = normalize_angle(yaw - line_yaw)
    yaw_des = -max(-max_tilt, min(max_tilt, math.atan(k_lat * e_lat)))
    w = max(-0.18, min(0.18, 1.6 * (yaw_des - e_yaw)))
    return abs(v), w, e_lat, e_yaw


class ProgressWatch:
    """
    Stall detector for a docking approach: stalled once the remaining distance has not dropped by
    `step` (m) for `timeout` (s), e.g. the robot is pushing against the station or a pallet block.
    """

    def __init__(self, timeout=1.5, step=0.005):
        self.timeout = float(timeout)
        self.step = float(step)
        self.reset(0.0)

    def reset(self, now):
        self.best = float("inf")
        self.since = float(now)

    def stalled(self, remaining, now):
        if remaining < self.best - self.step:
            self.best, self.since = remaining, float(now)
        return now - self.since > self.timeout


class PalletDockingController:
    """
    Precision Pallet Docking Controller.
    Designed for fork insertion into pallets where chassis rotation must be strictly prevented.
    """

    def __init__(self, default_dock_speed=0.08, default_tolerance=0.03):
        self.default_dock_speed = float(rospy.get_param("~dock_speed", default_dock_speed))
        self.default_tolerance = float(rospy.get_param("~dock_pos_tolerance", default_tolerance))
        self.receipt_timeout = float(rospy.get_param("~receipt_timeout", 1.5))
        self.clock_skew_tolerance = float(rospy.get_param("~clock_skew_tolerance", 1.0))

        self.lock = threading.Lock()
        self.sample = None

        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.sub = rospy.Subscriber("/odom", Odometry, self.on_odom, queue_size=1)
        rospy.on_shutdown(self.stop)

    def on_odom(self, msg):
        if msg.header.frame_id != "odom" or msg.child_frame_id not in ("base_footprint", "base_link", "drive_center"):
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        values = [p.x, p.y, q.x, q.y, q.z, q.w]
        if not all(math.isfinite(v) for v in values):
            return

        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if norm < 1e-6:
            return

        x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

        with self.lock:
            self.sample = (p.x, p.y, yaw, time.monotonic(), msg.header.stamp.to_sec())

    def stop(self):
        cmd = Twist()
        self.pub.publish(cmd)

    def dock_reverse(self, target_x, target_y, dock_yaw=None, speed=None, pos_tolerance=None, label="Pallet Insertion", fork_offset=0.0,
                     entry_lat_tol=None, entry_along=0.50, fork_tip=0.54, retries=2, contact_tol=None,
                     stall_timeout=1.5, k_lat=2.5, retry_speed=0.10, max_tilt_deg=10.0, k_lat_inner=-1.0,
                     pre_align_tol=0.0, pre_align_yaw=2.0, pre_align_max=0.30, forward_limit=0.0,
                     pre_align_speed=None, pre_align_stop=-1.0, pre_align_need=False, retry_runway=0.0):
        """
        Reverse into the pallet pocket towards (target_x, target_y), steering drive_center onto
        the pallet axis (dock_yaw through the target) and forbidding in-place spinning.

        :param target_x: Goal X (drive_center) inside pallet cavity (meters)
        :param target_y: Goal Y (drive_center) inside pallet cavity (meters)
        :param dock_yaw: Pallet axis orientation in degrees (e.g. 270.0). If None, uses initial heading.
        :param speed: Max reverse speed in m/s (default: 0.08 m/s = 8 cm/s)
        :param pos_tolerance: Insertion depth tolerance in meters (default: 0.03 m = 3 cm)
        :param label: Logging descriptor
        :param fork_offset: Lever arm offset in meters from drive_center to fork center along rear -X axis (default: 0.0)
        :param entry_lat_tol: If set, lateral limit (m) for drive_center and fork tips when the tips reach the
                              pocket, and for the final pose; a miss pulls forward and retries. None disables.
        :param entry_along: Remaining travel (m) at which the entry check runs, just before the tips reach the
                            pocket. StandardPallet: the tips touch it at 0.54 tip + 0.175 half depth
                            - 0.342 pallet_dock_offset = 0.37 m remaining, so 0.50 checks ~13 cm before contact.
        :param fork_tip: Distance (m) from drive_center back to the fork tips.
        :param retries: Pull-out-and-retry attempts after a failed entry check.
        :param contact_tol: If set, a stall (no progress for stall_timeout) with at most this much travel left
                            counts as docked: the robot touched the end stop, e.g. the station deck, so the
                            mission can lower the pallet. Any other stall stops and fails instead of pushing on.
        :param stall_timeout: Seconds (sim time) without 5 mm of progress before the approach counts as stalled.
        :param k_lat: Lateral gain of the line controller (reverse_line_command), 1/m.
        :param retry_speed: Forward speed (m/s) of the pull-out before a retry (undock), e.g. the dock-path undock_speed.
        :param max_tilt_deg: Tilt clamp of the reverse line controller (deg).
        :param k_lat_inner: Lateral gain once the entry check passed (tips at the pocket); < 0 keeps k_lat.
        :param pre_align_tol: If > 0 and the start is more than this off the line (m), or pre_align_yaw (deg) off
                              in heading, first drive forward along the line (pre_align_command, retry_speed) until
                              within half of both or pre_align_max (m) travelled; the retry start is that pose.
        :param forward_limit: If > 0, distance (m) from the target along the dock line (the pre-stage point) that no
                              forward move here may pass: the pre-align and the retry pull-out stop at
                              forward_limit - FORWARD_LIMIT_MARGIN ("FORWARD LIMIT reached"); the pre-align is then
                              not capped by pre_align_max, and the pull-out line-follows (pre_align_command) back to
                              the start along the line, further while still off the line. 0 = off (today).
        :param pre_align_speed: Forward speed (m/s) of the pre-align and the bounded pull-out; None / <= 0 = retry_speed.
        :param pre_align_stop: The pre-align stops once lateral <= this (m) (and yaw <= pre_align_yaw / 2); < 0 =
                               pre_align_tol / 2 (today).
        :param pre_align_need: Cap the pre-align travel at |start lateral| / tan(PRE_ALIGN_TILT) +
                               PRE_ALIGN_NEED_MARGIN (and pre_align_max): forward only as far as the offset needs.
        :param retry_runway: If > 0 (with forward_limit), the retry pull-out stops at along entry_along + this, not at
                             the reverse start: just the runway the line controller needs before the entry check.
        """
        tx = float(target_x)
        ty = float(target_y)
        if fork_offset > 0.0 and dock_yaw is not None:
            raw_tx, raw_ty = tx, ty
            tx, ty = compute_dock_target_pose(raw_tx, raw_ty, dock_yaw, fork_offset)
            rospy.loginfo("[Pallet Docking] Applied Fork Offset: %.2fm -> drive_center target adjusted from (%.2f, %.2f) to (%.2f, %.2f)",
                          fork_offset, raw_tx, raw_ty, tx, ty)

        v_max = float(speed) if speed is not None else self.default_dock_speed
        tol = float(pos_tolerance) if pos_tolerance is not None else self.default_tolerance
        locked_yaw_rad = deg_to_rad(dock_yaw) if dock_yaw is not None else None

        rate = rospy.Rate(20)
        rospy.loginfo("==================================================")
        rospy.loginfo(">>> STARTING PALLET REVERSE DOCKING: %s", label)
        rospy.loginfo("Target drive_center: (%.2f, %.2f) | Locked Yaw: %s | Max Creep Speed: -%.2fm/s",
                      tx, ty, f"{dock_yaw:.1f} deg" if dock_yaw is not None else "Current", v_max)
        rospy.loginfo("==================================================")

        # Wait for odom
        while not rospy.is_shutdown():
            with self.lock:
                sample = self.sample
            if sample is not None:
                break
            self.stop()
            rate.sleep()

        if sample is None:
            return False

        # If no explicit dock yaw was provided, lock to current orientation
        if locked_yaw_rad is None:
            locked_yaw_rad = sample[2]

        fwd_speed = float(pre_align_speed) if pre_align_speed is not None and pre_align_speed > 0.0 else retry_speed
        forward_limit = float(forward_limit or 0.0)
        if pre_align_tol > 0.0:
            sample = self.pre_align(tx, ty, locked_yaw_rad, k_lat, fwd_speed, pre_align_tol,
                                    math.radians(pre_align_yaw), pre_align_max, label, rate, forward_limit,
                                    stop_tol=pre_align_stop, need_cap=pre_align_need)
            if sample is None:
                return False
        max_tilt = math.radians(max_tilt_deg)

        start_x, start_y = sample[0], sample[1]
        start_along = (start_x - tx) * math.cos(locked_yaw_rad) + (start_y - ty) * math.sin(locked_yaw_rad)
        retry_along = min(start_along, entry_along + retry_runway) if retry_runway > 0.0 else start_along
        entry_checked = False
        attempts = 0
        watch = ProgressWatch(stall_timeout)
        watch.reset(rospy.get_time())

        while not rospy.is_shutdown():
            with self.lock:
                sample = self.sample

            if sample is None:
                self.stop()
                rate.sleep()
                continue

            x, y, yaw, received, stamp = sample
            receipt_gap = time.monotonic() - received
            now_sec = rospy.Time.now().to_sec()
            age = now_sec - stamp

            if receipt_gap > self.receipt_timeout or abs(age) > self.clock_skew_tolerance:
                self.stop()
                rospy.logerr("[Docking] Odometry timeout. Stopped.")
                return False

            dist_to_dock = math.hypot(tx - x, ty - y)
            gain = k_lat_inner if entry_checked and k_lat_inner >= 0.0 else k_lat
            v_cmd, w_cmd, along, e_lat, e_yaw = reverse_line_command(x, y, yaw, tx, ty, locked_yaw_rad, v_max,
                                                                     k_lat=gain, max_tilt=max_tilt)

            # Stall guard: reversing but not getting closer, so something is in the way
            stalled = watch.stalled(along, rospy.get_time())
            contact = stalled and contact_tol is not None and along <= contact_tol
            if stalled and not contact:
                self.stop()
                rospy.logerr(">>> PALLET DOCK FAILED (stalled): %s at (%.3f, %.3f), %.3fm short, no progress for %.1fs",
                             label, x, y, along, stall_timeout)
                return False

            # Arrived within tolerance, reached the target depth along the pallet axis, or touched the end stop
            if dist_to_dock <= tol or along <= 0.0 or contact:
                for _ in range(6):
                    self.stop()
                    time.sleep(0.04)
                ok = entry_lat_tol is None or abs(e_lat) <= entry_lat_tol
                status = "COMPLETE" if ok else "FAILED (lateral offset)"
                if contact:
                    status += " (contact, %.3fm short)" % along
                log = rospy.loginfo if ok else rospy.logerr
                log(">>> PALLET DOCK %s: %s at (%.3f, %.3f), Yaw: %.2f deg (Dist: %.3fm | Lateral: %+.1fmm | YawErr: %+.2f deg)",
                    status, label, x, y, math.degrees(yaw), dist_to_dock, e_lat * 1000.0, math.degrees(e_yaw))
                return ok

            # Entry gate: fork tips are about to reach the pallet pocket
            if entry_lat_tol is not None and not entry_checked and along <= entry_along:
                tip_lat = e_lat - fork_tip * math.sin(e_yaw)
                # Both fork ends inside the tolerance => the whole tine is (yaw is implied)
                if max(abs(e_lat), abs(tip_lat)) <= entry_lat_tol:
                    entry_checked = True
                    rospy.loginfo("[%s] Entry check passed: Lateral %+.1fmm | Tips %+.1fmm | YawErr %+.2f deg",
                                  label, e_lat * 1000.0, tip_lat * 1000.0, math.degrees(e_yaw))
                else:
                    self.stop()
                    rospy.logwarn("[%s] Entry check failed: Lateral %+.1fmm | Tips %+.1fmm | YawErr %+.2f deg (attempt %d/%d)",
                                  label, e_lat * 1000.0, tip_lat * 1000.0, math.degrees(e_yaw), attempts + 1, retries + 1)
                    if attempts >= retries:
                        return False
                    attempts += 1
                    if forward_limit > 0.0:
                        # Line-follow forward back to the start along the line (lining up on the way), never past
                        # the forward limit, then reverse again
                        if self.pre_align(tx, ty, locked_yaw_rad, k_lat, fwd_speed, pre_align_tol,
                                          math.radians(pre_align_yaw), pre_align_max, label, rate, forward_limit,
                                          min_along=retry_along, tag="RETRY PULL-OUT",
                                          stop_tol=pre_align_stop) is None:
                            return False
                    # Pull forward to where this approach started, then reverse again
                    elif not self.undock(start_x, start_y, dock_yaw=math.degrees(locked_yaw_rad), speed=retry_speed,
                                         label=label + " Retry Pull-out"):
                        return False
                    watch.reset(rospy.get_time())
                    continue

            cmd = Twist()
            cmd.linear.x = v_cmd
            cmd.angular.z = w_cmd
            self.pub.publish(cmd)

            rospy.loginfo_throttle(1, "[%s] Remaining: %.3fm | Lateral: %+.1fmm | YawErr: %+.1f deg | V: %.2fm/s",
                                   label, along, e_lat * 1000.0, math.degrees(e_yaw), v_cmd)

            rate.sleep()

        return False

    def pre_align(self, tx, ty, line_yaw, k_lat, speed, tol, yaw_tol, max_dist, label, rate, forward_limit=0.0,
                  min_along=None, tag="PRE-ALIGN", stop_tol=-1.0, need_cap=False):
        """
        dock_reverse fix 1: if the start is more than tol (m) / yaw_tol (rad) off the dock line, drive forward
        along it (away from the target, no in-place turn) until within half of both or max_dist travelled.
        forward_limit > 0: stop at along = forward_limit - FORWARD_LIMIT_MARGIN instead of max_dist.
        min_along (retry pull-out): always drive, until along >= min_along and lined up (tol <= 0: no line-up).
        stop_tol > 0: lined up = lateral <= stop_tol (else tol / 2). need_cap (pre-align only): also stop after
        |start lateral| / tan(PRE_ALIGN_TILT) + PRE_ALIGN_NEED_MARGIN (at most max_dist) of travel.
        :return: the odom sample to start the reverse from, or None (odometry lost / shutdown).
        """
        with self.lock:
            sample = self.sample
        x0, y0 = sample[0], sample[1]
        ux, uy = math.cos(line_yaw), math.sin(line_yaw)
        stop_at = forward_limit - FORWARD_LIMIT_MARGIN if forward_limit > 0.0 else float("inf")
        _, _, lat0, yaw0 = pre_align_command(x0, y0, sample[2], tx, ty, line_yaw, speed, k_lat)
        if min_along is None and abs(lat0) <= tol and abs(yaw0) <= yaw_tol:
            return sample
        lat, e_yaw, moved, along, limit_hit = lat0, yaw0, 0.0, (x0 - tx) * ux + (y0 - ty) * uy, False
        lat_stop = stop_tol if stop_tol is not None and stop_tol > 0.0 else tol / 2.0
        cap = float("inf")
        if need_cap and min_along is None:
            cap = min(max_dist, abs(lat0) / math.tan(PRE_ALIGN_TILT) + PRE_ALIGN_NEED_MARGIN)
        while not rospy.is_shutdown():
            with self.lock:
                sample = self.sample
            x, y, yaw, received, stamp = sample
            if (time.monotonic() - received > self.receipt_timeout
                    or abs(rospy.Time.now().to_sec() - stamp) > self.clock_skew_tolerance):
                self.stop()
                rospy.logerr("[Docking] Odometry timeout. Stopped.")
                return None
            v, w, lat, e_yaw = pre_align_command(x, y, yaw, tx, ty, line_yaw, speed, k_lat)
            moved = math.hypot(x - x0, y - y0)
            along = (x - tx) * ux + (y - ty) * uy
            if along >= stop_at:
                limit_hit = True
                break
            lined = (tol <= 0.0 and min_along is not None) or (abs(lat) <= lat_stop and abs(e_yaw) <= yaw_tol / 2.0)
            if ((lined and (min_along is None or along >= min_along)) or (forward_limit <= 0.0 and moved >= max_dist)
                    or moved >= cap):
                break
            cmd = Twist()
            cmd.linear.x = v
            cmd.angular.z = w
            self.pub.publish(cmd)
            rate.sleep()
        for _ in range(6):
            self.stop()
            time.sleep(0.04)
        if limit_hit:
            rospy.logwarn("[%s] FORWARD LIMIT reached: along %.3f m >= %.3f m (pre-stage %.3f m)",
                          label, along, stop_at, forward_limit)
        rospy.loginfo("[%s] %s: lateral %+.1f -> %+.1f mm, yaw %+.2f -> %+.2f deg, %.3f m%s",
                      label, tag, lat0 * 1000.0, lat * 1000.0, math.degrees(yaw0), math.degrees(e_yaw), moved,
                      " | along %.3f / limit %.3f m" % (along, forward_limit) if forward_limit > 0.0 else "")
        with self.lock:
            return self.sample

    def undock(self, target_x, target_y, dock_yaw=None, speed=0.10, pos_tolerance=0.04, label="Pallet Extraction"):
        """
        Pull straight forward out of the pallet cavity to clear forks.
        Locks heading and forbids turning until forks are completely clear.
        """
        tx = float(target_x)
        ty = float(target_y)
        v_max = float(speed)
        tol = float(pos_tolerance)
        locked_yaw_rad = deg_to_rad(dock_yaw) if dock_yaw is not None else None

        rate = rospy.Rate(20)
        rospy.loginfo(">>> EXTRACTING FORKS (UNDOCK): %s to (%.2f, %.2f)", label, tx, ty)

        while not rospy.is_shutdown():
            with self.lock:
                sample = self.sample

            if sample is None:
                self.stop()
                rate.sleep()
                continue

            x, y, yaw, received, stamp = sample
            if locked_yaw_rad is None:
                locked_yaw_rad = yaw

            dx = tx - x
            dy = ty - y
            dist = math.hypot(dx, dy)
            yaw_err = normalize_angle(locked_yaw_rad - yaw)
            d_long = dx * math.cos(yaw) + dy * math.sin(yaw)

            if dist <= tol or d_long <= 0.0:
                for _ in range(6):
                    self.stop()
                    time.sleep(0.04)
                rospy.loginfo(">>> UNDOCK COMPLETE: %s clear of pallet.", label)
                return True

            # Controlled forward velocity (minimum 0.07 m/s breaks Unity wheel stiction cleanly)
            v_cmd = min(v_max, max(0.07, 0.70 * d_long))
            w_cmd = max(-0.18, min(0.18, 1.6 * yaw_err))

            cmd = Twist()
            cmd.linear.x = v_cmd
            cmd.angular.z = w_cmd
            self.pub.publish(cmd)

            rospy.loginfo_throttle(1, "[%s] Clearing Dist: %.3fm | V: %.2fm/s", label, dist, v_cmd)
            rate.sleep()

        return False
