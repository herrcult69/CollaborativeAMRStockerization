#!/usr/bin/env python3
"""
Milestone 2 Mission: Milestone 1 pick-and-deliver with move_base driving the long legs.

Control alternates, one /cmd_vel publisher at a time:
  move_base (NavFn + DWA, ~20 cm)  -> pre-stage, nose toward the stage
  MoveToPoint (5 cm / 4 deg)       -> stage, turned to the dock heading
  Docking / Lift                   -> pick or deposit, exactly as Milestone 1

Requires unity_bridge, laser_tf, warehouse_localization (AMCL) and warehouse_navigation (move_base).
The package and station are named entries of config/locations_*.yaml (object centres in map).
At each move_base -> precision handoff the map->odom transform is read
once from AMCL and frozen; the precision controllers then run on smooth /odom against converted targets.
At the rack the robot stops facing the pallet and measures its load face with the laser; docking then
follows the detected pallet, not the map target (abort if detection fails or disagrees by > 10 cm / 5 deg).
"""
import math
import threading
import actionlib
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from amr_navigation.move_to_point import MoveToPointController
from amr_navigation.docking import (PalletDockingController, compute_dock_target_pose, compute_prestage_pose,
                                    dock_path_params, map_pose_to_odom, pre_stage_limit)
from amr_navigation.lift import LiftController
from amr_navigation.locations import FLOOR_MAX_HEIGHT, STACK_MAX_STEP, find_location, pick_unit
from amr_navigation.pallet_detect import (AGREE_PARAMS, LOAD_FACE_PARAMS, RACK_LEG_PARAMS, STATION_PARAMS,
                                         aggregate_detections, detect_load_face, detect_rack_legs, detect_station,
                                         detector_kwargs, scan_to_points)
from amr_navigation.scan_match import (MAP_ICP_PARAMS, TURN_MATCH_PARAMS, apply_to_pose, average_ranges, compose,
                                       invert, map_correction, occupancy_face_points, transform_points,
                                       turn_correction)

LIFT_MIN, LIFT_MAX = -0.02, 1.15  # lift_joint limits (xstack_amr.urdf / StackerController.maxLiftHeight); ~lift_min / ~lift_max
INVENTORY_PARAM = "/warehouse_inventory/empty"  # names of picked packages, i.e. empty slots

TF_ERRORS = (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException)


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def snapshot_map_to_odom(tf_buffer, nav, settle, label):
    """Read odom<-map once after the robot has stopped. Returns (dx, dy, dth) or None (robot stopped)."""
    rospy.sleep(settle)
    try:
        t = tf_buffer.lookup_transform("odom", "map", rospy.Time(0), rospy.Duration(2.0))
    except TF_ERRORS as e:
        nav.stop()
        rospy.logerr(">>> MAP->ODOM SNAPSHOT FAILED: %s (%s). Is AMCL running?", label, e)
        return None
    dth = quat_yaw(t.transform.rotation)
    dx, dy = t.transform.translation.x, t.transform.translation.y
    rospy.loginfo(">>> MAP->ODOM SNAPSHOT: %s | dx=%.3f dy=%.3f dth=%.2f deg", label, dx, dy, math.degrees(dth))
    return dx, dy, dth


def detect_pallet(tf_buffer, expected, detect, agree=None, what="PALLET"):
    """
    Measure the pallet (or station) with detect(points, x, y, dock_yaw_deg) -> (pose, why) in odom over several
    scans (robot standing still, facing it). Returns (x, y, dock_yaw_deg) in odom, or None after logging why.
    :param agree: AGREE_PARAMS-style dict (scans, min_found, max_spread, max_spread_yaw); None = the defaults.
    """
    agree = dict(AGREE_PARAMS, **(agree or {}))
    scans = int(agree["scans"])
    rospy.sleep(0.5)
    found = []
    for _ in range(scans):
        try:
            scan = rospy.wait_for_message("/scan", LaserScan, timeout=2.0)
            t = tf_buffer.lookup_transform("odom", scan.header.frame_id, rospy.Time(0), rospy.Duration(0.5))
        except (rospy.ROSException,) + TF_ERRORS as e:
            rospy.logwarn("[Detect] scan/TF unavailable: %s", e)
            continue
        pts = scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
                             t.transform.translation.x, t.transform.translation.y, quat_yaw(t.transform.rotation))
        pose, why = detect(pts, expected[0], expected[1], expected[2])
        if pose is None:
            rospy.logwarn("[Detect] scan rejected: %s", why)
        else:
            found.append(pose)
    # 3 mm range noise alone gives ~0.7 deg per scan (full-size rack); see AGREE_PARAMS / ~detect_agree
    pose, why = aggregate_detections(found, int(agree["min_found"]), agree["max_spread"], agree["max_spread_yaw"])
    if pose is None:
        rospy.logerr(">>> %s DETECTION FAILED: %s (%d/%d scans found it).", what, why, len(found), scans)
        return None
    mx, my, myaw = pose
    ux, uy = math.cos(math.radians(expected[2])), math.sin(math.radians(expected[2]))
    lat = -(mx - expected[0]) * uy + (my - expected[1]) * ux
    depth = (mx - expected[0]) * ux + (my - expected[1]) * uy
    rospy.loginfo(">>> %s DETECTED (odom): (%.3f, %.3f, %.2f deg) | expected (%.3f, %.3f, %.2f) | "
                  "lateral %+.1f mm, depth %+.1f mm, yaw %+.2f deg | %d scans",
                  what, mx, my, myaw, expected[0], expected[1], expected[2],
                  lat * 1000.0, depth * 1000.0, myaw - expected[2], len(found))
    return mx, my, myaw


def scan_odom_points(tf_buffer, topic, scans):
    """Per-beam average of `scans` LaserScans on topic (robot standing still) as odom points, or None."""
    try:
        msgs = [rospy.wait_for_message(topic, LaserScan, timeout=2.0) for _ in range(int(scans))]
        last = msgs[-1]
        t = tf_buffer.lookup_transform("odom", last.header.frame_id, rospy.Time(0), rospy.Duration(0.5))
    except (rospy.ROSException,) + TF_ERRORS as e:
        rospy.logwarn("[Turn match] scan/TF unavailable: %s", e)
        return None
    return scan_to_points(average_ranges([m.ranges for m in msgs]), last.angle_min, last.angle_increment,
                          last.range_min, last.range_max, t.transform.translation.x, t.transform.translation.y,
                          quat_yaw(t.transform.rotation))


def match_step(tf_buffer, nav, topic, tm, before, label):
    """Scan after a turn step and match it to `before`: (correction or None, the new points)."""
    rospy.sleep(float(rospy.get_param("~turn_match_settle", 0.5)))
    after = scan_odom_points(tf_buffer, topic, tm["scans"])
    with nav.lock:
        sample = nav.sample
    if before is None or after is None or sample is None:
        return None, after
    corr, n, rms, why = turn_correction(before, after, sample[:2], **tm)
    dump = str(rospy.get_param("~turn_match_dump", ""))
    if dump:   # debug: the point sets as one JSON line (tools/mini_sim tuning)
        import json
        with open(dump, "a") as f:
            f.write(json.dumps(dict(label=label, before=before, after=after, pivot=list(sample[:2]))) + "\n")
    if corr is None:
        rospy.logwarn(">>> TURN MATCH %s: not applied (%s)", label, why)
    else:
        rospy.loginfo(">>> TURN MATCH %s: odometry turn error %+.2f deg (%d points, rms %.1f mm)",
                      label, -math.degrees(corr[2]), n, rms * 1000.0)
    return corr, after


def turn_matched(nav, tf_buffer, topic, tm, at, goal_yaw, poses, label, yaw_tol=None):
    """
    In-place turn to goal_yaw (deg, odom) at `at` in two halves, scan-matching the scene before / between / after
    them (a 212 deg field shares only two side wedges over 180 deg - none beside a close wall - but ~120 deg over
    90 deg). The halves' odometry yaw errors are chained and `poses` (odom, measured before the turn) are returned
    re-expressed in the drifted odom frame; a half that does not match is left uncorrected.
    :return: (ok, poses)
    """
    pts = scan_odom_points(tf_buffer, topic, tm["scans"])
    with nav.lock:
        yaw0 = math.degrees(nav.sample[2]) if nav.sample is not None else None
    total = (0.0, 0.0, 0.0)
    if yaw0 is None:
        return False, poses
    d = (goal_yaw - yaw0 + 180.0) % 360.0 - 180.0
    for k, (target, step_label) in enumerate(((yaw0 + d / 2.0, label + " (turn 1/2)"), (goal_yaw, label + " (turn)"))):
        ok = nav.navigate_to(gx=at[0], gy=at[1], goal_yaw=target, pos_tolerance=0.08, label=step_label,
                             yaw_tolerance=yaw_tol)
        if not ok or rospy.is_shutdown():
            return False, poses
        corr, pts = match_step(tf_buffer, nav, topic, tm, pts, "%s %d/2" % (label, k + 1))
        if corr is not None:
            total = compose(total, corr)   # maps this step's odom onto the pre-turn odom
    if total == (0.0, 0.0, 0.0):
        return True, poses
    rospy.loginfo(">>> TURN MATCH %s: dock line corrected by %+.2f deg (odometry turn error)",
                  label, -math.degrees(total[2]))
    to_now = invert(total)
    return True, [apply_to_pose(to_now, *pp) for pp in poses]


def map_icp_snapshot(tf_buffer, nav, topic, T, label):
    """Task station-lineup 2b fallback B: one scan-to-map ICP (robot standing) corrects the frozen odom<-map T.
    Returns the corrected T, or T unchanged (logged) when the map / scan is missing or the match is not trusted."""
    p = dict(MAP_ICP_PARAMS)
    radius, scans = p.pop("radius"), p.pop("scans")
    try:
        grid = rospy.wait_for_message("/map", OccupancyGrid, timeout=5.0)
    except rospy.ROSException as e:
        rospy.logwarn(">>> MAP ICP %s: not applied (no /map: %s)", label, e)
        return T
    pts = scan_odom_points(tf_buffer, topic, scans)
    with nav.lock:
        sample = nav.sample
    if pts is None or sample is None:
        rospy.logwarn(">>> MAP ICP %s: not applied (no scan / odom)", label)
        return T
    (cx, cy), = transform_points([sample[:2]], *invert(T))
    info = grid.info
    faces = occupancy_face_points(grid.data, info.width, info.height, info.resolution,
                                  (info.origin.position.x, info.origin.position.y), (cx, cy), radius)
    T2, corr, n, rms, why = map_correction(pts, T, faces, **p)
    if corr is None:
        rospy.logwarn(">>> MAP ICP %s: not applied (%s)", label, why)
        return T
    rospy.loginfo(">>> MAP ICP %s: AMCL corrected by dx %+.1f dy %+.1f mm dyaw %+.2f deg (%d points, rms %.1f mm)",
                  label, corr[0] * 1000.0, corr[1] * 1000.0, math.degrees(corr[2]), n, rms * 1000.0)
    return T2


def station_or_shared(dp, key):
    """Dock-path value for the station dock: station_<key> when >= 0, else the shared <key> (today)."""
    v = dp["station_" + key]
    return v if v >= 0.0 else dp[key]


def move_base_to(client, nav, x, y, yaw_deg, timeout, label, accept_radius=0.5):
    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = "map"
    goal.target_pose.header.stamp = rospy.Time.now()
    goal.target_pose.pose.position.x = x
    goal.target_pose.pose.position.y = y
    goal.target_pose.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2.0)
    goal.target_pose.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2.0)

    last = {"d": float("inf")}

    def feedback(fb):
        p = fb.base_position.pose.position
        last["d"] = math.hypot(x - p.x, y - p.y)
        rospy.loginfo_throttle(2.0, "[%s] goal dist %.2f", label, last["d"])

    rospy.loginfo(">>> MOVE_BASE GOAL: %s (%.2f, %.2f, %.1f deg)", label, x, y, yaw_deg)
    client.send_goal(goal, feedback_cb=feedback)

    deadline = rospy.Time.now() + rospy.Duration(timeout)
    while not rospy.is_shutdown() and rospy.Time.now() < deadline:
        if client.wait_for_result(rospy.Duration(0.5)):
            break
        # Close enough: hand over to the precision controller
        if last["d"] <= accept_radius and client.get_state() == GoalStatus.ACTIVE:
            rospy.logwarn(">>> %s: within %.2fm, handing over early", label, last["d"])
            client.cancel_goal()
            client.wait_for_result(rospy.Duration(2.0))
            nav.stop()
            return True

    state = client.get_state()
    if state == GoalStatus.SUCCEEDED:
        return True
    if last["d"] <= accept_radius:       # aborted by oscillation near the goal
        nav.stop()
        rospy.logwarn(">>> %s: aborted at %.2fm, accepting for handover", label, last["d"])
        return True

    client.cancel_goal()
    nav.stop()
    rospy.logerr(">>> MOVE_BASE FAILED: %s (state=%s)", label,
                 actionlib.get_name_of_constant(GoalStatus, state))
    return False


def run_mission():
    rospy.init_node("milestone2_mission")

    skip_pickup = bool(rospy.get_param("~skip_pickup", False))

    # Named object centres from config/locations_*.yaml (loaded into ~packages / ~stations by the launch file)
    package = str(rospy.get_param("~package", "package_5"))
    station = str(rospy.get_param("~station", "station_2"))
    packages = rospy.get_param("~packages", {})
    pallet_x, pallet_y, dock_yaw, pallet_h = find_location(packages, package)
    # Slots emptied by earlier missions, kept on the master across runs; reset after restarting Unity Play
    if rospy.get_param("~reset_inventory", False):
        rospy.set_param(INVENTORY_PARAM, [])
    empty = list(rospy.get_param(INVENTORY_PARAM, []))
    if not skip_pickup and package in empty:
        rospy.logerr("%s's slot is empty (picked earlier, alone or under its stack). Empty: %s",
                     package, ", ".join(empty))
        return
    unit = pick_unit(packages, package, empty, max_step=float(rospy.get_param("~stack_max_step", STACK_MAX_STEP)))
    station_x, station_y, station_yaw, _ = find_location(rospy.get_param("~stations", {}), station)
    # drive_center stops this far in front of the object centre when docked (see compute_dock_target_pose)
    pallet_dock_offset = float(rospy.get_param("~pallet_dock_offset", 0.342))
    station_dock_offset = float(rospy.get_param("~station_dock_offset", 0.54))
    # Touching the station this close to the stop counts as docked (stall guard in dock_reverse)
    station_contact_tol = float(rospy.get_param("~station_contact_tol", 0.10))

    standoff = float(rospy.get_param("~standoff", 1.2))  # station runway, same as rack_standoff
    rack_standoff = float(rospy.get_param("~rack_standoff", 1.2))

    # Distance from stage to the move_base goal; MoveToPoint drives this last stretch straight
    approach = float(rospy.get_param("~approach", 0.6))
    move_base_timeout = float(rospy.get_param("~move_base_timeout", 180.0))

    dock_speed = float(rospy.get_param("~dock_speed", 0.12))
    transit_speed = float(rospy.get_param("~transit_speed", 0.45))
    lift_speed = float(rospy.get_param("~lift_speed", 0.08))
    # Dock / undock / lift-move settings (docking.DOCK_PATH_DEFAULTS; config/mission_mini.yaml for the mini)
    dp = dock_path_params(rospy.get_param)
    lift_min = float(rospy.get_param("~lift_min", LIFT_MIN))
    lift_max = float(rospy.get_param("~lift_max", LIFT_MAX))

    # Lift heights follow the exported pallet base height (fork top = lift + ~0.077 m, pallet pocket = base to
    # base + 0.060 m): tines enter mid-pocket 40 mm below the base command, then rise 50 mm, which lifts the deck
    # ~30 mm clear of its support. A 20 mm rise only lifted pallets that had dropped onto the rack at Play start.
    entry_below = float(rospy.get_param("~entry_below_base", 0.040))
    pick_rise = float(rospy.get_param("~pick_rise", 0.050))
    ENTRY_LIFT_HEIGHT = float(rospy.get_param("~entry_lift_height", max(lift_min, pallet_h - entry_below)))
    PICK_LIFT_HEIGHT = float(rospy.get_param("~pick_lift_height", ENTRY_LIFT_HEIGHT + pick_rise))
    TRANSIT_LIFT_HEIGHT = float(rospy.get_param("~transit_lift_height", 0.28))
    DEPOSIT_LIFT_HEIGHT = float(rospy.get_param("~deposit_lift_height", 0.21))
    if not skip_pickup and PICK_LIFT_HEIGHT > lift_max:
        rospy.logerr("%s at %.3f m needs a %.3f m pick lift; the mast stops at %.2f m.",
                     package, pallet_h, PICK_LIFT_HEIGHT, lift_max)
        return

    # Rack poses: dock target -> stage (rack_standoff) -> pre-stage
    target_rack_x, target_rack_y = compute_dock_target_pose(pallet_x, pallet_y, dock_yaw, pallet_dock_offset)
    stage_rack_x = target_rack_x + rack_standoff * math.cos(math.radians(dock_yaw))
    stage_rack_y = target_rack_y + rack_standoff * math.sin(math.radians(dock_yaw))
    pre_rack = compute_prestage_pose(stage_rack_x, stage_rack_y, dock_yaw, approach)

    # Station poses
    target_deposit_x, target_deposit_y = compute_dock_target_pose(station_x, station_y, station_yaw, station_dock_offset)
    stage_station_x = target_deposit_x + standoff * math.cos(math.radians(station_yaw))
    stage_station_y = target_deposit_y + standoff * math.sin(math.radians(station_yaw))
    pre_station = compute_prestage_pose(stage_station_x, stage_station_y, station_yaw, approach)

    initial_lift = 0.15 if skip_pickup else 0.00
    nav = MoveToPointController(max_linear=transit_speed, max_angular=0.65)
    dock = PalletDockingController(default_dock_speed=dock_speed, default_tolerance=dp["dock_pos_tolerance"])
    lift = LiftController(default_speed=lift_speed, initial_height=initial_lift)
    tf_buffer = tf2_ros.Buffer()
    tf_listener = tf2_ros.TransformListener(tf_buffer)  # noqa: F841 (keeps the buffer filled)
    snapshot_settle = float(rospy.get_param("~snapshot_settle", 1.0))
    use_detection = bool(rospy.get_param("~detect_pallet", True))
    load_width = float(rospy.get_param("~load_width", 0.35))              # load box front face width (m)
    # Load box front face, measured from the pallet centre toward the aisle (box 0.30 m deep, centred)
    load_face_offset = float(rospy.get_param("~load_face_offset", 0.15))
    # rack_legs: lidar under the bottom plank sees the bay's floor runners (works on empty bays too);
    # load_face: lidar at load height sees the box front (pre-Variant robot)
    detect_mode = str(rospy.get_param("~detect_mode", "rack_legs")).strip().lower()
    # Optional detector for floor (tier-1) pallets, e.g. load_face where the load box is at the scan height
    detect_mode_floor = str(rospy.get_param("~detect_mode_floor", "")).strip().lower()
    if detect_mode_floor and pallet_h <= float(rospy.get_param("~floor_max_height", FLOOR_MAX_HEIGHT)):
        detect_mode = detect_mode_floor
    # Detector geometry: defaults = the full-size rack; the mini profile overrides them (config/mission_mini.yaml)
    face_kw = detector_kwargs(rospy.get_param, "~load_face/", LOAD_FACE_PARAMS)
    legs_kw = detector_kwargs(rospy.get_param, "~rack_legs/", RACK_LEG_PARAMS)
    station_kw = detector_kwargs(rospy.get_param, "~station_detect/", STATION_PARAMS)
    agree = detector_kwargs(rospy.get_param, "~detect_agree/", AGREE_PARAMS)
    if detect_mode == "load_face":
        detect = lambda pts, x, y, yaw: detect_load_face(pts, x, y, yaw, width=load_width, face_offset=load_face_offset,
                                                         **face_kw)
    else:
        detect = lambda pts, x, y, yaw: detect_rack_legs(pts, x, y, yaw, **legs_kw)
    detect_st = lambda pts, x, y, yaw: detect_station(pts, x, y, yaw, **station_kw)
    # The workbench is a solid box down to the floor: its face corrects AMCL error before the reverse, as at the rack
    use_station_detection = bool(rospy.get_param("~detect_station", True))
    # Scan-match the scene before / after the post-detection turn and correct the dock line for the odometry yaw
    # error of the turn (scan_match.turn_correction). Off by default; config/mission_mini.yaml turns it on.
    turn_match = bool(rospy.get_param("~turn_match", False))
    turn_match_topic = str(rospy.get_param("~turn_match_topic", "/scan_filtered"))
    tm = detector_kwargs(rospy.get_param, "~turn_match/", TURN_MATCH_PARAMS)
    # ~turn_match is a bool, so ~turn_match/scans cannot be set beside it (the param server makes it a dict)
    tm["scans"] = int(rospy.get_param("~turn_match_scans", tm["scans"]))
    # False = plain single turn at the station (its pocket-free deposit has more room than the rack)
    turn_match_station = bool(rospy.get_param("~turn_match_station", True))
    # Task dock-backonly: yaw tolerance (deg) of the 180 deg dock turns; 0 = MoveToPoint's default (4 deg today)
    turn_yaw_tol = float(rospy.get_param("~turn_yaw_tol", 0.0))
    turn_tol = turn_yaw_tol if turn_yaw_tol > 0.0 else None
    # False = the station turns where it stands, like the rack (no drive onto the measured line, no 2nd detection)
    station_online_drive = bool(rospy.get_param("~station_online_drive", True))
    # Task station-lineup 2b B: correct the station map->odom snapshot by one scan-to-map ICP (AMCL floats there)
    station_map_icp = bool(rospy.get_param("~station_map_icp", False))
    # True = raise the forks to the rack entry height during the 180 deg turn instead of after it
    lift_during_turn = bool(rospy.get_param("~lift_during_turn", False))

    def undock_target(dock_p, stage_p):
        """Undock goal: undock_dist (m) out from the dock target along the line, or the stage pose (0, today)."""
        if dp["undock_dist"] <= 0.0:
            return stage_p
        a = math.radians(dock_p[2])
        return dock_p[0] + dp["undock_dist"] * math.cos(a), dock_p[1] + dp["undock_dist"] * math.sin(a), dock_p[2]

    client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
    rospy.loginfo("Waiting for move_base action server...")
    if not client.wait_for_server(rospy.Duration(30.0)):
        rospy.logerr("move_base not running. Start warehouse_localization + warehouse_navigation first.")
        return

    rospy.loginfo("==================================================")
    rospy.loginfo("STARTING MILESTONE 2 MISSION (move_base + precision docking)")
    rospy.loginfo("Mode              : %s", "Skip Pickup" if skip_pickup else "Full Pick-and-Deliver")
    rospy.loginfo("Package / station : %s (%.3f, %.3f, %.1f) / %s (%.3f, %.3f, %.1f)",
                  package, pallet_x, pallet_y, dock_yaw, station, station_x, station_y, station_yaw)
    rospy.loginfo("Rack   pre-stage  : (%.2f, %.2f, %.1f) -> stage (%.2f, %.2f, %.1f) -> dock (%.2f, %.2f)",
                  pre_rack[0], pre_rack[1], pre_rack[2], stage_rack_x, stage_rack_y, dock_yaw,
                  target_rack_x, target_rack_y)
    rospy.loginfo("Station pre-stage : (%.2f, %.2f, %.1f) -> stage (%.2f, %.2f, %.1f) -> dock (%.2f, %.2f)",
                  pre_station[0], pre_station[1], pre_station[2], stage_station_x, stage_station_y, station_yaw,
                  target_deposit_x, target_deposit_y)
    rospy.loginfo("Lift              : Entry=%.3f Pick=%.3f Transit=%.3f Deposit=%.3f [pallet base %.3f m]",
                  ENTRY_LIFT_HEIGHT, PICK_LIFT_HEIGHT, TRANSIT_LIFT_HEIGHT, DEPOSIT_LIFT_HEIGHT, pallet_h)
    if not skip_pickup:
        rospy.loginfo("Pick unit         : %s (%d pallet%s)", " + ".join(unit), len(unit), "s" if len(unit) > 1 else "")
    rospy.loginfo("==================================================")

    # ---------------------------------------------------------
    # LEG 1-3: move_base to rack, precision stage, pick
    # ---------------------------------------------------------
    if not skip_pickup:
        rospy.loginfo("\n>>> [LEG 1] move_base -> Rack Pre-Stage")
        if not move_base_to(client, nav, pre_rack[0], pre_rack[1], pre_rack[2], move_base_timeout, "Rack Pre-Stage",
                            accept_radius=dp["handover_radius"]):
            return

        T = snapshot_map_to_odom(tf_buffer, nav, snapshot_settle, "Rack")
        if T is None:
            return
        stage_o = map_pose_to_odom(stage_rack_x, stage_rack_y, dock_yaw, *T)
        dock_o = map_pose_to_odom(target_rack_x, target_rack_y, dock_yaw, *T)

        rospy.loginfo("\n>>> [LEG 2] MoveToPoint -> Rack Staging")
        lift_thread = None
        if use_detection:
            # Stop square to the rack (dock heading + 180, e.g. +90 deg for a 270 deg dock) so the laser
            # looks straight at the load, then turn for the reverse
            ok = nav.navigate_to(gx=stage_o[0], gy=stage_o[1], goal_yaw=(stage_o[2] + 180.0) % 360.0,
                                 pos_tolerance=dp["stage_tolerance"], yaw_tolerance=2.0, label="Rack Staging (facing pallet)")
            if not ok or rospy.is_shutdown():
                rospy.logwarn("Mission aborted at Rack Staging.")
                return
            pallet_o = map_pose_to_odom(pallet_x, pallet_y, dock_yaw, *T)
            det = detect_pallet(tf_buffer, pallet_o, detect, agree)
            if det is None:
                nav.stop()
                rospy.logerr("Mission aborted: pallet not confirmed by the laser.")
                return
            line_yaw = math.radians(det[2])
            dock_o = compute_dock_target_pose(det[0], det[1], det[2], pallet_dock_offset) + (det[2],)
            turn_at = stage_o
            stage_o = (dock_o[0] + rack_standoff * math.cos(line_yaw),
                       dock_o[1] + rack_standoff * math.sin(line_yaw), det[2])
            if lift_during_turn:   # forks rise to the pocket while the robot turns (0.45 m from the rack)
                lift_thread = threading.Thread(target=lift.set_height, args=(ENTRY_LIFT_HEIGHT,),
                                               kwargs=dict(speed=dp["entry_lift_speed"]))
                lift_thread.start()
            # Turn in place where the robot stands; dock_reverse then line-follows onto the detected axis
            if turn_match:
                ok, (dock_o, stage_o) = turn_matched(nav, tf_buffer, turn_match_topic, tm, turn_at, det[2],
                                                     [dock_o, stage_o], "Rack Staging", yaw_tol=turn_tol)
            else:
                ok = nav.navigate_to(gx=turn_at[0], gy=turn_at[1], goal_yaw=det[2], pos_tolerance=0.08,
                                     label="Rack Staging (turn)", yaw_tolerance=turn_tol)
        else:
            ok = nav.navigate_to(gx=stage_o[0], gy=stage_o[1], goal_yaw=stage_o[2], pos_tolerance=dp["stage_tolerance"],
                                 label="Rack Staging")
        if not ok or rospy.is_shutdown():
            rospy.logwarn("Mission aborted at Rack Staging.")
            return

        rospy.loginfo("\n>>> [LEG 3] Pick: entry height %.3fm, reverse, lift, extract", ENTRY_LIFT_HEIGHT)
        if lift_thread is not None:
            lift_thread.join()
        else:
            lift.set_height(ENTRY_LIFT_HEIGHT, speed=dp["entry_lift_speed"])
        ok = dock.dock_reverse(
            target_x=dock_o[0],
            target_y=dock_o[1],
            dock_yaw=dock_o[2],
            speed=dock_speed,
            pos_tolerance=dp["dock_pos_tolerance"],
            entry_lat_tol=dp["entry_lat_tol"],  # xstack: ~10 mm fork-to-block clearance per side
            entry_along=dp["entry_along"],
            fork_tip=dp["fork_tip"],
            k_lat=dp["lat_gain"],
            retry_speed=dp["undock_speed"],
            max_tilt_deg=dp["dock_max_tilt"],
            k_lat_inner=dp["lat_gain_inner"],
            pre_align_tol=dp["pre_align_tol"],
            pre_align_yaw=dp["pre_align_yaw"],
            pre_align_max=dp["pre_align_max"],
            # Never forward past pre_rack: the same rack_standoff + approach that built it
            forward_limit=pre_stage_limit(rack_standoff, approach, dp["bound_pre_stage"]),
            pre_align_speed=dp["pre_align_speed"],
            pre_align_stop=dp["pre_align_stop"],
            pre_align_need=dp["pre_align_need"] > 0.0,
            retry_runway=dp["retry_runway"],
            label="Rack Insertion"
        )
        if not ok or rospy.is_shutdown():
            rospy.logwarn("Mission aborted during rack insertion.")
            return

        lift.set_height(PICK_LIFT_HEIGHT, speed=dp["fine_lift_speed"])
        out_o = undock_target(dock_o, stage_o)
        ok = dock.undock(
            target_x=out_o[0],
            target_y=out_o[1],
            dock_yaw=stage_o[2],
            speed=dp["undock_speed"],
            pos_tolerance=dp["undock_tolerance"],
            label="Rack Extraction"
        )
        if not ok or rospy.is_shutdown():
            rospy.logwarn("Mission aborted during rack extraction.")
            return
        # The unit has left the rack: its slots stay empty even if the delivery fails later
        empty = sorted(set(empty) | set(unit))
        rospy.set_param(INVENTORY_PARAM, empty)
        rospy.loginfo(">>> Slots now empty: %s", ", ".join(unit))
    else:
        rospy.loginfo(">>> Skipping Rack Pickup (Pallet assumed already loaded on forks).")

    rospy.loginfo("\n>>> Transit height %.2fm", TRANSIT_LIFT_HEIGHT)
    lift.set_height(TRANSIT_LIFT_HEIGHT, speed=lift_speed)

    # ---------------------------------------------------------
    # LEG 4-5: move_base to station, precision stage
    # ---------------------------------------------------------
    rospy.loginfo("\n>>> [LEG 4] move_base -> Station Pre-Stage")
    if not move_base_to(client, nav, pre_station[0], pre_station[1], pre_station[2], move_base_timeout, "Station Pre-Stage",
                        accept_radius=dp["handover_radius"]):
        return

    T = snapshot_map_to_odom(tf_buffer, nav, snapshot_settle, "Station")
    if T is None:
        return
    if station_map_icp:
        T = map_icp_snapshot(tf_buffer, nav, turn_match_topic, T, "Station")
    stage_o = map_pose_to_odom(stage_station_x, stage_station_y, station_yaw, *T)
    dock_o = map_pose_to_odom(target_deposit_x, target_deposit_y, station_yaw, *T)

    rospy.loginfo("\n>>> [LEG 5] MoveToPoint -> Stocker Staging")
    if use_station_detection:
        # Same as the rack: stop facing the station so the front laser sees its face, then turn for the reverse
        ok = nav.navigate_to(gx=stage_o[0], gy=stage_o[1], goal_yaw=(stage_o[2] + 180.0) % 360.0,
                             pos_tolerance=dp["stage_tolerance"], yaw_tolerance=2.0, label="Stocker Staging (facing station)")
        if not ok or rospy.is_shutdown():
            rospy.logwarn("Mission aborted at Stocker Staging.")
            return
        station_o = map_pose_to_odom(station_x, station_y, station_yaw, *T)
        det = detect_pallet(tf_buffer, station_o, detect_st, agree, what="STATION")
        if det is None:
            nav.stop()
            rospy.logerr("Mission aborted: station not confirmed by the laser.")
            return
        def on_line(d):
            """Dock target and stage on the measured station line."""
            yaw = math.radians(d[2])
            dk = compute_dock_target_pose(d[0], d[1], d[2], station_dock_offset) + (d[2],)
            return dk, (dk[0] + standoff * math.cos(yaw), dk[1] + standoff * math.sin(yaw), d[2])

        turn_at = stage_o
        dock_o, stage_o = on_line(det)
        if station_online_drive:
            # AMCL is 7-12 cm off here, so the robot stands that far beside the measured line. Drive onto the line
            # (still facing the station) and measure again from there, instead of turning where it stands.
            ok = nav.navigate_to(gx=stage_o[0], gy=stage_o[1], goal_yaw=(det[2] + 180.0) % 360.0,
                                 pos_tolerance=0.02, yaw_tolerance=1.0, label="Stocker Staging (on measured line)")
            if not ok or rospy.is_shutdown():
                rospy.logwarn("Mission aborted at Stocker Staging.")
                return
            det = detect_pallet(tf_buffer, station_o, detect_st, agree, what="STATION")
            if det is None:
                nav.stop()
                rospy.logerr("Mission aborted: station not confirmed by the laser on the measured line.")
                return
            dock_o, stage_o = on_line(det)
            turn_at = stage_o
        # Turn in place (on the line, or where it stands as at the rack); dock_reverse then follows the line
        if turn_match and turn_match_station:
            ok, (dock_o, stage_o) = turn_matched(nav, tf_buffer, turn_match_topic, tm, turn_at, det[2],
                                                 [dock_o, stage_o], "Stocker Staging", yaw_tol=turn_tol)
        else:
            ok = nav.navigate_to(gx=turn_at[0], gy=turn_at[1], goal_yaw=det[2], pos_tolerance=0.08,
                                 label="Stocker Staging (turn)", yaw_tolerance=turn_tol)
    else:
        ok = nav.navigate_to(gx=stage_o[0], gy=stage_o[1], goal_yaw=stage_o[2], pos_tolerance=dp["stage_tolerance"],
                             label="Stocker Staging")
    if not ok or rospy.is_shutdown():
        rospy.logwarn("Mission aborted at Stocker Staging.")
        return

    # ---------------------------------------------------------
    # LEG 6: deposit, exactly as Milestone 1
    # ---------------------------------------------------------
    rospy.loginfo("\n>>> [LEG 6] Deposit: reverse onto station, lower to %.2fm, extract", DEPOSIT_LIFT_HEIGHT)
    lift.set_height(TRANSIT_LIFT_HEIGHT, speed=dp["fine_lift_speed"])
    ok = dock.dock_reverse(
        target_x=dock_o[0],
        target_y=dock_o[1],
        dock_yaw=dock_o[2],
        speed=dock_speed,
        pos_tolerance=dp["dock_pos_tolerance"],
        contact_tol=station_contact_tol,
        # centre and fork tips, as at the rack; station_* (>= 0) = station-only value (it has more room than the rack)
        entry_lat_tol=station_or_shared(dp, "entry_lat_tol") if use_station_detection else None,
        entry_along=dp["entry_along"],
        fork_tip=dp["fork_tip"],
        k_lat=dp["lat_gain"],
        retry_speed=dp["undock_speed"],
        max_tilt_deg=dp["dock_max_tilt"],
        k_lat_inner=dp["lat_gain_inner"],
        pre_align_tol=station_or_shared(dp, "pre_align_tol"),
        pre_align_yaw=dp["pre_align_yaw"],
        pre_align_max=dp["pre_align_max"],
        # Never forward past pre_station: the same standoff + approach that built it
        forward_limit=pre_stage_limit(standoff, approach, dp["bound_pre_stage"]),
        pre_align_speed=dp["pre_align_speed"],
        pre_align_stop=dp["pre_align_stop"],
        pre_align_need=dp["pre_align_need"] > 0.0,
        retry_runway=dp["retry_runway"],
        label="Station Reverse Docking"
    )
    if not ok or rospy.is_shutdown():
        rospy.logwarn("Mission aborted during station reverse insertion.")
        return

    lift.set_height(DEPOSIT_LIFT_HEIGHT, speed=dp["fine_lift_speed"])
    rospy.sleep(0.5)  # let PhysX contact settle

    out_o = undock_target(dock_o, stage_o)
    ok = dock.undock(
        target_x=out_o[0],
        target_y=out_o[1],
        dock_yaw=stage_o[2],
        speed=dp["undock_speed"],
        pos_tolerance=dp["undock_tolerance"],
        label="Station Undock Extraction"
    )
    if not ok or rospy.is_shutdown():
        rospy.logwarn("Mission aborted during undock extraction.")
        return

    lift.set_height(0.00, speed=lift_speed)

    rospy.loginfo("\n==================================================")
    rospy.loginfo("SUCCESS: MILESTONE 2 MISSION COMPLETE!")
    rospy.loginfo("%s picked from the rack and deposited on %s.", package, station)
    rospy.loginfo("==================================================")


if __name__ == "__main__":
    try:
        run_mission()
    except rospy.ROSInterruptException:
        pass
