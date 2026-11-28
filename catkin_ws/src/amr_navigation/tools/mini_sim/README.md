# XStack Mini sim test harness (plan section 7, tests 2-6)

Unity player (`Unity/.build/mini_arena/MiniArena.exe`, scene `Mini_Arena`, 6 x 3 m, Windows host) + ROS in the container `ros1_amr_core`.
All scripts are Python 3 / rospy, run **in the container** from this folder, print one
`RESULT test=<name> k=v ...` line per trial and append a CSV under `results/` (gitignored; the folder is
bind-mounted, so the host sees it as `catkin_ws/src/amr_navigation/tools/mini_sim/results/`).

Frames: ROS `map` = robot spawn (frame of `config/locations_mini_arena.yaml`, `config/arena_mini_geometry.yaml`
and the `maps/mini_arena_*` maps). Arena layout: `.agents/report-sonnet-unity-a1.md` / the geometry yaml.
`-startPose x,y,yawdeg` is in that frame; `/odom` and `/ground_truth/odom` both start at it, so they compare
directly. AMCL takes the same start, **yaw in rad** (`initial_pose_a`).

## 0. Common setup

Container shell (each command in its own shell / `docker exec -d`):
```bash
docker exec -it ros1_amr_core bash
source /opt/ros/noetic/setup.bash; source /catkin_ws/devel/setup.bash
cd /catkin_ws/src/amr_navigation/tools/mini_sim

# A. robot interface: roscore + ROS-TCP endpoint (0.0.0.0:10000) + laser TF + scan filter (/scan -> /scan_filtered)
roslaunch amr_navigation mini_bringup.launch sim:=true
```
Host (Git Bash or PowerShell), player, headless (drop `-batchmode -nographics` for the 1280x720 window); kill with
`taskkill //F //IM MiniArena.exe` (Git Bash) or `Stop-Process -Name MiniArena`:
```bash
cd Unity/.build/mini_arena
./MiniArena.exe -batchmode -nographics -logFile $PWD/player.log [-startPose x,y,yawdeg] [-wheelOdom 0|1] \
               [-scanNoise 0.01] [-obstacle 0|1] [-timeScale 1]
```
Check: `rostopic hz /scan /odom /ground_truth/odom /lift_state` (10 / 50 / 20 / 10 Hz) and the first
`[MiniSimArgs]` lines of `player.log` (a bad argument is logged there and skips the rest).

Gyro (task mini-speed-imu): `-imu 1 [-imuPreset calibrated|pessimistic]` adds `/imu` (100 Hz) and moves the wheels
to `/wheel_odom` with no odom TF. Then ROS must start the EKF (`use_imu:=true` on mini_bringup / warehouse_autonav),
which publishes `/odom` + odom TF. Without `-imu 1` keep `use_imu:=false` (else two `/odom` or none). Always add
`-wheelOdom 1` with `-imu 1`, or `/wheel_odom` is ground truth and the gyro test proves nothing.

For navigation tests add (container, after A; the map server needs nothing from Unity):
```bash
# B. map_server + AMCL on the mini default map (or another: map_file:=...), start = player -startPose
roslaunch amr_navigation warehouse_localization.launch robot_profile:=mini initial_pose_x:=0 initial_pose_y:=0 initial_pose_a:=0
# C. move_base (TEB, mini costmaps) + velocity_gate + scan_clearing
roslaunch amr_navigation warehouse_navigation.launch robot_profile:=mini
```
Or everything in one (bridge + robot_state_publisher + filter + AMCL + move_base [+ mission]); do **not** also
run `mini_bringup` then:
`roslaunch amr_navigation warehouse_autonav.launch robot_profile:=mini [launch_mission:=true package:=...]`.

Maps (see `maps/README.md`): `mini_arena_ref` / `mini_arena_ref_pallets` are drawn from
`config/arena_mini_geometry.yaml` by `python3 make_placeholder_map.py` (re-run it after the Unity builder rewrites
the geometry); `mini_arena_01` is the gmapping map (`roslaunch amr_navigation warehouse_mapping.launch
robot_profile:=mini` with the player at the spawn, drive a closed loop, then `rosrun map_server map_saver -f
/catkin_ws/src/amr_navigation/maps/mini_arena_01`).

## Test 2: teleop vs ground truth (`teleop_odom_check.py`)
Setup A only (nothing else may publish `/cmd_vel`). Player in open space with 1.3 m free ahead:
```bash
./MiniArena.exe -batchmode -nographics -logFile $PWD/p.log -startPose 0.3,0,0 -wheelOdom 1 -obstacle 0
python3 teleop_odom_check.py --tag wheel1          # 1.0 m at 0.10 m/s, then 360 deg at 0.5 rad/s
```
`RESULT test=teleop_straight ... pos_err_m yaw_err_deg gt_travel_m` and `test=teleop_spin360 ... gt_drift_m`.
Repeat with `-wheelOdom 0` as a sanity run (errors ~0).

Odometry calibration (`odom_cal_check.py`, Unity brief #6; same setup): spins and straight runs closed on ground
truth, giving per leg the odom/truth ratio and the effective track / wheel radius that would null it.
```bash
python3 odom_cal_check.py --track 0.2012 --radius 0.0325 --tag cal \
    spin:360@0.35 spin:-360@0.35 line:0.8@0.1 line:-0.8@0.1 step:180@0.5   # step = hard start/stop, closed on /odom
```
Appends `results/odom_cal.csv`. Pass `--track/--radius` = what the player integrates with (prefab: 0.2012 / 0.0325;
player overrides `-odomTrack <m> -odomRadius <m>`, 0 = prefab).

Mission turn accuracy (`turn_check.py`, ROS brief #7; same setup): runs the mission's own in-place turn
(`MoveToPointController.navigate_to` where the robot stands, as `Rack Staging (turn)`) and compares the odom yaw
change with ground truth (`err`, deg; the dock line is held in odom, so this is the line error the turn adds).
`--mini` takes `max_angular` / `min_angular` / `angular_accel` from `mission_mini.yaml`, or set them explicitly.
`--amcl` (with `warehouse_localization` running) also reports AMCL's map->odom yaw change and the residual if the
mission re-took map->odom after the turn. `--icp` runs the mission's scan-match correction
(`scan_match.turn_correction`, 20 scans of `/scan_filtered` averaged per beam before and after each turn) and
reports `icp_d` / `icp_resid` (the dock-line error left); `--dump <file>` keeps the point sets (JSON lines) for
offline tuning. The mission (`~turn_match`, mini only) turns 180 deg in two matched 90 deg halves, so test with
90 deg legs:
```bash
python3 turn_check.py --mini --tag ramp 180 -179 180 -179
python3 turn_check.py --max-angular 0.5 --min-angular 0.42 --angular-accel 0 --tag old 180 -179
python3 turn_check.py --mini --icp --dump /tmp/icp.jsonl --tag icp90 90 90 -90 -90
```
Appends `results/turn_check.csv` (columns differ with `--amcl` / `--icp`: an older file is renamed `.old<N>`).
`pose_log.py --out <csv>` logs `/ground_truth/odom` next to `/odom` (10 Hz) during a mission, to split a docking
miss into turn and detection error.

## Test 3: self-hits and blind arc (`scan_selfhit_check.py`)
Setup A. Robot still, nothing real within 0.25 m of the lidar:
```bash
./MiniArena.exe -batchmode -nographics -logFile $PWD/p.log -startPose 1.0,0,0 -obstacle 0 [-scanNoise 0.01]
python3 scan_selfhit_check.py --tag noise0
```
Pass = no finite return < 0.25 m in `/scan_filtered`. Reports the raw self-hit sectors (deg), the masked
blind arc and the clear field (expected ~218 deg).

## Test 4: AMCL goal sweep (`amcl_goal_sweep.py`)
Setup A + B + C, player `-obstacle 0` (start at the spawn, or pass the same pose to AMCL):
```bash
./MiniArena.exe -batchmode -nographics -logFile $PWD/p.log -obstacle 0 [-wheelOdom 1]
python3 amcl_goal_sweep.py --n 15 --tag wheel1     # goals: goals_mini_arena.yaml (map frame)
```
Per goal: `goal_err_m` (ground truth vs goal; pass <= 0.06), `amcl_err_m` / `amcl_yaw_err_deg` (AMCL vs ground
truth), move_base state and time. `--set-initial x,y,yawdeg` re-initialises AMCL first.

## Test 5: docking sweep (`dock_trial.py` + `dock_sweep.ps1`)
The pose is reset per trial by restarting the player with `-startPose` = the rack stage pose of the package
(dock stop + standoff 0.45 m, dock heading) shifted `lat` mm left of the pallet axis and turned `yaw` deg.
Each trial runs the existing docking path, `test_dock_reverse.launch robot_profile:=mini skip_staging:=true
stop_after_insert:=true` (entry lift, line-following reverse, entry check + retries), on `/odom` only, then
(unless `--no-lift`) lifts to the pick height (entry + `pick_rise`: tier 1 q 0.045, tier 2 q 0.153) via
`/lift_cmd` and checks the pallet rose.

Setup A only (keep it running for the whole sweep). Host, PowerShell:
```powershell
cd CollaborativeAMRStockerization\catkin_ws\src\amr_navigation\tools\mini_sim
pwsh -File dock_sweep.ps1 -Package package_3 -WheelOdom 0 -Tag gt       # 7 lat x 5 yaw = 35 trials
pwsh -File dock_sweep.ps1 -Package package_3 -WheelOdom 1 -Tag wheel
pwsh -File dock_sweep.ps1 -Package package_4 -WheelOdom 0 -Tag gt_t2      # tier 2 (pick level from the height)
```
Defaults: `-Lats 0,5,-5,10,-10,15,-15` (mm) `-Yaws 0,2,-2,4,-4` (deg), `-TimeScale 1`, `-ScanNoise 0`.
`-Lats` / `-Yaws` are comma-separated strings (e.g. `-Lats "10,-10" -Yaws 0`), which works with `pwsh -File`.
The script kills any running MiniArena.exe first: two players on the endpoint interleave their ground truth.
`-TimeScale 2` was checked live (brief #4): the 0/0 trial matches x1 within 0.5 mm.
One trial by hand (container, player already started at the printed pose):
```bash
python3 dock_trial.py package_3 --lat-mm 10 --yaw-deg -2 --print-start-pose   # -> x,y,yawdeg for -startPose
python3 dock_trial.py package_3 --lat-mm 10 --yaw-deg -2 --tag gt
```
Ground truth from the player (JSON `std_msgs/String`, parsed by `gt_json.py`):
- `/ground_truth/pallets` `{"Mini_Pallet_A1_T1": [x, y, z, yaw_deg], ...}`: key = the locations `unity:`
  field without `Pallets/` (package -> key via `locations_mini_arena.yaml`).
- `/ground_truth/fork_contacts`: cumulative contact starts per `"<robot link>|<object>"` pair, plus `max_impulse`.
  The trial snapshots both before the run, after the insertion and after the lift, and judges the differences.

Success = all of:
- docking node COMPLETE; ground truth lateral error of drive_center and of the fork tips <= 5 mm, yaw error
  <= 2 deg, depth within 20 mm of the dock stop (`pallet_dock_offset` 0.19: carriage 9.5 mm outside the rack);
- pallet not pushed before the lift: moved <= 3 mm and <= 1 deg (`pallet_dx_mm`, `pallet_dy_mm`, `pallet_dyaw_deg`);
- no new bad contact: during insertion `*_fork_link|*Runner_*`, `*|*LoadBox`, `mast_link|*`,
  `fork_carriage_link|*`, `*|*Post_*`; during the lift the same except `*_fork_link|*TopDeck` (that is the pick).
  Other new pairs (e.g. a wheel against a wall) are listed in `new_contacts` but do not fail the trial;
- with the lift: the pallet rose >= 5 mm (`pallet_rise_mm`, expected ~10).
CSV columns added: `new_contacts`, `bad_contacts` (`pair:n;...`), `max_impulse` (N*s), `pallet_dx/dy_mm`,
`pallet_dyaw_deg`, `pushed`, `pick_q`, `pallet_rise_mm`, `lifted`. A missing topic (older player) gives `n/a`
instead of a failure. `--pallet-topic` / `-PalletTopic` switches to a legacy Odometry / PoseStamped pose topic.
If `results/dock_sweep.csv` has the old columns it is renamed to `dock_sweep.csv.old1` first.
Packages (from `locations_mini_arena.yaml`): tier 1 `package_2` (A2), `package_3` (A1), `package_5` (B1);
tier 2 `package_1` (A3), `package_4` (A1, above package_3), `package_6` (B2).

## Test 6: full mission (`mission_check.py`)
Player at the spawn (`-obstacle 1` for the dynamic obstacle run), then in the container (no `mini_bringup`):
```bash
roslaunch amr_navigation warehouse_autonav.launch robot_profile:=mini launch_mission:=true package:=package_2   # tier 1
python3 mission_check.py --package package_2 --tag tier1        # start right after the launch
```
Then restart the player and repeat with `package:=package_1` (tier 2, `--tag tier2`). The station defaults to
`station_1`; the mission uses `config/mission_mini.yaml` (heights, detectors, dock path) and
`config/locations_mini_arena.yaml`. Picked slots are remembered on the master across runs: after restarting the
player, reset them with `rosparam set /warehouse_inventory/empty "[]"`.
Success = the mission logs `SUCCESS: MILESTONE 2 MISSION COMPLETE!`, ground truth ends at the station stage
(<= 0.10 m), and the picked pallet (`/ground_truth/pallets`) rests on the station: centre within 0.03 m of the
station centre (`station_dock_offset` = `pallet_dock_offset` = 0.19 centres it) and base within 10 mm of the
0.12 m top (`deposit_err_m`, `deposit_dz_m`), and no bad contact during an insertion. Insertions (rack pick and
station deposit) are the windows from the docking node's `STARTING PALLET REVERSE DOCKING` to `PALLET DOCK
COMPLETE/FAILED`; inside them the dock_trial insert rules apply (`insert_contacts`, `insert_bad_contacts`). Contacts
over the rest of the run (driving, lifting, carrying on the deck) are reported only (`new_contacts`,
`other_flagged_contacts`, `max_impulse`).

Dock line-up (task dock-lineup, mini only, `config/mission_mini.yaml`): before each reverse (rack and station)
`dock_reverse` drives forward along the dock line when the start is > `pre_align_tol` (4 mm) or `pre_align_yaw`
(2 deg) off, at most `pre_align_max` (0.30 m), and logs `[<label>] PRE-ALIGN: lateral a -> b mm, yaw c -> d deg,
x m`. The reverse tilt is clamped to `dock_max_tilt` (5 deg) and after the entry check it steers with
`lat_gain_inner` (1.5) so the fork tips do not swing in the pocket. xstack / legacy defaults keep all three off.
Task dock-bounded (`bound_pre_stage: 1`): no forward move in the dock (pre-align at `pre_align_speed`, retry
pull-out, which now line-follows too) passes the pre-stage point (standoff + approach = 0.75 m from the dock
target); it stops 0.02 m short and logs `FORWARD LIMIT reached`, and the PRE-ALIGN line gains `| along a / limit b m`.
Diagnose a rack insertion with `fork_yaw_trace.py` (log + `pose_log.py --rate 20` CSV + `/ground_truth/pallets`).

## Walker safety (`walker_cross_check.py`)
Setup A + B + C, player `-obstacle 1`. Sends move_base goals across the walker line and counts every new
`<robot link>|Mini_Obstacle` contact start from `/ground_truth/fork_contacts`; pass = 0 contacts and all goals
SUCCEEDED. Walker lane x 2.60; default drive x 2.00 <-> 3.40 on lanes y -0.6 / -0.3 / 0.0:
`python3 walker_cross_check.py --rounds 4`; mission-like tour (Rack A approach, station approach, Rack B approach):
`python3 walker_cross_check.py --rounds 5 --goals "4.40,0.0,0;0.30,0.46,90;3.975,-0.46,270;1.0,0.0,180"`.
Results: `results/walker_cross.csv`.

## Offline: detection under lidar noise (`detect_noise_eval.py`)
No ROS / Unity needed (host: `uv run --with pyyaml python detect_noise_eval.py [--trials 40] [--tune]`). It ray casts
the Mini_Arena scene at the scan plane (`in_scan` solids of `config/arena_mini_geometry.yaml`, as the maps), adds Gaussian range
noise (`--sigmas 0,0.005,0.01,0.02`), puts the robot at every package's (and the station's) detection stage with
lateral / yaw offsets, gives the detector an expected pose with an AMCL-like error, runs the mission's own detector and
`aggregate_detections` over the configured number of scans, and reports detection rate and p95 lateral / depth / yaw /
"fork" error (dock-line offset over the fork engagement). `--tune` tries the candidate settings at the bottom of the
script. Output: `results/detect_noise_eval.csv`. The mini values in `mission_mini.yaml` (`rack_legs`, `load_face`,
`station_detect`, `detect_agree`) come from it.

## Results
`results/teleop_odom.csv`, `scan_selfhit.csv`, `amcl_goals.csv`, `dock_sweep.csv` (+ `dock_*.log` roslaunch
output and `player_*.log` per trial), `mission.csv`. Summarise into `plans/mini-sim/results.md`.

## Real robot
`roslaunch amr_navigation mini_bringup.launch sim:=false` sets `/use_sim_time` false; pass
`use_sim_time:=false` to `warehouse_localization` / `warehouse_navigation` / `warehouse_mapping` /
`warehouse_autonav` too (they default to true for the sim).
