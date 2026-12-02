# Milestone 2 — Summary

**Status:** complete. Git tag: `milestone-2`. Built on `Milestone_1` (29 commits on top).
**Unity counterpart:** `amr_ware_house`, branch `Milestone_2`, scenes `Milestone_2.unity` (and `NewMapnoObs.unity` for the clean map).

## Goal
Make the pick-and-deliver mission robust in a realistic warehouse: dock into real rack legs at several heights, find the pallet and station with the lidar instead of fixed numbers, and let `move_base` drive the long corridors.

## What was added over Milestone 1
| Capability | Where |
|---|---|
| XStack robot profile (`drive_center` frame, footprint, 361-ray lidar) | `docs/XSTACK_ROBOT_GUIDE.md`, `robot_profile:=xstack` |
| Rack-leg docking and height-based lift / pick inventory | `docs/RACK_LEG_DOCKING_PROPOSAL.md`, `docking.py` |
| Laser pallet and station detection, named locations exported from Unity | `pallet_detect.py`, `locations.py`, `docs/pallet_detection.md` |
| Hybrid mission (`move_base` DWA corridors + precision docking) | `milestone2_mission.py`, `milestone2.launch` |
| One-click stack: bridge, AMCL, `move_base`, optional RViz and mission | `warehouse_autonav.launch` |
| Default map for the clean scene | `maps/new_map_noobs_02` |
| Contract tests for launch files and parameters | `tests/test_robot_profiles.py`, `tests/test_unification_params.py` |

## Demo
1. Start Docker (`docker/docker-compose.<ubuntu|windows>.yml`), enter `ros1_amr_core`.
2. Unity: open `Assets/Scenes/Milestone_2.unity`, press Play.
3. `roslaunch amr_navigation warehouse_autonav.launch launch_rviz:=true launch_mission:=true`
   or run only `roslaunch amr_navigation milestone2.launch`.

## Tests
```bash
python3 -m unittest discover -s /catkin_ws/src/amr_navigation/tests -p "test_*.py"
```
56 test methods in 6 files. The four ROS-free files (docking, locations, move_to_point, pallet_detect; 36 tests) were re-run on branch creation and pass. The two launch-contract files need `roslaunch` (Docker).

## Known limits (addressed in Milestone 3)
- Local planner is DWA and loops or stalls near dynamic obstacles.
- No dynamic obstacle handling (people / moving vehicles).
- Station detection tolerance relies on AMCL error under about 0.20 m.
- Milestone 3 files that were here (`milestone_3_*` maps) live on the Milestone 3 branch instead.

## Reports
`docs/Reports/` holds the weekly PDFs including `07_WeeklyReport_20102026.pdf`. (`07_WeeklyReport_13102026.pdf` exists only on the old `milestone2_issue_hoa` branch.)
