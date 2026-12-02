# Milestone 1 — Summary

**Status:** complete (last commit 2026-10-05). Git tag: `milestone-1`.
**Unity counterpart:** `amr_ware_house`, branch `Milestone1_Hoa`, scene `Assets/Scenes/Milestone_1.unity`.

## Goal
A stacker AMR in Unity, controlled by ROS 1 Noetic in Docker, that drives to a point, reverse-docks into a pallet rack, lifts a pallet, carries it down a corridor and deposits it on a staging station.

## What was built
| Capability | Where | Launch |
|---|---|---|
| Unity <-> ROS bridge (TCP 10000) | `ROS-TCP-Endpoint`, `unity_bridge.launch` | `roslaunch amr_navigation unity_bridge.launch` |
| 3-phase point-to-point controller | `move_to_point.py` | `move_to_point.launch` |
| Precision reverse docking / undocking | `docking.py` | `docking.launch`, `test_dock_reverse.launch`, `test_undock_reverse.launch` |
| Velocity-ramped mast lift | `lift.py`, `lift_node.py` | used by the missions |
| Full 11-step replenishment mission | `milestone1_mission.py` | `milestone1.launch` |
| Navigation stack groundwork (gmapping/AMCL/move_base lessons) | `docs/lessons/` | `move_base.launch` |

## Demo
1. `docker compose -f docker/docker-compose.<ubuntu|windows>.yml up -d`, then `docker exec -it ros1_amr_core bash`.
2. `roslaunch amr_navigation unity_bridge.launch` (inside the container).
3. In Unity open `Milestone_1.unity` and press Play.
4. In a second container shell: `roslaunch amr_navigation milestone1.launch` (options `pick_level:=bottom|top|shelf`).
Expected: the robot docks at the rack, lifts the pallet 20 mm, drives to the station at (13.0, 0.0), deposits it, undocks and lowers the mast.

## Tests
```bash
source /opt/ros/noetic/setup.bash
python3 -m unittest discover -s /catkin_ws/src/amr_navigation/tests -p "test_*.py"
```
Covers `test_move_to_point.py` and `test_docking.py`.

## Known limits (carried into Milestone 2)
- Fixed waypoints, no obstacle avoidance in the mission (move_base only in lessons).
- Pallet and station positions are hard-coded, no perception.
- About 15% turn-rate error at 0.1 rad/s in Unity (see `docs/lessons/daily.md`).

## Reports
Weekly progress PDFs are indexed in [Reports/README.md](Reports/README.md).
