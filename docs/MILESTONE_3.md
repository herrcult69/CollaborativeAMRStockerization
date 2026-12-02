# Milestone 3 — Summary

**Status:** complete. Git tag: `milestone-3`. Built on `Milestone_2`; same tree as `main` after PR #7 (`milestone3-stable-v2`, 2026-11-14).
**Unity counterpart:** `amr_ware_house`, branch `Milestone_3`, scenes `Milestone_3.unity` (with the HumanWalker crossing obstacle) and `Milestone_3_NoObstacles.unity`.
**Next:** the mini XStack physical demo is developed on its own branch after this point.

## Goal
Let the robot share the warehouse with people and moving vehicles: replace DWA with TEB, add a safety layer that slows or stops for static and dynamic obstacles, and tune TEB so it can go around obstacles without looping or stalling.

## What was added over Milestone 2
| Capability | Where |
|---|---|
| Local planner switched from DWA to TEB | `config/teb_warehouse.yaml`, `launch/move_base.launch` |
| Costmap update rates tuned for lower CPU, trail clearing for moving obstacles | `config/*costmap*.yaml`, `scripts/scan_clearing.py` |
| Velocity gate between `move_base` and the robot (`/cmd_vel_nav` → `/cmd_vel`) | `scripts/velocity_gate.py`, `src/amr_navigation/gate_logic.py` |
| Dual shield: inner stop rectangle (≤ 0.20 m, HOLD) + outer half-ellipse slow-down; optional flank shield | `docs/VELOCITY_GATE.md` |
| Crossing threat detection: stop-and-wait for objects moving into the corridor | `gate_logic.py`, shield markers in RViz |
| Spin-first heading lock, TEB band monitor (S3b reinit), GIVEUP with global-costmap blocker | `docs/VELOCITY_GATE.md` |
| Performance profiles `perf:=smooth` / `perf:=laptop` | `config/perf_smooth.yaml`, `config/perf_laptop.yaml`, `docs/TUNING.md` |
| Diagnostics: `nav_diag` telemetry, recorder, perf probe | `tools/nav_diag.py`, `tools/record_diag.sh`, `scripts/perf_probe.sh` |
| Milestone 3 maps and locations | `maps/milestone_3_01`, `maps/milestone_3_02`, `config/locations_milestone_3.yaml`; default map `new_map_noobs_03` |

## Final TEB values (key ones)
| Param | Value | Why |
|---|---|---|
| `max_vel_x` | 0.35 m/s | raised from 0.25 once the gate handled safety |
| `max_vel_x_backwards` | 0.10 m/s | must stay above `penalty_epsilon` |
| `max_vel_theta` | 0.45 rad/s | less wobble |
| `acc_lim_x` | 0.5 m/s² | |
| `min_obstacle_dist` / `inflation_dist` | 0.15 / 0.30 m | 0.84 m and 1.00 m gaps feasible, 0.65 m stays blocked |
| `weight_obstacle` | 30 | |
| `enable_homotopy_class_planning` | false | CPU; one class avoids flip-flopping |
| `include_dynamic_obstacles` | false | dynamic obstacles handled by the velocity gate instead |
| `dt_ref`, `no_inner_iterations` | 0.3, 3 | CPU |

Full parameter list and tuning recipes: `docs/TUNING.md`. Investigations: `docs/TEB_LOCKON_INVESTIGATION.md`, `docs/ghost-obstacle-problem-ticket.md`.

## Demo
1. Start Docker (`docker/docker-compose.<ubuntu|windows>.yml`), enter `ros1_amr_core`.
2. Unity (branch `Milestone_3`): open `Assets/Scenes/Milestone_3.unity`, press Play.
3. `roslaunch amr_navigation warehouse_autonav.launch launch_rviz:=true perf:=smooth` (use `perf:=laptop` on a weak machine), then send a goal in RViz. Shields show under `/velocity_gate/shields`.

## Tests
```bash
python3 -m unittest discover -s /catkin_ws/src/amr_navigation/tests -p "test_*.py"
```
139 test methods in 8 files. The gate tests (`test_gate_logic.py` 81, `test_gate_rates.py` 2) were re-run on branch creation and pass. The other files need ROS (run them in Docker).

## Known limits
- TEB does not predict obstacle motion; the gate stops and waits rather than overtaking a crossing person.
- A HOLD longer than 10 s gives up and blocks that path in the global costmap.
- Tuned for the simulated XStack; the physical mini XStack needs its own profile.
