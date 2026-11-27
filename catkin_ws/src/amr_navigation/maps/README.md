# Saved training maps

`milestone_1_01` was captured from live Unity `/scan` with gmapping on 2026-10-04
for the XStack `Milestone_1` scene. Capture route: a complete turn at the starting
pose, an 8 m forward aisle traverse, then another complete turn. Resolution is
0.05 m. Coverage is limited to observed space; unknown/occluded aisles are not
certified free. AMCL initialization and three DWA goals in the mapped area were
verified. See `docs/XSTACK_VERIFICATION.md` for results.

`warehouse_training_01` is the separate legacy `WarehouseTraining` map.

Save map_saver output here so it survives container replacement via the workspace bind mount.
Use a new filename for each subsequent run, e.g.
`warehouse_training_01.pgm` and `warehouse_training_01.yaml`.

The PGM stores occupancy pixels; the YAML stores image path, resolution, origin, and thresholds.
Keep each pair together. These are outputs of a completed mapping run, not the Unity warehouse scene.

`new_map_noobs_01` was captured with gmapping on 2026-10-26 for the XStack Variant in `NewMapnoObs`
(no static clutter, 8 `Rack-DetectReady2` racks, lidar 361 rays at ~0.04 m). At that height racks show
as rows of floor-runner posts. Matches `config/locations_milestone_3.yaml` exported from the same scene.

`new_map_noobs_02` (2026-10-26) replaces `_01` as the xstack default after the `NewMapnoObs` layout changed
(racks removed from the top-right and bottom rows, small floor obstacles added). The station room is fully
explored this time. Pair it with a `locations_milestone_3.yaml` exported from the same saved layout.

`new_map_noobs_03` (2026-11-10) replaces `_02` as the clean static map for Milestone 3 navigation.
Mapped with gmapping with obstacles removed/disabled, ensuring corridors and aisles are clean free space
for global path planning.

XStack Mini, Unity `Mini_Arena` (6 x 3 m, `robot_profile:=mini`, 2026-11-27). Map frame = robot spawn, the frame
of `config/locations_mini_arena.yaml` and `config/arena_mini_geometry.yaml`. All at 0.025 m.
- `mini_arena_ref`: drawn by `tools/mini_sim/make_placeholder_map.py` from the `in_scan` solids of
  `config/arena_mini_geometry.yaml` (walls, rack posts, station, static boxes; no pallets). Regenerate it when the
  Unity builder rewrites the geometry (`tests/test_mini_harness.py` fails until you do).
- `mini_arena_ref_pallets`: the same plus the pallet parts in the scan plane (tier-1 load boxes).
- `mini_arena_01`: gmapping of the arena (task mini-arena6 R2b), if present.
The `warehouse_localization` / `warehouse_autonav` mini default is the map that tracked best in the R3 AMCL
comparison (`.agents/report-sonnet-ros-b1.md`).
