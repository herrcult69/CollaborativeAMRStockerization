#!/usr/bin/env python3
"""
Placeholder map maps/mini_dorm_01.{pgm,yaml} for the Unity Mini_Dorm scene, drawn from the scene builder
constants (Unity/amr_ware_house/Assets/Editor/MiniDormBuilder.cs) so AMCL can run before a gmapping map exists.
Replace it with the gmapping map of the scene (plan runbook step 12).

Frames: arena frame = near-left floor corner (0, 0), ax along ARENA_W, ay along ARENA_L (Unity X = ax, Z = ay).
ROS map frame = robot spawn, facing +ay (same as config/locations_mini_dorm.yaml):
    map_x = ay - START_Y,   map_y = START_X - ax
map_server ignores the origin yaw, so the image is drawn directly in map axes (columns +x, rows up = +y).

Drawn: what the scan plane (0.0775 m) sees: walls, rack posts, station, static box, and the load boxes of the
tier-1 pallets (z 0.06-0.11; tier-2 loads and all pallet runners/decks are off the scan plane). Not drawn: the
dynamic obstacle. The tier-1 loads are drawn although they can be picked: for likelihood-field AMCL an unmapped
object in the scan hurts (test 4: the load faces between the Rack A posts pulled AMCL one 0.25 m bay), while a
mapped object that is gone costs almost nothing.

Usage: python3 make_placeholder_map.py [maps_dir]   (default: ../../maps next to this file)
"""
import os
import sys

# ---- MiniDormBuilder.cs constants (keep in sync after re-measuring the room) ----
ARENA_W, ARENA_L, WALL_T = 1.8, 3.0, 0.005
RACK_A_X0, RACK_B_Y0, RACK_B_ENABLED = 0.15, 1.75, True
STATION_Y, STATION_W, STATION_D = 0.50, 0.30, 0.20
STATIC_BOX_X, STATIC_BOX_Y, STATIC_BOX_SIZE = 0.45, 1.65, 0.20
START_X, START_Y = ARENA_W / 2.0, 0.35
POST, BAY_PITCH, RACK_DEPTH, LEG_OFFSET = 0.030, 0.25, 0.20, 0.10
LOAD_W, LOAD_D = 0.175, 0.150                       # load box (along the rack, deep)
RACK_A_LOADS = ((0, 1), (0, 2), (1, 1), (2, 2))     # (bay, tier), MiniDormBuilder.RackALoads
RACK_B_LOADS = ((0, 1), (1, 2))                     # MiniDormBuilder.RackBLoads

RES, MARGIN = 0.025, 0.20
WALL_DRAWN = RES   # walls are 5 mm foam board; draw one cell outside the boundary so the inner face is exact


def rack_posts(centre_ax, centre_ay, bays, along_ax):
    """Post squares (ax0, ax1, ay0, ay1) of a rack centred at (centre_ax, centre_ay); along_ax: bays run along ax."""
    post_z = LEG_OFFSET - POST / 2.0
    boxes = []
    for i in range(bays + 1):
        u = (i - bays / 2.0) * BAY_PITCH
        for v in (-post_z, post_z):
            cx, cy = (centre_ax + u, centre_ay + v) if along_ax else (centre_ax + v, centre_ay + u)
            boxes.append((cx - POST / 2, cx + POST / 2, cy - POST / 2, cy + POST / 2))
    return boxes


def obstacles():
    """Occupied boxes in the arena frame: (ax0, ax1, ay0, ay1)."""
    length = lambda bays: bays * BAY_PITCH + POST
    boxes = rack_posts(RACK_A_X0 + length(3) / 2.0, ARENA_L - RACK_DEPTH / 2.0, 3, along_ax=True)
    if RACK_B_ENABLED:
        boxes += rack_posts(ARENA_W - RACK_DEPTH / 2.0, RACK_B_Y0 + length(2) / 2.0, 2, along_ax=False)
    boxes.append((0.0, STATION_D, STATION_Y - STATION_W / 2, STATION_Y + STATION_W / 2))
    h = STATIC_BOX_SIZE / 2.0
    boxes.append((STATIC_BOX_X - h, STATIC_BOX_X + h, STATIC_BOX_Y - h, STATIC_BOX_Y + h))
    return boxes + tier1_loads()


def tier1_loads():
    """Load boxes of the tier-1 pallets (arena frame). Pallet centres follow MiniDormBuilder.LoadRack: bay offset
    (bay - (bays - 1) / 2) * BAY_PITCH along the rack's local x; Rack A is turned 180 deg (local x = -ax), Rack B
    270 deg (local x = +ay)."""
    length = lambda bays: bays * BAY_PITCH + POST
    boxes = []
    a_ax, a_ay = RACK_A_X0 + length(3) / 2.0, ARENA_L - RACK_DEPTH / 2.0
    for bay, tier in RACK_A_LOADS:
        if tier == 1:
            cx = a_ax - (bay - 1.0) * BAY_PITCH
            boxes.append((cx - LOAD_W / 2, cx + LOAD_W / 2, a_ay - LOAD_D / 2, a_ay + LOAD_D / 2))
    if RACK_B_ENABLED:
        b_ax, b_ay = ARENA_W - RACK_DEPTH / 2.0, RACK_B_Y0 + length(2) / 2.0
        for bay, tier in RACK_B_LOADS:
            if tier == 1:
                cy = b_ay + (bay - 0.5) * BAY_PITCH
                boxes.append((b_ax - LOAD_D / 2, b_ax + LOAD_D / 2, cy - LOAD_W / 2, cy + LOAD_W / 2))
    return boxes


def arena_to_map(ax, ay):
    return ay - START_Y, START_X - ax


def map_to_arena(mx, my):
    return START_X - my, mx + START_Y


def build():
    # Map extent: arena + margin, in map axes
    xs = [arena_to_map(ax, ay)[0] for ax in (-MARGIN, ARENA_W + MARGIN) for ay in (-MARGIN, ARENA_L + MARGIN)]
    ys = [arena_to_map(ax, ay)[1] for ax in (-MARGIN, ARENA_W + MARGIN) for ay in (-MARGIN, ARENA_L + MARGIN)]
    ox, oy = min(xs), min(ys)
    w, h = int(round((max(xs) - ox) / RES)), int(round((max(ys) - oy) / RES))
    boxes = obstacles()
    rows = []
    for r in range(h):
        my = oy + (h - 1 - r + 0.5) * RES          # row 0 = top = max y
        row = bytearray()
        for c in range(w):
            mx = ox + (c + 0.5) * RES
            ax, ay = map_to_arena(mx, my)
            inside = 0.0 <= ax <= ARENA_W and 0.0 <= ay <= ARENA_L
            in_wall = (-WALL_DRAWN <= ax <= ARENA_W + WALL_DRAWN and -WALL_DRAWN <= ay <= ARENA_L + WALL_DRAWN
                       and not inside)
            occupied = in_wall or any(b[0] <= ax <= b[1] and b[2] <= ay <= b[3] for b in boxes)
            row.append(0 if occupied else (254 if inside else 205))
        rows.append(bytes(row))
    return (ox, oy, w, h), rows


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "maps")
    (ox, oy, w, h), rows = build()
    with open(os.path.join(out, "mini_dorm_01.pgm"), "wb") as f:
        f.write(b"P5\n# PLACEHOLDER mini_dorm_01 (MiniDormBuilder constants, spawn frame); replace with gmapping\n")
        f.write(b"%d %d\n255\n" % (w, h))
        f.write(b"".join(rows))
    with open(os.path.join(out, "mini_dorm_01.yaml"), "w", newline="\n") as f:
        f.write("# PLACEHOLDER until gmapping in Unity Mini_Dorm replaces it (plan runbook step 12).\n"
                "# Generated by tools/mini_sim/make_placeholder_map.py from the MiniDormBuilder.cs constants:\n"
                "# walls, rack posts, station, static box, tier-1 load boxes. Map frame = robot spawn (= arena (%.2f, %.2f),\n"
                "# facing +ay), the frame of config/locations_mini_dorm.yaml: map +x = arena +ay, map +y = arena -ax.\n"
                "image: mini_dorm_01.pgm\nresolution: %.6f\norigin: [%.6f, %.6f, 0.000000]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.196\n" % (START_X, START_Y, RES, ox, oy))
    print("mini_dorm_01: %d x %d px, origin (%.3f, %.3f)" % (w, h, ox, oy))


if __name__ == "__main__":
    main()
