# Two-level racks

The warehouse has two storage racks with **two levels** at the north wall. They test the
capability rules of the fleet: a low deck that both robots reach, and a high deck that only the
high-lift robot reaches.

```
y = 6.0   ─────────────── north wall ───────────────
          ┌──────┐  ┌────┐ ┌────┐ ┌────┐  ┌──────┐
y = 4.8   │RACK_W│  │SH_1│ │SH_2│ │SH_3│  │RACK_E│      front faces (LiDAR sees them)
          └──────┘  └────┘ └────┘ └────┘  └──────┘
x =        -5.2      -3.0    0.0    3.0     5.2
```

## Geometry (`warehouse.sdf`, model `north_racks`)

| Part | Size | Why |
|---|---|---|
| Bay | 1.4 m wide (x), 1.2 m deep (y, 4.8 to 6.0) | the pallet is 0.8 x 0.8 m: 0.3 m free on each side and 0.3 m behind it |
| Lower deck | solid block, top at **0.30 m** | the Mecanum robot (lift 0.45 m) needs a fork top of 0.30 + 0.12 = 0.42 m |
| Upper deck | slab, top at **1.30 m** | clearance above a load on the lower deck: 1.25 − 1.00 = 0.25 m. The high-lift robot (2.0 m) needs 1.42 m |
| Posts | four, 0.08 m, 2.0 m high | at the corners (the gap between the front posts is 1.3 m) |

The front of the upper deck is flush with the lower block. The 2D LiDAR (0.12 m) sees that face
for both levels, thus the face check of the placement is the same as for `SHELF_01..03`. The load
pose is at y = 5.3 for both levels (the pallet front is 0.1 m behind the face, as on the shelves),
therefore the placement code did not change for the geometry. The racks are at x = ±5.2: the robot
at the staging pose needs a free turning circle of about 1.5 m, and the east rack (x = 6.8) would be
inside the circle for a rack at x = 5.8.

## Destinations (`warehouse_mission.yaml`)

| Destination | Pose x | Deck | Robots |
|---|---|---|---|
| `RACK_W_LOW` | −5.2 | 0.30 m | both |
| `RACK_W_HIGH` | −5.2 | 1.30 m | high-lift only |
| `RACK_E_LOW` | 5.2 | 0.30 m | both |
| `RACK_E_HIGH` | 5.2 | 1.30 m | high-lift only |

The coordinator estimates the fork height of a task as `surface_height + lift_margin` and gives
a task only to a robot with `max_lift_height` ≥ that value (`fleet.yaml`). Thus `RACK_*_HIGH` is
unassignable for the Mecanum robot without any extra rule. Tests: `test_fleet_config.py` and
`test_robot_types.py`.

## The racks mission

`warehouse_mission_racks.yaml` extends the default mission (`extends:`: only `boxes` differ):

| Box | From | To | Who |
|---|---|---|---|
| BOX_D | PICK_01 | `RACK_W_HIGH` | high-lift only |
| BOX_E | PICK_02 | `RACK_E_LOW` | both |
| BOX_F | PICK_03 | `RACK_W_LOW` | both |

```bash
ros2 launch forklift_bringup multi_sim.launch.py mission:=racks start_mission:=true
```

`mission:=<name>` selects `warehouse_mission_<name>.yaml`, or a path. The launch sets the
environment variable `FORKLIFT_MISSION_FILE`, which `default_mission_path()` reads (all nodes of
the launch use it). The QR payload of a box contains its destination, thus the variant has its own
box ids and its own Gazebo load models (`qr_load_box_d..f`, made by
`scripts/generate_load_models.py`, which now covers all variants).

## What is different on the upper deck

* **No camera check of the placement.** The camera is at 2.0 m and looks 40° down. From the
  staging pose the QR code of a load on the upper deck (z = 1.70 m) is above the top of the image
  (the camera sees codes from 0 to about 1.0 m height). `camera_verify: false` in the destination
  skips that step. What remains: the LiDAR face check before the insertion, the lift effort after
  the release (the load stays) and after the retraction (the load does not come back). The
  placement error is `NaN` (nobody measured it). The ground truth of the simulator measures it in
  the experiments.
* **Pickups from a rack are not possible yet.** All boxes start on the floor (`PICK_01..03`).
  The next step needs a camera that sees the upper deck (the QR code of a load at 1.70 m is out of
  the view of the fixed camera), and the pickup skill needs the deck height.
* **`RACK_E_HIGH` is not usable while the Mecanum robot is parked.** Its staging pose (5.2, 2.72)
  is 2.7 m north of the home of the Mecanum robot (5.0, 0.0). The high-lift robot comes from the
  pickup row and its route passes the side of the parked robot. The collision monitor (footprint
  with the long forks) stops it there for about 90 s, then the placement skill times out in
  `align` (two runs: with all three boxes, and with `BOX_F` alone). `RACK_E_LOW` works with the
  Mecanum robot because it starts at its home. The same would hold for a robot that must reach
  the west rack while the other robot is parked at (-6, 0). Possible fixes: other home positions,
  or a coordinator that asks the parked robot to move.

## The map

`maps/warehouse.pgm` was made by SLAM before the racks existed. The outline of both racks (front
face and sides, inside unknown like the shelves) is drawn into the image. Run
`scripts/build_map.py` to replace it with a scan of the real world.

## Results (Gazebo, 2026-11-26, one run, ground truth of the simulator)

`mission:=racks`: **3/3 boxes delivered in 145 s** (4 conflicts, all resolved).

| Box | Destination | Robot | Error (x, y) | Distance | Height of the pallet bottom |
|---|---|---|---|---|---|
| BOX_D | `RACK_W_HIGH` | forklift_1 (high-lift) | +2.3, +5.2 cm | 5.7 cm | 1.300 m |
| BOX_E | `RACK_E_LOW` | forklift_2 (Mecanum) | +7.7, −1.4 cm | 7.8 cm | 0.300 m |
| BOX_F | `RACK_W_LOW` | forklift_2 (Mecanum) | +3.0, −4.4 cm | 5.4 cm | 0.300 m |

The allocator gave `BOX_D` to the high-lift robot (the only one that reaches 1.42 m) and the
other two boxes to the Mecanum robot. The camera check was done for the lower decks (3 and 8 cm)
and skipped for the upper deck. The errors are about the same as on the shelves (about 5 cm). One
run only: no statistics yet.
