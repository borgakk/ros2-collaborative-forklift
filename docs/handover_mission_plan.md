# Plan: pallet handover mission (scenario B)

Status (2026-12-18): **not built.** This page is the work order for the next task. It says what
the mission is, what the code already does, what is missing, in which order to build it, and how
to judge the result. Numbers marked *estimate* are not measured.

## 1. The mission

Three pallets stand **side by side on the upper deck** of one rack row (deck height 1.30 m, three
neighbouring bays, QR faces to the aisle). Only the high-lift robot reaches that height (fork top
1.30 + 0.12 = 1.42 m; the fast Mecanum robot has a 0.45 m lift). The three pallets must go to a
**far destination** (for example the dock ramps `OUT_1..OUT_3` at the south wall of the big hall,
deck 0.25 m). The Mecanum robot is much faster (Nav2 1.3 m/s against 1.0 m/s, MPPI with lateral
motion) but cannot reach the rack.

Therefore the work is split in two legs for each pallet:

| Leg | Robot | From | To |
|---|---|---|---|
| 1 | `forklift_1` (high-lift, differential) | upper deck of the rack | **transfer station** (a free place on the floor, in a wide aisle) |
| 2 | `forklift_2` (Mecanum, fast) | transfer station | final destination (far away) |

The high-lift robot does not drive to the far destination, and the fast robot never goes to the
rack. The legs overlap in time (a pipeline): while `forklift_2` carries pallet 1 to the dock,
`forklift_1` already takes pallet 2 from the rack.

```
time ->
forklift_1  [take 1][drive][place 1][back][take 2][drive][place 2][back][take 3][drive][place 3]
forklift_2                          [pick 1][ ----- drive ----- ][place 1][back][pick 2][ ... ]
```

Why this is interesting (to be measured, not assumed): the high-lift robot travels only the short
way rack -> station, and the fast robot travels the long way. For three high loads and a 13 m way
the first estimate is about 25 % less time (230 s against 300 s). It was never measured. The
benefit appears only if the way is long, which is why the big hall (`world:=big`) is the place for
this mission.

## 2. What the code already does (checked in the repository)

* **Pickup from a deck and placement on a deck.** `PICK_*` places with `surface_height` and
  `face_offset`; the high-lift robot takes a pallet from 1.30 m (`warehouse_mission_racks_pick.yaml`,
  `big_out`: BOX_U from `PICK_B6_HIGH`). See [racks.md](racks.md).
* **Allocation by capability.** `fleet.yaml` gives `max_lift_height`, `max_load_kg`, `speed`,
  `handling_time`; the allocator only gives a task to a robot that can lift to the pickup and the
  destination height. A pallet from 1.30 m is possible only for `forklift_1`
  ([multi_robot_coordination.md](multi_robot_coordination.md)).
* **A task is one leg.** `forklift_fleet/registry.py`: `Task(box_id, pickup_id, destination_id)`,
  states, owner, attempts, `qr_destination_id`. The coordinator sends one task to a robot as a
  `RunMission` goal.
* **Zones, conflicts and people.** Zone reservations, pull-over rules and the human guard work
  for two robots and for roaming people.
* **Boxes and places come from YAML** (`extends:` a base mission), pallet models and the world
  come from scripts: [adding_places_and_maps.md](adding_places_and_maps.md).
* **Regression tool.** `scripts/regress.py --mission <name> --world big --people 3`.

## 3. What is missing

1. **A task with two legs.** The registry has one pickup and one destination for each box. Needed:
   `legs` (an ordered list of `(pickup, destination)`), a state for each leg, and the rule "leg 2
   is AVAILABLE only after leg 1 is DELIVERED and the pallet is verified at the station".
2. **A transfer station place.** A floor place with a free zone around it (the pallet and the two
   approach lanes), defined in the mission YAML (`make_big_world.py` writes the big-hall places;
   the station must be added there or in an `extends:` file, and the world must keep it free of
   stock: `STOCK_SEED`/`STOCK_FILL` in the script). It is **not** known yet whether a *destination*
   on the floor (`surface_height` 0 or absent) works for the placement skill; today the
   destinations are shelves at 0.25 m. Check this first (see step 1 of section 5).
3. **Leg-aware allocation.** The allocator has to choose the robot for each leg separately: leg 1
   by lift height (and by time), leg 2 by speed. It must keep the pipeline: not send
   `forklift_2` to the station before the pallet is there, and decide if the handover is worth it
   (a short way: do it with one robot; a long way: two legs). Cost of a handover = both
   handling times + the wait of the second robot.
4. **Identity check at the second pickup.** The QR label of a pallet contains its destination.
   The check at the pickup compares it with the task (`qr_destination_id`). With two legs, the
   label must say the *final* destination, and the check at leg 2 must accept the pallet at the
   station (`IDENTITY_MISMATCH` must not appear); the check of leg 1 must not reject the pallet
   because the destination is not the station.
5. **Zone traffic at the station.** Only one robot works at the station at one time. The
   coordinator must reserve the station zone for the placement of `forklift_1`, release it,
   reserve it for the pickup of `forklift_2`. A pallet that waits on the floor is an obstacle for
   the other robot and for the planners (the costmaps see it).
6. **Mission accounting.** `MISSION_COMPLETE` and the regression rules (`regress.py`:
   delivered, within 10 cm / 5 deg of the final target, no contact) must count one box as
   delivered when leg 2 ends, and report the time of each leg.
7. **Fleet estimates.** `speed` and `handling_time` in `fleet.yaml` are estimates of 2026-11-26
   (0.5 / 0.6 m/s). Nav2 now runs at 1.0 / 1.3 m/s (80 % while loaded). The handover decision
   uses them, so they must be measured again first.

## 4. Mission definition (proposal)

A new file `warehouse_mission_big_handover.yaml` (it `extends: warehouse_mission_big.yaml`, same
style as `warehouse_mission_big_out.yaml`):

```yaml
extends: warehouse_mission_big.yaml
places:
  TRANSFER_1: {x: <free aisle>, y: <free aisle>, yaw: <face>, surface_height: 0.0, face_offset: 0.5}
boxes:
  - {id: BOX_X, pickup: PICK_A1_HIGH, via: TRANSFER_1, destination: OUT_1}
  - {id: BOX_Y, pickup: PICK_A2_HIGH, via: TRANSFER_1, destination: OUT_2}
  - {id: BOX_Z, pickup: PICK_A3_HIGH, via: TRANSFER_1, destination: OUT_3}
```

* Three neighbouring bays of one row (`A1`, `A2`, `A3`: x = -11, -8, -5 m at y = 6.6 m, 3 m apart)
  hold the pallets on the upper deck. The simulation puts a pallet on a deck at the start
  (`box_pickup_surface_height`).
* `via` is new (one station for the three boxes: the pallets wait one after the other, or the
  station has three slots `TRANSFER_1..3` if the fast robot is slow to arrive: decide by the
  first measurement).
* The station position is **not chosen yet**. Choose it on the map in the aisle that both robots
  can use, away from the rack faces, and not on the route of `forklift_2` to the ramps. Check
  the free space with the real footprints (`footprints.yaml`) and that the stock of the world
  does not occupy it.
* A baseline mission `..._handover_solo` with the same three pallets and no `via`: the high-lift
  robot does the whole trip alone. It is the comparison (section 6).

## 5. Build order (with a check after each step)

1. **Floor placement and pickup at a free place.** Make `forklift_1` place a pallet on a floor
   `TRANSFER_1` and `forklift_2` pick it up there, with two single-leg tasks started by hand
   (`RunMission` goals or two small missions). Check: placement error against ground truth,
   no `IDENTITY_MISMATCH`. This tells if the placement skill needs a floor mode.
2. **Registry with legs** (unit tests first: `test_registry.py` style; leg 2 not available before
   leg 1 is delivered; a failed leg 1 does not release leg 2; retries of each leg).
3. **Mission configuration** (`via`, validation: the station exists, the lift height of each leg
   fits a robot, `test_mission_config.py`).
4. **Allocator for legs** (unit tests: leg 1 only to the high-lift robot, leg 2 to the faster robot
   if idle, the pipeline order, the handover-or-solo decision with the cost model).
5. **Station zone and conflicts** (a fake-robot test of the coordinator: two robots, one zone).
6. **QR identity rule** (unit tests of the check with the final destination).
7. **Gazebo, no people**, `regress.py --mission big_handover --world big --runs 4 --people 0`.
8. **Gazebo with 3 people** (`--people 3`), then the baseline mission for the comparison.
9. Update [multi_robot_coordination.md](multi_robot_coordination.md), [mission.md](mission.md),
   [testing.md](testing.md), [PROJECT_PLAN.md](PROJECT_PLAN.md) and the README table.

## 6. How to judge the result (acceptance)

* 3 of 3 pallets delivered within 10 cm and 5 deg of the final target in at least 8 of 10
  regression runs without people, and in at least 7 of 10 with 3 roaming people (the carry
  mission without people passes 6 of 6, with people 17 of 20; use the same style of numbers).
* No contact with a person or a robot; the pallet at the station is never pushed (check against
  ground truth: the pallet moves less than 3 cm while it waits).
* Time of the whole mission with handover **against** the solo baseline, same pallets, same
  runs; the report says which is faster and by how much, also if the answer is "the handover is
  not faster". At least 5 runs of each; give the median and the range, not one run.
* The decision rule of the allocator is tested with a short way (it should not use the handover)
  and a long way (it should).

## 7. Risks

* **The placement skill on the floor.** Its checks assume a deck face (LiDAR range to the platform
  face, depth correction). A floor station has no face. The depth correction must be off or
  replaced by a check against the map.
* **Fork height of `forklift_1` while it drives to the station** with a pallet taken from 1.30 m
  (it lowers the forks to the transport height after leaving the rack, as for any pickup from a
  deck; the 80 % speed limit for a loaded robot applies).
* **Waiting pallets and the planners.** A pallet on the floor appears in the costmaps. The route of
  `forklift_2` must not be blocked by the pallet of the next leg.
* **People.** The human guard stops a robot near a person (radius 2.5 m). A person standing near
  the station stops both robots: the pipeline waits; give the mission a timeout and test it.
* **The pickup staging fragility.** The joint-carry runs showed that the leader sometimes stops
  at a wrong staging pose and cannot see the QR code; a retry looks again from the same place
  (open problem, see [PROJECT_PLAN.md](PROJECT_PLAN.md)). The second leg has the same pickup
  step on the floor, so it can fail in the same way.
* **Lateral AMCL bias at the ramps (+5 to +6 cm).** It affects the final placement at `OUT_*`
  (the same as in `big_out`).

## 8. Out of scope here

A third robot, a station with a conveyor, a pallet that is rotated, handover in the other direction
(floor to rack), and the second robot that comes from the other side of the pallet (a QR code on
both faces: later).
