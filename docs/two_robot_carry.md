# Two-robot carry: one big load, two forklifts

Status 2026-12-05: step 1 (the open world) is built. Steps 2 to 5 are the plan; nothing of them
exists yet. The plan is the result of a talk with the user; the numbers marked (choice) are open to
change.

## What the user asked for

* A big load that **two forklifts carry at the same time**, side by side. About 2.5 times the size
  of the normal load (one pallet is 0.8 m wide); not heavy.
* **forklift_1 (differential, high lift) leads, forklift_2 (Mecanum) follows** and moves as the
  leader moves (the Mecanum drive can go in every direction); both go, lift and put down together.
* Do not change the existing world and map: a **second world** like the first, **without the
  columns** in the hall, with pickup and drop places that fit the big load.
* The two-robot carry is tested in that second world.

## Step 1: the open world (done)

`python3 src/forklift_simulation/scripts/make_open_world.py` makes, from the normal files:

| file | what is different from `warehouse.*` |
|---|---|
| `worlds/warehouse_open.sdf` | no `columns` model; platform SHELF_02 is 2.8 x 1.0 m (was 1.2 x 1.0); the yellow pickup marking PICK_02 is 2.8 x 1.2 m |
| `maps/warehouse_open.pgm/.yaml` | the two columns erased; the outline of SHELF_02 redrawn 2.8 m wide (937 pixels changed) |

The world keeps the name `warehouse`, so all topic and service names are the same. Start it with
`ros2 launch forklift_bringup multi_sim.launch.py world:=open` (`world:=default` is the old one).
`person_test.py --world open` runs the person test there. The launch argument `map` of
`robot.launch.py` carries the map to Nav2, to the fleet agents (person detection) and to the
coordinator (pull-over spots).

## Step 2: the big load (choice)

One rigid Gazebo model, 2.4 m wide (y) and 0.8 m deep (x): the two forklifts stand side by side,
their centres 1.2 m apart (the body is 0.98 m wide, 0.22 m between them). Each forklift lifts one
half like a normal pallet:

```
   y = -1.2        -0.6          0         +0.6        +1.2
     |  ---  ///  ---  ///  .  ///  ---  ///  ---  |      pallet: deck 2.4 x 0.8
         stringers at y = -0.95 -0.6 -0.25 | +0.25 +0.6 +0.95
         pockets (0.25 m clear) at y = -0.775 -0.425 | +0.425 +0.775  = two forks of forklift at y = -0.6 / +0.6
```

* Each half has its **own QR code** at its centre (y = -0.6 and +0.6): `BOX_M1:<destination>` and
  `BOX_M2:<destination>`. Each forklift runs the normal pickup and placement skill for "its" box
  with its camera. The two halves are two *boxes* of the mission that belong to one joint task.
* The mass is 75 kg (2.5 times 30 kg, 37.5 kg for each forklift, below the rated load of both).
* The pickup places are two poses 1.2 m apart (PICK_BIG_L, PICK_BIG_R) on the wide marking; the
  destinations two poses 1.2 m apart on the wide platform (SHELF_02).
* `load:` in the mission file is one global geometry today (`mission_config.py`,
  `generate_load_models.py`). The big load needs its own geometry, so the config gets a second
  `load` entry for the model of the big load (the QR of the halves still follows the normal grammar).

## Step 3: joint task in the coordinator (choice)

A *joint task* has two parts (M1, M2) and must be done by two robots **at the same time**:

1. The allocator gives M1 to forklift_1 and M2 to forklift_2 together, or to nobody (the leader is
   the differential robot).
2. **Barrier before the pickup:** both robots drive to their staging poses (they are 1.2 m apart,
   side by side; the zone and priority rules do not apply between the two parts: they are one zone).
   When both are ready, the coordinator releases the pickup for both. The same barrier is used
   before the lift is raised, and before the fork-in and the retract.
3. A part that fails stops the other one (the load must not be dropped or dragged).

## Step 4: the synchronous drive (choice)

After the pickup the leader (forklift_1) navigates with Nav2 to its destination pose. The follower
does not use its own Nav2: a controller in `fleet_agent` of forklift_2 holds the **pose relative to the
leader** (1.2 m to the side, the same yaw) with the holonomic base, from the leader's pose (AMCL, 5 Hz)
and its velocity (odometry). The load is one rigid body: an error of the relative pose bends it, so
the controller limits the speed of the leader when the error is large (the leader waits for the
follower). Collision protection stays: the LiDAR and the collision monitor of each robot.

## Step 5: the synchronous placement and the test

Both robots place at the same time on the wide platform, release together (barrier), retract
straight, and go home. Test: `person_test`-style runs in the open world and a mission with the big
load; success = the load on the platform within the tolerances of a normal placement, no contact,
no tilt over 8 degrees during the carry.

## Open questions

* How large an error of the relative pose does the pallet tolerate before it slides on the forks
  (it is measured in step 4; the friction of the forks is 0.8 in the load model).
* The two QR codes at 1.2 m: can the camera of each forklift see only its own code at the staging
  distance (0.8 m)? The second code is 1.2 m aside, outside the field of view (to be measured).
* Whether the high-lift and the low-lift robots lift to the same height (the Mecanum lift is 0.45 m,
  the big load goes to the floor shelf, 0.25 m, so both can).
