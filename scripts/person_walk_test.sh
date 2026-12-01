#!/bin/bash
# Test of the person layer in Gazebo: a person (a cylinder with collision, 0.44 m x 1.7 m) is
# spawned in the hall, walks along +x at 0.5 m/s for 14 s, stands, and is removed 25 s later.
# The coordinator must stop the robots near the person and let them continue when it is away.
#   source scripts/env.sh; bash scripts/person_walk_test.sh [log file]
# Then: grep -E "stops for a person|continues: the person" <log file>
# (Gazebo actors have no collision, the LiDAR does not see them: this model does.)
LOG=${1:-/tmp/person_walk_run.log}
cd "$(dirname "$0")/.."
bash scripts/stop_sim.sh >/dev/null 2>&1
sleep 3
ros2 launch forklift_bringup multi_sim.launch.py start_mission:=true gui:=false > "$LOG" 2>&1 &
LAUNCH=$!
SDF='<sdf version="1.9"><model name="person_walk"><link name="l"><gravity>false</gravity><inertial><mass>70</mass><inertia><ixx>10</ixx><iyy>10</iyy><izz>2</izz></inertia></inertial><collision name="c"><geometry><cylinder><radius>0.22</radius><length>1.7</length></cylinder></geometry></collision><visual name="v"><geometry><cylinder><radius>0.22</radius><length>1.7</length></cylinder></geometry></visual></link><plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/></model></sdf>'
sleep 30
gz service -s /world/warehouse/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req "sdf: '$SDF' pose: {position: {x: -7.0, y: -3.0, z: 0.85}}"
sleep 2
gz topic -t /model/person_walk/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.5}'
sleep 14
gz topic -t /model/person_walk/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.0}'
sleep 25
gz service -s /world/warehouse/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 5000 --req 'name: "person_walk" type: MODEL'
sleep 45
kill $LAUNCH
