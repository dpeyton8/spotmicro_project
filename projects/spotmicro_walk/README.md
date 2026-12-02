# Stable full-robot Cometyang walk experiment

This project runs the original Mike/Cometyang eight-phase crawl controller on a
project-local MuJoCo model. It is separate from `one_leg_testbench` because this
experiment needs the complete four-leg support schedule and free-body dynamics.

## What was corrected

The upstream MJCF was useful visually, but it was not a calibrated dynamics
model: every joint allowed +/-1000 N m, the position actuators used `kp=1000`,
the link inertias were placeholders, and its lower-leg endpoint was 110 mm even
though the controller uses 130 mm. Those values can make the robot appear
weightless, clip the floor, or receive unrealistically large impulses.

`prepare_model.py` reproducibly derives `spot_micro_walk.xml` from the upstream
model and applies:

- controller geometry: hip 55 mm, upper leg 107.5 mm, lower leg 130 mm;
- capsule link collisions and spherical toe contacts instead of box corners;
- the masses/inertias used by the repository's physical one-leg rigs;
- measured mass targets: approximately 1 lb per leg and 6 lb complete;
- a centered 0.88 kg trunk/electronics/battery mass, producing a 2.72 kg
  (approximately 6.0 lb) complete simulated robot;
- 3 N m shoulder and 4 N m hip/knee force limits;
- compliant position servos (`kp=35/55`, `kv=2.5/4.0`);
- explicit floor/toe friction and a 1 ms implicit MuJoCo solver step.

The simulator computes its initial trunk height from the toe geometry, so a
stale hard-coded body height cannot put the feet through the floor.

The robot uses PDI-HV5523MG servos, printed-plastic feet, and a centered battery.
The masses are approximate measurements; individual component masses and the
assembled center of mass have not yet been measured precisely.

## Regenerate and statically validate the model

```bash
cd ~/Documents/spotmicro_project
source mike_mujoco_ws/.venv/bin/activate

python3 projects/spotmicro_walk/prepare_model.py \
  mike_mujoco_ws/src/spotMicro/spot_micro_mujoco_sim/models/spot_micro_sim.xml \
  projects/spotmicro_walk/spot_micro_walk.xml

python3 projects/spotmicro_walk/validate_model.py \
  projects/spotmicro_walk/spot_micro_walk.xml --seconds 20
```

Expected result: `PASS`. The current result is 0.29 degrees maximum tilt,
2.5 mm horizontal drift, 0.76 degrees maximum joint error, and no non-toe floor
contacts over 20 seconds.

## Run it in three terminals

Do not start a second copy of Terminal 1 or Terminal 2. Duplicate nodes with the
same ROS names mix transforms and commands and make RViz/MuJoCo appear out of
sync.

### Terminal 1 - synchronized MuJoCo and RViz

```bash
cd ~/Documents/spotmicro_project
unset ROS_DOMAIN_ID
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/spotmicro_ros_logs
source /opt/ros/humble/setup.bash
source mike_mujoco_ws/.venv/bin/activate
source mike_mujoco_ws/install/setup.bash

python3 projects/spotmicro_walk/launch_visualization.py
```

### Terminal 2 - original Mike/Cometyang controller

```bash
cd ~/Documents/spotmicro_project
unset ROS_DOMAIN_ID
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/spotmicro_ros_logs
source /opt/ros/humble/setup.bash
source mike_mujoco_ws/install/setup.bash

ros2 run spot_micro_motion_cmd spot_micro_motion_cmd_node --ros-args \
  --params-file projects/spotmicro_walk/walk_params.yaml \
  -p run_standalone:=true \
  -p run_lcd:=false \
  -p publish_tf:=false
```

### Terminal 3 - stand, walk, and set the verified speed

```bash
cd ~/Documents/spotmicro_project
unset ROS_DOMAIN_ID
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source mike_mujoco_ws/install/setup.bash

# Stand is consumed by both MuJoCo (startup synchronization) and the controller.
# Waiting for two matches prevents a startup race where only MuJoCo receives it.
ros2 topic pub --once --wait-matching-subscriptions 2 \
  /stand_cmd std_msgs/msg/Bool "{data: true}"
sleep 7
ros2 topic pub --once /walk_cmd std_msgs/msg/Bool "{data: true}"
sleep 1
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.03, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

To stop walking and return to stand:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
ros2 topic pub --once /stand_cmd std_msgs/msg/Bool "{data: true}"
```

## Verified range and known limit

The mass-corrected isolated end-to-end validator passed for 20 seconds at a
requested `linear.x=0.03`: 46.2 cm forward travel, 7.94 degrees maximum trunk
tilt, 54.5 mm minimum distance between toes, and no instability.

At 0.04 and 0.05, the trunk stayed upright but foot paths crossed. Those speeds
are therefore not considered safe with the current unmodified Cometyang gait.
Use 0.03 or less until stride timing/body shifts are re-tuned and revalidated.

For an automated isolated test, start the simulator and controller on the same
unused `ROS_DOMAIN_ID`, then run:

```bash
python3 projects/spotmicro_walk/validate_walk.py \
  --model "$PWD/projects/spotmicro_walk/spot_micro_walk.xml" \
  --speed 0.03 --duration 20
```
