# piper_pick_place

Fixed-point pick-and-place demo for the Piper arm in Gazebo.

## Run

```bash
cd ~/piper_ros-humble
colcon build --packages-select piper_gazebo
source install/setup.bash
ros2 launch piper_gazebo pick_place.launch.py
```

The launch file starts the existing with-gripper Gazebo scene, waits for the
controllers to load, then runs `fixed_point_pick_place.py`.

## What It Does

The cube is spawned by the existing Gazebo launch at:

```text
x = 0.28, y = 0.0, z = 0.02
```

The script sends fixed joint trajectories to:

1. Open the gripper.
2. Move above the cube.
3. Move down to the pick pose.
4. Close the gripper.
5. Lift, rotate to the place side, and move down.
6. Open the gripper and return home.

Gazebo contact-only gripping can be unstable for small cubes, so the node also
has a Gazebo attach helper enabled by default. After the gripper closes, the
helper keeps `target_cube` near `piper::gripper_base`; when the object is placed,
it releases the helper and puts the cube on the table at `place_xyz`.

Useful parameters:

```bash
ros2 run piper_gazebo fixed_point_pick_place.py --ros-args \
  -p use_gazebo_attach_helper:=true \
  -p object_name:=target_cube \
  -p carrier_entity:=piper::gripper_base
```
