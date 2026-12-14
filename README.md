# Drone Simulation

Simulation of an X500 quadcopter with a depth camera, using **ROS 2 Jazzy**, **Gazebo** and **PX4 SITL**. The drone takes off and flies to goal points in offboard mode while OctoMap builds a 3D map of the environment from the camera's point cloud.

| Component | Status |
|---|---|
| Gazebo simulation (empty world and world with walls) | Available |
| Offboard control to a goal point | Available |
| TF from the PX4 pose and OctoMap mapping | Available |
| Path planning (A* on a 3D grid) | In development |

> The drone flies in a straight line to the goal: **it does not avoid obstacles yet**.

## Architecture

```
 Gazebo ───── sensors / motors ───── PX4 SITL
   │                                    │
   │ /depth_camera/points, /clock       │ uXRCE-DDS (UDP 8888)
   ▼                                    ▼
 ros_gz_bridge                    MicroXRCEAgent
   │                                    │ /fmu/out/*          ▲ /fmu/in/*
   ▼                                    ▼                     │
 octomap_server ◄── TF map→base_link ── px4_tf_broadcaster    goto_position ◄── /goal_point
```

TF tree: `map` → `base_link` (dynamic, from PX4) → `camera_link` (static).

## Packages

| Package (`src/`) | Contents |
|---|---|
| `drone_description` | Models (`x500_base`, `x500`, `OakD-Lite`, `x500_depth`), worlds and launch files |
| `drone_interface` | `px4_tf_broadcaster` node: converts the PX4 pose (NED/FRD) to ROS conventions (ENU/FLU) and publishes the TF |
| `drone_control` | `goto_position` node: enables offboard mode, arms the drone and flies it to the goal |
| `drone_planning` | `GridMap`, the basis for the A* planner. Incomplete: not compiled yet and provides no nodes |
| `px4_msgs` | PX4 messages, included as a submodule of [PX4/px4_msgs](https://github.com/PX4/px4_msgs) |

## Requirements

- Ubuntu 24.04 and [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html)
- [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot), in a version compatible with `px4_msgs`
- [Micro XRCE-DDS Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent) (v2.4.3)
- [QGroundControl](https://qgroundcontrol.com/) (optional, see [Arming](#arming-without-qgroundcontrol))

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-octomap-server ros-jazzy-eigen3-cmake-module
```

The commands below assume PX4 is located at `~/PX4-Autopilot`. To build it:

```bash
cd ~/PX4-Autopilot
make px4_sitl_default
```

## Build

Clone the repository with its submodule:

```bash
git clone --recursive https://github.com/AlessandroJair/drone_simulation.git
cd drone_simulation
```

If you already cloned it without `--recursive`, run `git submodule update --init`.

Then, from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

The first build of `px4_msgs` can take several minutes.

> Do not use `-DBUILD_TESTING=OFF`: `drone_interface` and `drone_description` define their install rules inside `if(BUILD_TESTING)`, so the node, models, worlds and launch files would not be installed.

## Usage

Use one terminal per step, in this order. In the ROS 2 terminals (1, 4 and 5), first run `source install/setup.bash` from the workspace root.

**1. Simulation, bridge, TF and OctoMap**

```bash
ros2 launch drone_description walls_world.launch.py   # or empty_world.launch.py
```

**2. DDS agent**

```bash
MicroXRCEAgent udp4 -p 8888
```

**3. PX4 SITL**, attached to the drone already present in the world

```bash
source /opt/ros/jazzy/setup.bash   # so that PX4 can find `gz`
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4002 PX4_GZ_MODEL_NAME=x500_depth_0 ./build/px4_sitl_default/bin/px4
```

### Arming without QGroundControl

PX4 refuses to arm if no ground station is connected (`Preflight Fail: No connection to the GCS`). Open QGroundControl or, **in simulation only**, run this in the PX4 `pxh>` console:

```
param set NAV_DLL_ACT 0
```

**4. Control**, once PX4 prints `Ready for takeoff!`

```bash
ros2 run drone_control goto_position
```

The drone arms and climbs to 2.5 m. The node sends the arm command only once, about 1 s after starting; if PX4 rejects it, fix the cause and restart the node.

**5. Send a goal**

```bash
ros2 topic pub --once /goal_point geometry_msgs/msg/Point "{x: 3.0, y: 0.0, z: 3.0}"
```

### `/goal_point` coordinates

Values are in meters relative to the PX4 local origin, with **x = north, y = east, z = height** (positive up). Gazebo and the `map` frame use x = east, y = north, so **x and y are swapped**:

| `/goal_point` | Position in Gazebo / `map` |
|---|---|
| `{x: 3, y: 0, z: 3}` | `(0, 3, 3)` |
| `{x: 0, y: 3, z: 3}` | `(3, 0, 3)` |

`walls_world` has 15 m high walls near the origin: one at `y = 5` and another at `x = 5` (Gazebo coordinates). For example, `{x: 5, y: 0, z: 3}` flies the drone into the first one.

### Viewing the map

```bash
rviz2 --ros-args -p use_sim_time:=true
```

Set `map` as the *Fixed Frame* and add `TF`, `/occupied_cells_vis_array` (MarkerArray) and `/depth_camera/points` (PointCloud2).

## Main topics

| Topic | Type | Purpose |
|---|---|---|
| `/goal_point` | `geometry_msgs/Point` | Goal for `goto_position` |
| `/fmu/in/offboard_control_mode` | `px4_msgs/OffboardControlMode` | Offboard signal, at 10 Hz |
| `/fmu/in/trajectory_setpoint` | `px4_msgs/TrajectorySetpoint` | Position setpoint (NED), at 10 Hz |
| `/fmu/in/vehicle_command_v1` | `px4_msgs/VehicleCommand` | Offboard mode and arming |
| `/fmu/out/vehicle_local_position_v1` | `px4_msgs/VehicleLocalPosition` | Estimated position (NED) |
| `/fmu/out/vehicle_attitude` | `px4_msgs/VehicleAttitude` | Estimated attitude |
| `/depth_camera/points` | `sensor_msgs/PointCloud2` | OctoMap input |

OctoMap uses a 0.15 m resolution and an 8 m maximum range, both configurable in `src/drone_description/launch/`.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `Arming denied` | No ground station connected; see [Arming](#arming-without-qgroundcontrol) |
| `/fmu/*` topics do not appear | The agent is not running, or `ROS_DOMAIN_ID` differs between terminals |
| `/fmu/*` topics appear but no data arrives | Mismatched PX4 and `px4_msgs` versions. The `_v1` suffix depends on the message version: compare it with `ros2 topic list` |
| PX4 cannot find the model | Gazebo must be running before PX4 starts |
| OctoMap does not produce a map | The `map` → `base_link` TF is missing; it is only published while PX4 and the agent are running |

## Next steps

- Complete `GridMap::lineFree` and the A* search in `drone_planning`
- Connect the planner to OctoMap and `goto_position` to avoid obstacles

## Licenses

`drone_description` is licensed under Apache-2.0; the models from [PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models) and `px4_msgs` keep their own licenses, included in their folders. The remaining packages do not have a license yet.
