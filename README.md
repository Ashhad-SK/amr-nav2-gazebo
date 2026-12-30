# amr-nav2-gazebo

[![build](https://github.com/Ashhad-SK/amr-nav2-gazebo/actions/workflows/build.yml/badge.svg)](https://github.com/Ashhad-SK/amr-nav2-gazebo/actions/workflows/build.yml)

A differential-drive mobile robot in **Gazebo Harmonic** that builds a map of a warehouse with **SLAM Toolbox** and drives through waypoints with **Nav2**, using a **robot_localization EKF** to fuse wheel odometry and an IMU. ROS 2 Jazzy.

> **Status: work in progress.** The package, robot model, world and launch files are written and the CI job builds the package and validates the URDF/SDF/configs. The full simulation has **not yet been run end-to-end**; the demo section below stays empty until it has. See [Status and known gaps](#status-and-known-gaps).

<!-- DEMO: replace with a GIF/video once recorded -->
<!-- ![demo](docs/demo.gif) -->

## What is in here

| Part | File |
|---|---|
| Robot description (xacro/URDF): chassis, 2 drive wheels, 2 casters, 2D LiDAR, IMU, Gazebo plugins | `urdf/amr.urdf.xacro` |
| Warehouse world (12 m x 10 m, two shelf rows, two crates) | `worlds/warehouse.sdf` |
| ROS-Gazebo topic bridge (`/scan`, `/imu`, `/odom`, `/cmd_vel`, `/clock`, `/joint_states`) | `config/bridge.yaml` |
| Sensor fusion: wheel odometry + IMU yaw rate, publishes `odom -> base_footprint` | `config/ekf.yaml` |
| SLAM Toolbox (online async mapping), publishes `map -> odom` | `config/slam_toolbox.yaml` |
| Nav2 parameters (MPPI controller, Navfn planner, costmaps) | `config/nav2_params.yaml` |
| Waypoint runner using `nav2_simple_commander` | `scripts/waypoint_runner.py`, `config/waypoints.yaml` |

### TF tree

```
map -> odom -> base_footprint -> base_link -> { lidar_link, imu_link, wheels, casters }
 ^SLAM   ^EKF                      ^robot_state_publisher
```

## Run it

Requires Ubuntu 24.04 with ROS 2 Jazzy, or use Docker.

```bash
# dependencies
sudo apt install ros-jazzy-ros-gz ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-robot-localization ros-jazzy-nav2-simple-commander \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-xacro

# build
mkdir -p ~/ws && cd ~/ws && git clone https://github.com/Ashhad-SK/amr-nav2-gazebo.git
cd amr-nav2-gazebo && source /opt/ros/jazzy/setup.bash && colcon build
source install/setup.bash

# simulation + SLAM + Nav2 + RViz
ros2 launch amr_gazebo_nav bringup.launch.py

# drive around to build the map (new terminal)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# or send the saved waypoints (new terminal)
ros2 run amr_gazebo_nav waypoint_runner.py

# save the map
ros2 run nav2_map_server map_saver_cli -f ~/warehouse_map
```

Docker (software rendering, no GPU): `docker build -t amr-nav2 . && docker run -it --rm amr-nav2`, then launch with `headless:=true rviz:=false`.

Useful checks: `ros2 topic hz /scan`, `ros2 topic echo /odometry/filtered --once`, `ros2 run tf2_tools view_frames`.

## How it works

1. Gazebo simulates the robot. The `DiffDrive` plugin turns `/cmd_vel` into wheel motion and publishes wheel odometry; the sensors publish a 360-sample LiDAR scan at 10 Hz and an IMU at 100 Hz.
2. `ros_gz_bridge` moves those topics between Gazebo and ROS 2.
3. The EKF fuses wheel odometry velocity with IMU yaw rate and owns the `odom -> base_footprint` transform. The wheel-odom TF from Gazebo is deliberately not bridged, so there is a single publisher.
4. SLAM Toolbox consumes `/scan` and the EKF odometry and publishes the map and `map -> odom`.
5. Nav2 plans on the live SLAM map and publishes `cmd_vel`, which goes through the velocity smoother and collision monitor back into Gazebo.

## Status and known gaps

- Built and validated in CI: package build, `check_urdf`, `gz sdf -k` on the world, launch-file syntax, YAML parsing.
- **Not yet verified in a running simulation:** sensor frames and TF alignment, EKF tuning, Nav2 tuning (the Nav2 file is the upstream Jazzy default with odometry topics changed), and the waypoint run. Expect to tune parameters once it is running.
- No quantitative results yet. When the waypoint run has been repeated, the success rate and path statistics will be added here with the number of runs.
- Planned: AMCL localization mode on a saved map, and a comparison of EKF vs raw wheel odometry drift.

## Credits

`config/nav2_params.yaml` starts from the Nav2 Jazzy default (Apache-2.0, Open Navigation LLC) and `config/slam_toolbox.yaml` from the SLAM Toolbox Jazzy default (LGPL-2.1, Steve Macenski). Everything else is MIT, see `LICENSE`.
