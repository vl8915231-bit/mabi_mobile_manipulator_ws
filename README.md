# MABI Mobile Manipulator OCS2 Overlay

This workspace contains the cleaned MABI mobile-manipulator example only.

It keeps the original OCS2 package names so the existing C++ code and launch files work unchanged:

- `ocs2_robotic_assets`: MABI URDF resources only.
- `ocs2_mobile_manipulator`: MABI wheel-based mobile-manipulator MPC model/config.
- `ocs2_mobile_manipulator_ros`: ROS 2 nodes, RViz config, waypoint publisher and MABI launch files.

The low-level OCS2 core packages are still taken from the base workspace at `/home/fang/ocs2_ws/install`.

## Build

```bash
cd /home/fang/桌面/mabi_mobile_manipulator_ws
./scripts/build.sh
```

If the base OCS2 workspace is not `/home/fang/ocs2_ws`, run:

```bash
BASE_OCS2_WS=/path/to/ocs2_ws ./scripts/build.sh
```

## Run Waypoint Demo

```bash
cd /home/fang/桌面/mabi_mobile_manipulator_ws
./scripts/run_waypoints.sh
```

Useful runtime options:

```bash
./scripts/run_waypoints.sh show_expanded_waypoints:=true
./scripts/run_waypoints.sh max_segment_length:=2.0 waypoint_timeout:=15.0
./scripts/run_waypoints.sh rviz:=false
```

Waypoint configuration:

```text
src/ocs2_mobile_manipulator_ros/config/mabi_ee_waypoints.yaml
```

Add more target points by appending more groups of four values:

```yaml
waypoints_xyz_yaw:
  - x
  - y
  - z
  - yaw
```

## Run Plain MABI Demo

```bash
cd /home/fang/桌面/mabi_mobile_manipulator_ws
./scripts/run_plain.sh
```

## What This Is

This is an OCS2 dummy-MRT + RViz simulation. It is not a Gazebo physics simulation and does not include `ros2_control`, wheel controllers or arm trajectory controllers.

To connect it to Gazebo or a real robot, add a bridge node that converts the OCS2 optimized input/state stream into the robot's actual control interfaces, such as `/cmd_vel`, `JointTrajectory`, or `ros2_control` commands.
