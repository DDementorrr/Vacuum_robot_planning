# Vacuum Robot Planning

Jetson Xavier NX ROS Noetic project migration for MID360 mapping, MAVROS/PX4 integration, and future PX4 SITL plus Gazebo simulation work.

## System Architecture

```text
MID360
  |
Livox Driver2
  |
Point-LIO
  |
odom_to_mavros
  |
MAVROS
  |
PX4
  |
Offboard Control
```

## Repository Layout

```text
Vacuum_robot_planning/
├── adhesion_robot_ws/
├── docker/
├── docs/
├── px4/
├── simulation/
└── slam_ws/
```

The migrated ROS packages are:

- `slam_ws/src/Point-LIO`
- `slam_ws/src/livox_ros_driver2-master`
- `adhesion_robot_ws/src/adhesion_robot_rc_control`

Generated catkin outputs such as `build/`, `devel/`, `install/`, and `log/` are intentionally ignored.

## Docker Build

For Jetson Xavier NX ARM64:

```bash
docker build -f docker/Dockerfile.nx -t vacuum-robot-planning:nx .
```

For WSL or x86 development:

```bash
docker build -f docker/Dockerfile.dev -t vacuum-robot-planning:dev .
```

## Docker Compose

Allow local X11 clients before launching RViz or Gazebo:

```bash
xhost +local:docker
docker compose up -d dev
docker compose exec dev bash
```

For ARM64 NX builds through compose:

```bash
docker compose --profile nx up -d nx
docker compose exec nx bash
```

## Build Workspaces

Inside the container:

```bash
/root/docker/scripts/build_slam_ws.sh
/root/docker/scripts/build_adhesion_ws.sh
```

When running from the repository root on the host, the same scripts are in `docker/scripts/`.

## Start ROS Nodes

```bash
docker/scripts/start_mapping.sh
docker/scripts/start_mavros.sh
docker/scripts/start_offboard.sh velocity_run.py
```

Available Python scripts are listed in `docs/python_scripts.txt`.

## Simulation Preparation

The `simulation/` directory is reserved for future PX4 SITL and Gazebo assets:

- `simulation/gazebo_worlds`
- `simulation/blade_models`
- `simulation/robot_description`
- `simulation/meshes`
- `simulation/urdf`

Future modules to add:

- PX4-Autopilot
- Gazebo Blade World
- Robot URDF
- Surface Planner
- Trajectory Tracker

