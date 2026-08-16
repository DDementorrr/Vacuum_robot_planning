# PX4 Rover MID360 仿真指南

## 构建环境

在项目根目录执行：

```bash
./scripts/build_collection_env.bash
source scripts/setup_collection_env.bash
```

工作空间构建和加载顺序固定为
`ROS Noetic -> slam_ws -> simulation_ws`。
`setup_collection_env.bash` 使用扩展模式叠加两个 catkin 工作空间；加载完成后
`rospack find point_lio` 和 `rospack find vacuum_robot_simulation` 必须同时成功。

当前采集入口不需要 `PX4_DIR`。Phase 7 恢复 PX4 时，仓库默认位于
`$HOME/PX4/PX4-Autopilot`；使用其他位置时应在加载 `setup_simulation_env.bash` 前
设置 `PX4_DIR`。

## 传感器冒烟验证

启动无界面的 MID360 传感器验证：

```bash
roslaunch vacuum_robot_simulation mid360_sensor_smoke.launch gui:=false
```

在另一个已加载项目环境的终端中执行：

```bash
rosrun vacuum_robot_simulation validate_mid360_topics.py --timeout 30
```

验证程序要求以下三个话题都能收到点数一致的非空点云：

- `/sim/livox/lidar_raw`：`livox_laser_simulation/CustomMsg`
- `/livox/lidar`：`livox_ros_driver2/CustomMsg`
- `/livox/lidar/pointcloud`：供 RViz 直接显示的 `sensor_msgs/PointCloud2`

## PX4 系统仿真

PX4 系统仿真已封存到 Phase 7。当前 Phase 2 默认使用：

```bash
roslaunch vacuum_robot_simulation phase2_blade_root_surface_collection.launch \
  gui:=false rviz:=true collect:=true
```

完整操作见 [Phase 2 叶片点云采集使用说明](Phase2_叶片点云采集使用说明.md)。以下 PX4
命令仅用于恢复历史链路。

启动 PX4 Rover、Gazebo Classic、MAVROS 和 MID360：

```bash
source scripts/setup_simulation_env.bash
roslaunch vacuum_robot_simulation px4_rover_mid360.launch gui:=true
```

简易世界默认设置 `adhesion:=false`，避免 `600 N` 吸附力把小车压在地面上。只有叶片
世界会显式设置 `adhesion:=true`。需要单独测试地面吸附时才手动覆盖该参数。

同时启动 Point-LIO，但不启动实机 Livox 驱动：

```bash
roslaunch vacuum_robot_simulation px4_rover_mid360.launch \
  gui:=true pointlio:=true rviz:=true
```

预期接口：

| 话题 | 类型或用途 |
| --- | --- |
| `/sim/livox/lidar_raw` | 仿真器内部 Livox 消息 |
| `/livox/lidar` | Point-LIO 稳定激光雷达输入 |
| `/livox/lidar/pointcloud` | RViz 可直接显示的标准点云 |
| `/mavros/imu/data_raw` | Point-LIO 仿真 IMU 输入 |
| `/aft_mapped_to_init` | Point-LIO 里程计 |
| `/mavros/vision_pose/pose` | 注入 MAVROS 的视觉位姿 |

`rviz:=true` 使用仿真包内的 `config/mid360_sim.rviz`。其中原始 MID360 标准点云
默认启用，不依赖 Point-LIO 完成初始化；Point-LIO 注册点云仍作为第二个显示项保留。

本集成中的启动文件不会烧录固件，也不会向实机执行器发送命令。

## 外参配置

实机继续使用实测的雷达在飞控机体/IMU 坐标系中的位姿：

```text
base_link <- livox_frame
translation = [0.011, 0.02329, -0.04412] m
rotation = identity
```

仿真为了解决雷达位于车底以及近场下视覆盖不足的问题，使用独立安装位姿：

```text
base_link <- livox_frame
translation = [0.011, 0.02329, 0.4] m
rotation RPY = [0, 0.78539816339, 0] rad
```

MID360 的垂直扫描范围约为 `-7..52°`。水平安装主要以掠射角扫描车体附近的下方
表面，因此仿真中将雷达向 `base_link -Z` 方向下倾 `45°`。仿真使用
`mid360_sim.yaml`、`/mavros/imu/data_raw` 和 `acc_norm: 9.81`；实机继续使用
`mid360.yaml`、`/livox/imu` 和 `acc_norm: 1.0`。不得合并这两个配置。

## 叶片采集世界

叶片点云采集、吸附力和 PX4 WASD 操作见
[Phase 2 叶片采集仿真使用说明](Phase2_叶片采集仿真使用说明.md)。

## 迁移回实机

1. 停止 Gazebo/PX4 仿真启动进程。
2. 加载 ROS 和 `slam_ws/devel/setup.bash`，实机不需要加载 `simulation_ws`。
3. 执行 `roslaunch point_lio mapping_mid360.launch` 启动实机配置。
4. 确认真实驱动正在发布 `/livox/lidar` 和 `/livox/imu`。
5. 启用 MAVROS 视觉融合前，重新验证实测外参和坐标系方向。

Point-LIO 和下游规划模块在两种环境中看到相同的 `/livox/lidar` 数据类型。迁移时
改变的是数据生产端和参数配置，不改变消费端源码。

## 扫描模式限制

仓库内 CSV 是确定性的轻量集成扫描模式，覆盖 360 度方位角和类似 MID360 的
`-7..52` 度俯仰范围。它能够验证碰撞扫描、时间戳、坐标系、话题和 SLAM 集成，
但不是 Livox 精确的非重复花瓣扫描模式。网络条件允许后，可用完整上游文件替换
`models/Mid360/scan_mode/mid360-real-centr.csv`，无需修改代码或启动文件。
