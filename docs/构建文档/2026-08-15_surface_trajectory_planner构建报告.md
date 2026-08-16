# 2026-08-15 surface_trajectory_planner 构建报告

## 1. 构建目标

在已验收的双 patch NURBS 曲面基础上，新建与 ROS/PX4 解耦的轨迹规划子工程，实现统一曲面坐标、参数化覆盖轨迹、时间离散和机体外参转换。

## 2. 新增内容

```text
surface_trajectory_planner/
|-- CMakeLists.txt
|-- include/trajectory_planner.hpp
|-- src/main.cpp
|-- src/trajectory_planner.cpp
|-- config/blade_root_baseline.cfg
`-- tests/validate_trajectory.py
```

新增构建入口：

```text
scripts/build_surface_trajectory_planner.bash
```

新增独立 ROS 桥接包：

```text
adhesion_robot_ws/src/surface_trajectory_bridge/
```

该包读取 `trajectory_body.csv`，发布完整 `nav_msgs/Path`、逐点
`geometry_msgs/PoseStamped` 和 `std_msgs/UInt32` 索引，不直接控制底盘。

## 3. 依赖

- CMake 3.10 及以上；
- C++17；
- Eigen3。

不依赖 PCL、VTK、ROS、PX4 或 Gazebo，因此不会与 ROS Noetic 的 PCL 1.10 和拟合器隔离使用的 PCL 1.14 发生 ABI 混用。

## 4. 接口决策

- 输入使用两个 `uv_grid.csv`；
- `u/v` 保留为 patch 内部坐标；
- 物理规划坐标使用由三维几何计算的 `(s,theta)`；
- PCA 主轴定义为 `z_surface`；
- 机体外参采用 `surface_contact <- base_link`；
- 输出分为曲面、世界和机体三个 CSV，便于后续模块解耦。

## 5. 构建结果

已执行：

```bash
cmake -S surface_trajectory_planner \
  -B surface_trajectory_planner/build \
  -DCMAKE_BUILD_TYPE=Release
cmake --build surface_trajectory_planner/build -j2
```

构建成功，生成：

```text
surface_trajectory_planner/build/surface_trajectory_generate
```

CTest 的 `--help` 冒烟测试可用。详细数值结果见 `docs/实验报告/2026-08-15_Phase5曲面轨迹生成验证报告.md`。

ROS 桥接包已执行：

```bash
catkin_make --pkg surface_trajectory_bridge -j2
```

catkin 构建成功。
