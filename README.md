# 真空吸附机器人规划工程

本工程用于风机叶片表面点云采集、曲面拟合、曲面覆盖轨迹规划、定位与吸附机器人控制。
当前开发环境为 Ubuntu 20.04、ROS Noetic 和 Gazebo Classic；仿真与 Jetson Xavier NX
实机共享点云采集和离线规划接口。

## 当前阶段

| 阶段 | 目标 | 当前实现 |
| --- | --- | --- |
| Phase 1 | MID360 与叶片仿真 | Gazebo Classic、MID360 消息适配、叶片世界 |
| Phase 2 | 点云采集 | 静态模型三维 Pose 扫描、真值 TF 原始 PCD 保存 |
| Phase 3 | 点云预处理与曲面拟合 | adapter 的自动冗余剔除、ROI、滤波、PCA、MLS、GP3、NURBS |
| Phase 4 | 闭合侧面与 UV 规范化 | 两个重叠开放 patch、UV 正反向映射 |
| Phase 5 | 曲面坐标与覆盖轨迹 | `(s,theta)` 蛇形覆盖、接缝混合、机体外参和定周期离散 |
| Phase 6 | LIO 曲面定位 | 待实现 `surface <- map <- base_link`、漂移监测和重定位 |
| Phase 7 | 底盘控制接口 | PX4/ROS 或独立差速控制链按实机接口恢复 |
| Phase 8-10 | NMPC、LESO、吸附协同与系统验证 | 按科研总纲分阶段实现 |

默认采集链路不启动 PX4。PX4/MAVROS Rover 属于 Phase 7 的封存链路，恢复前必须完成
执行器和接触动力学回归。

## 目录

```text
Vacuum_robot_planning/
|-- adhesion_robot_ws/        # 实机控制与机器人应用
|-- slam_ws/                  # Point-LIO、Livox 驱动、实机采集器
|-- simulation_ws/            # MID360、Rover、Gazebo 仿真集成
|-- surface_fitting/          # 上游 NURBS/UV Git 子模块
|-- surface_fitting_adapter/  # 项目适配与功能补充层
|-- surface_trajectory_planner/ # 纯 C++ 曲面坐标与覆盖轨迹规划
|-- data/                     # 本地采集和拟合输出，默认不提交大文件
|-- scripts/                  # 构建、环境和可视化工具
`-- docs/                     # 中文构建、说明与实验文档
```

详细索引见 [docs/README.md](docs/README.md)，工程约束见 [AGENTS.md](AGENTS.md)。

## 构建与启动

所有命令均在工程根目录执行。

| 场景 | 命令 | 主要参数 |
| --- | --- | --- |
| 构建采集环境 | `./scripts/build_collection_env.bash` | `BUILD_JOBS=2` |
| 加载采集环境 | `source scripts/setup_collection_env.bash` | 无 |
| 启动叶根采集 | `roslaunch vacuum_robot_simulation phase2_blade_root_surface_collection.launch` | `gui:=true rviz:=true collect:=true pcd_path:=绝对路径` |
| 三维包络扫描 | `rosrun vacuum_robot_simulation rover_pose_scan.py` | `_speed:=0.15 _dwell:=0.5 _publish_rate:=50`，范围参数 `_x_min/_x_max/_y_front/_y_back/_z_low/_z_high` |
| WASD 运动 | `rosrun vacuum_robot_simulation rover_direct_wasd.py` | `_command_topic:=/simulation/rover/cmd_vel` |
| 构建 PX4 仿真链 | `./scripts/build_simulation_env.bash` | `PX4_DIR`、`BUILD_JOBS` |
| 加载 PX4 仿真链 | `source scripts/setup_simulation_env.bash` | `PX4_DIR` |
| 构建拟合工具 | `./scripts/build_surface_fitting.bash` | `BUILD_JOBS`、`PCL_PREFIX` |
| 构建轨迹规划器 | `./scripts/build_surface_trajectory_planner.bash` | `BUILD_JOBS` |
| 生成叶根覆盖轨迹 | `surface_trajectory_planner/build/surface_trajectory_generate --config surface_trajectory_planner/config/blade_root_baseline.cfg` | `axial_spacing`、`ring_count`、`speed`、`sample_period` |
| 发布离散参考轨迹 | `roslaunch surface_trajectory_bridge publish_surface_trajectory.launch` | `trajectory_csv`、`publish_rate`、`time_scale`、`loop` |

### PCD 拟合

```bash
LD_LIBRARY_PATH="$HOME/.local/vacuum_robot/pcl-1.14/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
surface_fitting_adapter/build/blade_surface_fit \
  --input data/phase3/blade_root/blade_root_filtered.pcd \
  --input-type pcd \
  --output-dir data/phase3/blade_root/adapter_run \
  --fit-mode pca --ref-normal 0 0 1 \
  --voxel 0.03 --remove-plane true --plane-distance 0.03 \
  --plane-min-ratio 0.15 --plane-normal-cos 0.85 \
  --sor-mean-k 30 --sor-stddev 1.0 \
  --mls-radius 0.08 --gp3-radius 0.12
```

`--crop XMIN XMAX YMIN YMAX ZMIN ZMAX` 用于 PCD ROI；`--closed-side false` 保持单开放
patch。输出目录必须是新的目录，避免覆盖历史结果。

### 叶根 Mesh 双 Patch 验证

```bash
LD_LIBRARY_PATH="$HOME/.local/vacuum_robot/pcl-1.14/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
surface_fitting_adapter/build/blade_surface_fit \
  --input simulation_ws/src/vacuum_robot_simulation/models/wind_turbine_blade_root/meshes/WindTurbine_Blade_Root.STL \
  --input-type mesh --output-dir data/phase3/blade_root_mesh_fit/new_run \
  --closed-side true --mesh-scale 0.001 --mesh-samples 30000 \
  --endcap-normal-threshold 0.85 --patch-overlap-degrees 15 \
  --fit-mode corners --interior-smoothness 0.1 --interior-weight 1.0 \
  --uv-resolution 50 --mesh-resolution 80
```

Mesh 原始单位为毫米，必须保留 `--mesh-scale 0.001`。双 patch 输出的
`combined_surface.stl` 仅用于组合显示，不是拓扑焊接网格。

### 曲面覆盖轨迹

```bash
./scripts/build_surface_trajectory_planner.bash
surface_trajectory_planner/build/surface_trajectory_generate \
  --config surface_trajectory_planner/config/blade_root_baseline.cfg
python3 surface_trajectory_planner/tests/validate_trajectory.py \
  data/phase5/blade_root_baseline \
  --max-step 0.03 --expected-axial-spacing 1.5
```

规划器将 PCA 主轴定义为 `z_surface`，在物理 `(s,theta)` 中生成等轴向间距、多圈、
相邻环反向的蛇形轨迹。输出包括曲面接触点、世界坐标和应用
`surface_contact <- base_link` 外参后的机体轨迹。详细接口见 Phase 5 说明文档。

发布 ROS 参考轨迹前构建并加载应用工作空间：

```bash
cd adhesion_robot_ws
catkin_make --pkg surface_trajectory_bridge -j2
source devel/setup.bash
roslaunch surface_trajectory_bridge publish_surface_trajectory.launch
```

桥接器发布完整 `Path`、逐点 `PoseStamped` 和原始轨迹索引，不直接发送底盘控制命令。

### 可视化

```bash
python3 scripts/uv_grid_to_pcd.py \
  data/phase3/blade_root_mesh_fit/baseline_v2/patch_0/uv_grid.csv \
  /tmp/patch_0_uv_grid.pcd
rosrun pcl_ros pcd_to_pointcloud \
  _file_name:=/tmp/patch_0_uv_grid.pcd _frame_id:=odom \
  _interval:=0.2 _latch:=true cloud_pcd:=/uv_grid
rviz
```

将 `trajectory_world.csv` 作为脚本输入即可显示 Phase 5 轨迹点云。更推荐使用轨迹桥直接发布
`nav_msgs/Path` 和 RViz `LINE_STRIP` Marker：

```bash
cd adhesion_robot_ws
source devel/setup.bash
roslaunch surface_trajectory_bridge publish_surface_trajectory.launch \
  trajectory_csv:=$HOME/Projects/Vacuum_robot_planning/data/phase5/blade_root_baseline/trajectory_body.csv \
  frame_id:=odom loop:=false
rviz -d src/surface_trajectory_bridge/config/phase5_trajectory.rviz
```

RViz 中固定坐标系必须与 `frame_id` 完全一致；轨迹线话题为
`/surface_trajectory_publisher/marker`，完整路径话题为 `/surface_trajectory_publisher/path`。

在 RViz 中添加 `/uv_grid` 与目标 PCD 的 `PointCloud2`，固定坐标系使用对应数据的
frame。拟合 STL 可用 RViz `Mesh` 或 ParaView 打开，完整步骤见说明文档。
