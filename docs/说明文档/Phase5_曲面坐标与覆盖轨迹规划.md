# Phase 5 曲面坐标与覆盖轨迹规划

## 1. 模块定位

`surface_trajectory_planner` 是独立纯 C++ 子工程，负责将 `surface_fitting_adapter` 输出的双 patch UV 网格转换为统一曲面坐标，并生成可按固定周期发布的覆盖轨迹。该模块不依赖 ROS、PX4、Gazebo 或 PCL。

## 2. 坐标定义

曲面坐标系记为 `world <- surface`：

- `z_surface`：叶片 PCA 主轴；正式数据应读取或绑定对应拟合批次的主轴，而不是由未裁剪
  UV 全域重新估计；
- `x_surface`：由 patch 0 平均径向确定的参考方向；
- `y_surface = z_surface x x_surface`；
- 原点：默认使用两个 UV 网格的联合质心，也可通过配置覆盖。

对世界点 `p`：

```text
delta = p - origin
s = delta dot z_surface
radial = delta - s * z_surface
theta = atan2(radial dot y_surface, radial dot x_surface)
```

这里 `s` 是物理轴向坐标，`theta` 是物理环向角。NURBS `u/v` 仅作为 patch 内逆映射标识，不假设其与 `s/theta` 一致。

## 3. 双 patch 有效域

当前拟合器输出的 `uv_grid.csv` 来自未裁剪 NURBS 参数域，因此包含超过目标半周的外延曲面。规划器执行以下限制：

- patch 0 只保留以其径向中心为中心的有效半周；
- patch 1 只保留相反半周；
- 接缝附近保留 `seam_blend_degrees` 指定的混合带；
- 混合带内同时插值两个 patch 的位置和法向，避免直接切换产生跳变；
- 输出 `patch_id` 和 `blend_weight_patch_1`，为后续逆映射和控制诊断保留信息。

## 4. 轨迹形式

第一版覆盖轨迹在 `(s,theta)` 中生成：

1. 在 `[s_min,s_max]` 内按 `axial_spacing` 或 `ring_count` 生成多个轴向环；
2. 每个环完成一周 `2*pi` 扫描；
3. 相邻环采用相反环绕方向；
4. 每圈回到统一接缝后，沿轴向移动到下一环；
5. 整条几何路径按 `speed * sample_period` 重新等弧长离散。

因此“等轴向间距、多圈覆盖、蛇形扫描”可直接由少量参数表达。

## 5. 构建与运行

在工程根目录执行：

```bash
./scripts/build_surface_trajectory_planner.bash

surface_trajectory_planner/build/surface_trajectory_generate \
  --config surface_trajectory_planner/config/blade_root_baseline.cfg
```

默认样例读取：

```text
data/phase3/blade_root_mesh_fit/baseline_v2/patch_0/uv_grid.csv
data/phase3/blade_root_mesh_fit/baseline_v2/patch_1/uv_grid.csv
```

输出到：

```text
data/phase5/blade_root_baseline/
```

## 6. 参数

| 参数 | 含义 |
| --- | --- |
| `origin` | 曲面原点，`auto` 或 `x,y,z` |
| `axis` | `z_surface` 主轴，`auto` 或向量 |
| `radial_reference` | `x_surface` 径向参考，`auto` 或向量 |
| `reverse_axis` | 反转主轴方向 |
| `s_min/s_max` | 轴向规划范围，`auto` 使用有效样本 2%/98% 分位 |
| `axial_spacing` | 轴向环间距，单位 m |
| `ring_count` | 指定环数；大于 0 时覆盖 `axial_spacing` |
| `angular_samples` | 每圈映射前的几何采样数 |
| `seam_angle` | 每圈起止接缝角，单位 rad |
| `seam_blend_degrees` | 双 patch 接缝混合半宽，单位 deg |
| `speed` | 期望切向速度，单位 m/s |
| `sample_period` | 离散发布周期，单位 s |
| `interpolation_neighbors` | `(s,theta)` 反查使用的邻点数 |
| `body_translation` | `surface_contact <- base_link` 平移 |
| `body_rpy` | `surface_contact <- base_link` RPY，单位 rad |

## 7. 输出契约

### 7.1 `surface_frame.yaml`

记录曲面原点、三个坐标轴和机体外参。后续定位器与控制器必须读取同一坐标定义。

### 7.2 `trajectory_surface.csv`

包含 `s`、`theta`、`u/v`、patch、曲面系位置、速度和时间，用于规划分析和曲面坐标控制。

### 7.3 `trajectory_world.csv`

包含接触点世界坐标、轨迹切向、曲面法向和接触标架四元数。主要字段：

```text
index, ring_index, patch_id, blend_weight_patch_1,
s, theta, u, v,
x, y, z,
tx, ty, tz,
nx, ny, nz,
qx, qy, qz, qw,
speed, time_from_start
```

### 7.4 `trajectory_body.csv`

将 `surface_contact <- base_link` 外参应用到接触点姿态后，输出 `base_link` 参考轨迹。控制器不得把接触点与机器人本体原点视为同一点。

## 8. RViz 可视化

当前推荐使用轨迹桥发布 `nav_msgs/Path` 和 `visualization_msgs/Marker`，不要把轨迹 CSV
直接当成 UV 网格 CSV 处理。`trajectory_world.csv` 适合离线检查，`trajectory_body.csv`
适合显示应用外参后的机体轨迹。

先构建并加载桥接工作空间：

```bash
cd /home/ww/Projects/Vacuum_robot_planning/adhesion_robot_ws
source /opt/ros/noetic/setup.bash
catkin_make --pkg surface_trajectory_bridge -j2
source devel/setup.bash
```

启动发布器：

```bash
roslaunch surface_trajectory_bridge publish_surface_trajectory.launch \
  trajectory_csv:=$HOME/Projects/Vacuum_robot_planning/data/phase5/blade_root_baseline/trajectory_body.csv \
  frame_id:=odom publish_rate:=0.0 time_scale:=1.0 loop:=false
```

另开终端启动 RViz：

```bash
rviz -d /home/ww/Projects/Vacuum_robot_planning/adhesion_robot_ws/src/\
surface_trajectory_bridge/config/phase5_trajectory.rviz
```

上面的路径换行在 shell 中应写成一行，或使用反斜杠续行。也可以手动打开 RViz：

1. `Global Options -> Fixed Frame` 设置为与 launch 完全相同的 `frame_id`，例如 `odom`；
2. 添加 `Marker`，话题选择 `/surface_trajectory_publisher/marker`；
3. 如需姿态序列，再添加 `Path`，话题选择 `/surface_trajectory_publisher/path`；
4. 检查发布器终端的“已加载轨迹点数”日志；若点数为 0，先检查 CSV 字段和路径。

桥接器话题为：

| 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/surface_trajectory_publisher/marker` | `visualization_msgs/Marker` | `LINE_STRIP` 连续轨迹线，推荐显示 |
| `/surface_trajectory_publisher/path` | `nav_msgs/Path` | 完整离散位姿路径，latched |
| `/surface_trajectory_publisher/target` | `geometry_msgs/PoseStamped` | 按时间发布的当前目标 |
| `/surface_trajectory_publisher/target_index` | `std_msgs/UInt32` | 当前 CSV 索引 |

若只想看点而不启动 ROS 桥，可使用已有转换脚本：

```bash
python3 scripts/uv_grid_to_pcd.py \
  data/phase5/blade_root_baseline/trajectory_world.csv \
  /tmp/blade_root_trajectory.pcd
rosrun pcl_ros pcd_to_pointcloud _file_name:=/tmp/blade_root_trajectory.pcd \
  _frame_id:=odom _interval:=0.2 _latch:=true cloud_pcd:=/trajectory_points
```

该方式只能显示离散点，不能替代 `LINE_STRIP`；如果看不到点，通常是固定坐标系与
`_frame_id` 不一致，或没有等待 latched 话题连接。

## 9. ROS 离散参考发布

ROS 发布由 `adhesion_robot_ws/src/surface_trajectory_bridge` 完成，不进入纯 C++ 规划器。

```bash
cd adhesion_robot_ws
catkin_make --pkg surface_trajectory_bridge -j2
source devel/setup.bash
roslaunch surface_trajectory_bridge publish_surface_trajectory.launch \
  trajectory_csv:=$HOME/Projects/Vacuum_robot_planning/data/phase5/blade_root_baseline/trajectory_body.csv \
  frame_id:=world publish_rate:=0.0 time_scale:=1.0 loop:=false
```

话题采用节点私有命名：

| 话题 | 类型 | 含义 |
| --- | --- | --- |
| `~path` | `nav_msgs/Path` | 完整机体参考轨迹，latched |
| `~target` | `geometry_msgs/PoseStamped` | 当前离散目标位姿 |
| `~target_index` | `std_msgs/UInt32` | 当前点在原 CSV 中的索引 |

`publish_rate=0` 时按 CSV 的 `time_from_start` 发布；大于 0 时以固定频率覆盖文件时间。
`time_scale>1` 表示加速回放。桥接器只发布参考，不发送 `cmd_vel`、PX4 setpoint 或执行器
命令；后续控制器必须订阅目标并执行状态估计、安全约束和闭环控制。

## 10. 外参接口

当前外参记法固定为：

```text
surface_contact <- base_link
```

其含义是 `base_link` 在局部接触标架中的位姿。接触标架：

- `x` 沿轨迹前进切向；
- `z` 沿曲面外法向；
- `y = z x x`。

若实机吸附方向为 `base_link` 的 `-z`，通常应让 `base_link +z` 与曲面外法向一致。最终数值必须由实机标定确定，不能长期使用零外参。

## 11. 当前限制与后续接口

- 当前由离散 UV 网格进行局部插值，后续控制几何量应直接链接 NURBS 一、二阶导数接口。
- 当前时间参数为恒速等弧长离散，尚未加入曲率限速、加速度和角速度约束。
- ROS 桥接器继续只做参考回放；新 `surface_motion_control` 独立接入 LIO 与差速命令，详见 [Phase 7 曲面闭环](Phase7_曲面贴附仿真与闭环跟踪.md)，其精度须按实验报告验收。
- 当前只规划曲面接触轨迹，不包含碰撞检查、吸附安全区域和轮廓边界避让。

## 12. 验收要求

每次更换拟合结果或参数后至少检查：

```bash
python3 surface_trajectory_planner/tests/validate_trajectory.py \
  data/phase5/blade_root_baseline \
  --max-step 0.03 --expected-axial-spacing 1.5
```

并确认：有限值、环数、轴向间距、最大相邻步长、patch 切换、法向单位化和四元数单位化均正常。
