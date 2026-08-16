# Phase 2 叶片全局点云采集

## 当前决策

Phase 2 的目标是尽快形成可供去噪、轴线提取和曲面拟合使用的完整 PCD。当前使用
Gazebo 直接运动链路，不经过 PX4、MAVROS 或 Point-LIO：

```text
/simulation/rover/cmd_vel
  -> direct_kinematic_drive_plugin
  -> /simulation/rover/odom + odom -> base_link TF

/livox/lidar/pointcloud + odom -> livox_frame TF
  -> mid360_cloud_collector
  -> data/phase2/blade_full.pcd
```

这里的 `odom` 是 Gazebo 真值坐标，适合验证扫描覆盖和后续几何算法，但不能代表
实机定位精度。Point-LIO/Fast-LIO2 定位误差和 PX4 闭环留到 Phase 6、Phase 7。

## 已验证状态

2026-07-21 当前默认采集底盘完成以下验收：

- MID360 三路输出均为非空且点数一致，最终验收示例帧为 `755` 点。
- 雷达仿真安装高度提升到 `base_link z=0.40 m`，高于底盘碰撞体顶面 `0.275 m`。
- 2 秒、`0.2 m/s` 直接控制产生 `0.4000 m` 水平位移，垂直变化小于 `0.0001 m`。
- `2*pi` 原地转向最大位置偏移 `0.000149 m`，姿态闭合误差 `0.014815 rad`；运动期间
  收到 `68` 帧、`137537` 个 MID360 点。
- Gazebo 仿真时钟在运动期间保持约 `500 Hz`，未出现 PX4 链路的锁步。
- 应用叶片 ROI 后，正常关闭时最终保存 `17461` 个有限体素点的短程验收样本；边界为
  `x=0.075..23.181 m`、`y=-1.586..4.350 m`、`z=4.385..6.499 m`。

短程样本仅证明采集链路可用，不是完整叶片地图。正式采集会覆盖同一路径文件。

## 构建与启动

在项目根目录执行：

```bash
./scripts/build_collection_env.bash
source scripts/setup_collection_env.bash
roslaunch vacuum_robot_simulation phase2_blade_root_surface_collection.launch \
  gui:=false rviz:=true collect:=true
```

默认设置：

| 项目 | 值 |
| --- | --- |
| 叶片世界 | `blade_root_collection.world` |
| 小车初始世界坐标 | `(1.0, 0.0, 6.5) m` |
| 小车初始朝向 | `base_link +X` 指向世界 `+Y` |
| 吸附力 | `base_link -Z` 方向 `600 N` |
| 直接控制话题 | `/simulation/rover/cmd_vel` |
| 实时点云 | `/livox/lidar/pointcloud` |
| 累积点云 | `/mid360_cloud_collector/cloud` |
| 默认 PCD | `data/phase2/blade_root_surface.pcd` |
| 保存体素 | `0.03 m` |

自定义输出位置或体素尺寸：

```bash
roslaunch vacuum_robot_simulation phase2_blade_root_surface_collection.launch \
  pcd_path:=/绝对路径/blade_root.pcd voxel_leaf_size:=0.02
```

## WASD 驱动

另开终端并执行：

```bash
cd /home/ww/Projects/Vacuum_robot_planning
source scripts/setup_collection_env.bash
rosrun vacuum_robot_simulation rover_direct_wasd.py \
  _command_topic:=/simulation/rover/cmd_vel
```

| 按键 | 动作 |
| --- | --- |
| `W` | 沿车头前进 |
| `S` | 沿车尾后退 |
| `A` | 原地左转 |
| `D` | 原地右转 |
| `Space` | 停止 |
| `Q` 或 `Esc` | 停止并退出 |

必须持续按住按键。超过 `0.5 s` 未收到按键后，脚本和 Gazebo 插件都会回到零速度。
默认线速度为 `0.2 m/s`、角速度为 `0.35 rad/s`。可在启动时覆盖：

```bash
rosrun vacuum_robot_simulation rover_direct_wasd.py \
  _linear_speed:=0.2 _angular_speed:=0.35
```

不建议正式采集超过 `0.3 m/s`。里程计 TF 为 50 Hz，采集器使用最近真值位姿；
在 `0.2 m/s` 下最大时序平移误差约为 `4 mm`，低于默认 `30 mm` 体素。

当前叶根派生车只包含底盘、四轮、MID360、`600 N` 吸附力和连续运动学差速插件，
不会加载 PX4、MAVLink、GPS、IMU、磁力计或气压计。插件只积分线速度与角速度，
不查询叶片网格、不做接触投影，也不根据点云 ROI 判断是否允许运动。旧
`r1_rover_mid360_surface` 和 `surface_following_plugin` 只保留作历史回归。

## 完整覆盖建议

完整叶片历史模式不属于当前默认轻量入口。需要该模式时先执行
`source scripts/setup_simulation_env.bash`，再启动 `phase2_blade_collection.launch`。
完整叶片不旋转，轴线沿世界 `+X`，模型约覆盖 `x=0..60.4 m`。小车初始朝向
世界 `+Y`，开始纵向扫描前先按住 `D` 约 `4.5 s`，使车头从 `+Y` 转向 `+X`。

建议按以下顺序采集：

1. 在根部附近静止 `3–5 s`，确认 RViz 实时点云和绿色累积点云均存在。
2. 沿世界 `+X` 从根部缓慢行驶到叶尖安全区，避免驶出网格边缘。
3. 在可通行宽度内横向换道，反向沿 `-X` 返回，形成蛇形覆盖。
4. 根部宽、叶尖窄，换道前必须在 Gazebo GUI 中确认下一条通道仍位于叶片表面。
5. 对前缘、后缘和曲率变化大的区域降低速度并增加往返重叠。
6. 每完成一条长通道保存一次中间 PCD，最终覆盖完成后再保存一次正式结果。

当前直接运动插件限定在初始世界 XY 采集平面，适合上表面数据采集。叶片侧面和背面完整覆盖
不能把当前上表面 PCD 宣称为整个闭合叶片表面。叶根曲面真值采集现已提供独立入口：

```bash
roslaunch vacuum_robot_simulation phase2_blade_root_surface_collection.launch \
  gui:=false rviz:=false collect:=true
rosrun vacuum_robot_simulation rover_direct_wasd.py \
  _command_topic:=/simulation/rover/cmd_vel
```

该入口使用 `r1_rover_mid360_drive`。它保证采集位姿连续，但不模拟跨越叶片侧壁或
背面的吸附动力学；一整圈指原地航向旋转，不是沿闭合叶根截面爬行一整圈。

只切换到物理裁剪叶根世界但保留平面运动时使用：

```bash
roslaunch vacuum_robot_simulation phase2_blade_root_collection.launch
```

## 采集状态与保存

查询累计帧数和原始点数：

```bash
rosservice call /mid360_cloud_collector/status
```

保存当前地图：

```bash
rosservice call /mid360_cloud_collector/save
```

清空累计结果并重新开始：

```bash
rosservice call /mid360_cloud_collector/reset
```

正常关闭 launch 时会自动保存。仍建议在关闭前显式调用 `save`，并检查输出：

```bash
ls -lh data/phase2/blade_full.pcd
head -n 11 data/phase2/blade_full.pcd
```

PCD 头部应包含 `FIELDS x y z intensity`、非零 `POINTS` 和 `DATA binary`。
进一步检查点数据：

```bash
rosrun vacuum_robot_simulation validate_phase2_pcd.py \
  data/phase2/blade_full.pcd --minimum-points 1000
```

Gazebo Classic 的射线传感器线程在模型和 `gzserver` 同时退出时，偶发触发上游
`boost::lock_error`/线程关闭异常。该问题不影响运行时点云，但建议按以下顺序关闭：

```bash
rosservice call /mid360_cloud_collector/save
rosservice call /gazebo/delete_model "model_name: 'r1_rover_mid360_drive'"
# 然后在 roslaunch 终端按 Ctrl+C
```

该操作只卸载仿真模型，不涉及实机或 PX4。

## 快速验收

传感器验收：

```bash
rosrun vacuum_robot_simulation validate_mid360_topics.py --timeout 30
```

短距离运动验收：

```bash
rosrun vacuum_robot_simulation validate_direct_motion.py \
  _speed:=0.2 _duration:=1.0
```

完整圆周与点云稳定性验收：

```bash
rosrun vacuum_robot_simulation validate_kinematic_collection.py
```

运动验收会使小车前进约 `0.2 m`，正式扫描前如需恢复起点，应重启 launch。

## 点云边界

- 插件不再把无回波射线的最大量程端点发布为有效点，避免产生 45 m 球壳。
- 累积器丢弃距离雷达小于 `0.30 m` 的近场点，以去除车体回波。
- 累积器默认 `use_roi=false`，移动与采集不受叶片 ROI 约束。需要在线裁剪时可显式
  设置 `use_roi:=true`，正式数据仍应在 Phase 3 做可复现后处理。
- 累积器在 `odom` 真值坐标中合并扫描，并在保存时执行体素降采样。
- 当前扫描 CSV 是确定性近似模式，不等同于 MID360 精确非重复扫描轨迹。

## 坐标裁剪与后续重建

PCD 目标坐标系为 `odom`；当前 Gazebo 真值链中它与世界坐标对齐。可直接提取
`x=0..10 m` 叶根，但必须同时使用叶片 Y/Z ROI 排除地面与场景干扰点。
执行命令、实际点数和初步网格见
[Phase 3 点云预处理与 PCA 说明](Phase3_点云预处理与PCA说明.md)。

无 GUI 叶根曲面采集实测实时因子约 `0.98..0.99`。若控制在墙钟时间中显得延迟，
先用 `gz stats -d 3 -p` 检查实时因子；采集时优先关闭 Gazebo GUI 和 RViz，并使用
物理裁剪叶根世界。当前链路不包含 PX4，因此 `PX4_SIM_SPEED_FACTOR` 不适用。
