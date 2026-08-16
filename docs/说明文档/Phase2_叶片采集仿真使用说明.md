# 叶片点云采集与吸附运动仿真

## 叶片模型与世界坐标

当前 `WindTurbine_Blade1.STL` 使用毫米单位。Gazebo 模型位于
`models/wind_turbine_blade`，加载时统一缩放 `0.001`，缩放后的包围范围约为：

- X：`0..60.3997 m`，沿叶片轴线。
- Y：`0..7.39508 m`。
- Z：`0..4.99961 m`。

`model.sdf` 的 visual 与 collision 均只引用 `WindTurbine_Blade1.STL`。目录中的
`WindTurbine_Blade.STL` 是旧模型历史对照，不参与当前世界加载、碰撞或点云扫描。

`blade_collection.world` 不旋转叶片，只将模型原点平移到世界
`(0,-2.65,1.5)`。叶片保持原始右手坐标系，X 轴沿叶片轴线并垂直于 YZ 截面；
叶片轴线在模型 YZ 截面内约为 `(2.65,2.5)`，对应世界 YZ 坐标约为 `(0,4)`。

## 小车初始位姿

小车继续使用世界坐标 `(1,0,6.5) m`，车头 `base_link +X` 朝叶片 `+Y`。新叶片
在该点正下方的外表面高度约为世界 `z=6.356 m`，与设计值约 `6.4 m` 一致。
启动文件使用：

```text
roll  =  0
pitch =  0
yaw   =  pi/2
```

该姿态使 `base_link +X` 沿叶片 `+Y`，并使 `base_link -Z` 指向叶片上表面内部。
四个轮组已恢复 PX4 R1 Rover 的原始 `base_link z=0.0215 m` 安装高度。此前增加的
`adhesion_pad_visual` 和车体箱形 collision 均已删除，车体接触几何只保留四个原始
轮胎，避免底部长方体卡住运动。
此前用于规避旧模型穿模的局部切平面接触补片已经删除，碰撞与 MID360 射线扫描现在
都只使用新叶片 STL，不再产生补片平面回波。

## 吸附力

`adhesion_force_plugin` 在每个 Gazebo 物理步对 `base_link` 质心施加局部
`(0,0,-600) N`。该力不经过 PX4，也不修改 PX4 执行器输出。
模型生成或重新启用吸附时，力会在 `3 s` 内由 `0` 平滑增加到 `600 N`，降低轮胎
首次接触叶片时的冲击。
通用简易世界默认关闭吸附；`px4_rover_mid360_blade.launch` 会显式设置
`adhesion:=true`，避免不同世界误用同一默认力状态。

状态话题：

```text
/simulation/adhesion/wrench
```

临时关闭和恢复吸附力：

```bash
rosservice call /simulation/adhesion/set_enabled "data: false"
rosservice call /simulation/adhesion/set_enabled "data: true"
```

轮胎纵向摩擦系数 `mu=0.9`。当前默认采集模型由运动学插件保持连续位姿，吸附力
话题用于验证接口，不以该模型评估轮胎载荷、接触稳定性或真实吸附动力学。

## 启动仿真

Phase 2 当前默认使用无 PX4 采集入口：

```bash
cd /home/ww/Projects/Vacuum_robot_planning
source scripts/setup_collection_env.bash
roslaunch vacuum_robot_simulation phase2_blade_root_surface_collection.launch \
  gui:=false rviz:=true collect:=true
```

完整采集流程见 [Phase 2 叶片点云采集使用说明](Phase2_叶片点云采集使用说明.md)。以下
PX4 启动命令作为 Phase 7 前的历史入口保留。

物理裁剪叶根模型保持相同缩放、平移和坐标方向，可在平面和曲面真值模式间切换：

```bash
roslaunch vacuum_robot_simulation phase2_blade_root_collection.launch
roslaunch vacuum_robot_simulation phase2_blade_root_surface_collection.launch
```

第二个入口是当前默认：加载独立轻量派生模型，不查询碰撞网格、不估计局部法向，
只保留底盘、MID360、吸附力与连续运动学差速控制。该模式用于稳定数据采集，不替代
实机 LIO、接触检测、轮胎动力学或吸附控制。

```bash
cd /home/ww/Projects/Vacuum_robot_planning
source scripts/setup_simulation_env.bash
roslaunch vacuum_robot_simulation px4_rover_mid360_blade.launch \
  gui:=true pointlio:=true rviz:=true
```

只验证 Gazebo、PX4、MAVROS 和点云时可设置 `pointlio:=false rviz:=false`。
RViz 默认显示 `/livox/lidar/pointcloud`，该话题是适配器输出的标准
`sensor_msgs/PointCloud2`，不需要等待 Point-LIO 发布 `/cloud_registered`。

## WASD 控制

Phase 2 当前默认直接向 Gazebo 发布速度：

```bash
rosrun vacuum_robot_simulation rover_direct_wasd.py
```

当前默认控制话题：

```bash
rosrun vacuum_robot_simulation rover_direct_wasd.py \
  _command_topic:=/simulation/rover/cmd_vel
```

该入口不需要解锁、飞行模式或 MAVROS。以下内容仅说明封存的 PX4 控制链。

系统中已经存在 QGroundControl：

```text
/home/ww/Applications/QGroundControl-x86_64.AppImage
```

模型会向 UDP `14550` 转发 QGC 数据，WSLg 正常时可以连接。但 QGC 图形界面、
虚拟摇杆焦点和物理手柄透传在 WSL 中更容易受宿主环境影响，因此当前主控制入口选用
终端 WASD。历史脚本通过 MAVROS `/mavros/manual_control/send` 进入 PX4 手动输入链，
不会直接控制 Gazebo 轮关节。

在另一个已加载项目环境的终端中执行：

```bash
rosrun vacuum_robot_simulation rover_wasd_control.py
```

按键：

| 按键 | 动作 |
| --- | --- |
| `W` | 前进 |
| `S` | 后退 |
| `A` | 原地左转 |
| `D` | 原地右转 |
| `Space` | 停止 |
| `X` | 停止并解除 PX4 解锁 |
| `Q` 或 `Esc` | 停止、释放 RC override、解除解锁并退出 |

脚本启动后会等待 MAVROS，发送中位 RC 输入，切换 PX4 `MANUAL` 模式并请求解锁。
按键停止超过 `1.0 s` 后自动回中，因此应按住方向键持续运动。速度可通过
`_throttle_offset` 和
`_steering_offset` 调整，例如：

```bash
rosrun vacuum_robot_simulation rover_wasd_control.py \
  _throttle_offset:=100 _steering_offset:=180
```

当前默认值即为上述低速参数。完成叶片表面移动验收前，不应直接提高到旧的
`180/250` 设置。

自动低速运动验证使用同一条 MAVROS 手动控制和 PX4 差速控制链：

```bash
rosrun vacuum_robot_simulation validate_rover_motion.py \
  _throttle_offset:=100 _duration:=1.0
```

脚本会记录 Gazebo 起止位姿，并在没有移动、移动距离异常或离开叶片表面时返回失败。

## 本轮验证状态

- 叶片模型成功加载于世界 `(0,-2.65,1.5)`，未施加旋转。
- 新网格在小车正下方的外表面高度为世界 `z=6.356 m`，小车由
  `(1,0,6.5)` 从叶片外侧载入。
- 车模 XML、启动文件和 RViz 配置语法检查通过。
- `simulation_ws` 已重新编译，PointCloud2 适配器与吸附力插件链接成功。
- MID360 三路话题动态验证通过，雷达提升至 `base_link z=0.40 m` 后可获得叶片回波。
- Gazebo 直接运动验证通过：`0.2 m/s` 持续 `2 s`，水平位移 `0.4000 m`，垂直变化
  小于 `0.0001 m`。
- PX4 轮式运动会触发 Classic ODE 锁步，已封存到 Phase 7，不作为本轮采集入口。
- Phase 2 PCD 累积与二进制保存通过，完整覆盖仍需按采集路线人工执行。
- 原地完整圆周验证通过：最大位置偏移 `0.000149 m`、姿态闭合误差 `0.014815 rad`，
  运动期间 MID360 输出 `137537` 点。
- 无 GUI 叶根场景实时因子为 `0.98..0.99`，运动采集保存 `4439` 个有限体素点。
