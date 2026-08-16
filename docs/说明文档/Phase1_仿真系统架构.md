# PX4 Rover 与 MID360 仿真架构

## 适用范围

当前 Phase 2 至 Phase 5 使用 Gazebo 直接运动支持叶片点云采集、重建和规划开发。
PX4 Rover 链路保留到 Phase 7 恢复。仿真与实机保持相同的点云消息接口，以便后续
接入 Point-LIO/Fast-LIO2 并迁移到实机。

## 仓库结构

```text
Vacuum_robot_planning/
|-- AGENTS.md
|-- docs/说明文档/
|-- simulation_ws/src/
|   |-- livox_laser_simulation/       # 内置的 Gazebo Classic 插件
|   `-- vacuum_robot_simulation/      # 项目自有仿真集成包
|-- surface_fitting/                  # 独立 NURBS 与 UV 规划子模块
|-- surface_fitting_adapter/          # 项目预处理、分片和 NURBS 接口层
|-- slam_ws/                          # Point-LIO 与 Livox 实机驱动
`-- adhesion_robot_ws/                # 应用逻辑与实机控制
```

`simulation_ws` 可以依赖 `slam_ws` 提供的消息定义，但 `slam_ws` 不得依赖仿真功能
包。`surface_fitting_adapter` 是不依赖 ROS 的离线工具，不加入 catkin overlay。构建和加载
顺序为 `slam_ws -> simulation_ws`；`surface_fitting` 与 adapter 使用隔离 PCL 1.14 单独
构建，不加入 catkin overlay。

## 运行时数据流

Phase 2 当前主链路：

```text
/simulation/rover/cmd_vel -> direct_kinematic_drive_plugin
                              |-- /simulation/rover/odom
                              `-- odom -> base_link TF

Gazebo Classic MID360 -> mid360_message_adapter
                              |-- /livox/lidar
                              `-- /livox/lidar/pointcloud
                                          |
                                          v
                              mid360_cloud_collector -> PCD
```

默认叶根采集使用同一条连续运动学链：

```text
/simulation/rover/cmd_vel -> direct_kinematic_drive_plugin
                              |-- /simulation/rover/odom
                              `-- odom -> base_link TF
```

插件不读取碰撞网格、不做曲面投影，也不依据点云 ROI 阻止移动。历史
`surface_following_plugin` 仅用于回归，不进入默认采集链。当前模式保证点云采集位姿
连续，但不验证闭合曲面爬行和吸附接触动力学。

该链路不启动 PX4、MAVROS 和 Point-LIO。累积器使用 Gazebo 真值 TF，因此输出用于
几何与规划算法开发，不用于评估定位精度。

Phase 3 离线链路：

```text
Phase 2 PCD -> CropBox -> VoxelGrid -> SOR -> PCA -> MLS -> GP3
                                                        |
                                                        v
                                                PCD + VTK + 指标
```

该链路位于 `surface_fitting_adapter`，不读取 Gazebo 真值 API。同一程序可处理实机 PCD，
但实机必须重新确定坐标系与 ROI。随后进入曲面规划链：

```text
filtered PCD + PCA -> surface_fitting -> NURBS patch
                                      |-- UV -> 世界位置/法向
                                      |-- 世界点 -> UV 逆映射
                                      `-- UV 覆盖轨迹
```

开放 NURBS 不能自动表示闭合叶根；全周曲面需要 seam 与多 patch 重叠管理。

Phase 6、Phase 7 恢复的定位与控制链路：

```text
Gazebo Classic MID360 插件
  /sim/livox/lidar_raw (livox_laser_simulation/CustomMsg)
             |
             v
mid360_message_adapter
  |-- /livox/lidar (livox_ros_driver2/CustomMsg) -> Point-LIO
  |      `-- /aft_mapped_to_init -> odom_to_mavros
  |                                   `-- /mavros/vision_pose/pose
  `-- /livox/lidar/pointcloud (sensor_msgs/PointCloud2) -> RViz
```

ROS 消息类型包含功能包名称，因此仿真插件与 Livox 驱动中字段相同的消息仍不具备
线级兼容性。`mid360_message_adapter` 负责显式转换，使 Point-LIO 始终使用
`livox_ros_driver2/CustomMsg`。
RViz 使用独立的标准 `PointCloud2` 分支，因此传感器点云显示不依赖 Point-LIO
完成初始化，也不会改变 Point-LIO 的稳定输入类型。

## 仿真后端选择

项目选择 `Tfly6/Mid360_px4_sim_plugin` 作为基础。该项目基于
`fratopa/Mid360_simulation_plugin` 和官方
`Livox-SDK/livox_laser_simulation`，最接近 Ubuntu 20.04、ROS Noetic 与
Gazebo Classic 11 的运行环境，并包含 MID360 和自滤除相关改动。

当前 PX4 仓库只为现代 Gazebo 提供 Rover 模型，而所选 MID360 插件属于 Gazebo
Classic。PX4 上游已于 2025-07-09 删除 Classic R1 Rover 模型，因此本项目从删除
前的最后一个本地上游版本派生 Classic 模型，并在模型旁记录来源。除专用 airframe
外，不修改 PX4 控制算法或现代 Gazebo 模型。

该方案尽量减少对 Point-LIO 和 ROS 1 技术栈的修改。未来迁移到现代 Gazebo 时，
应替换传感器后端和桥接层，不得改变稳定的 `/livox/lidar` 消费接口。

## 坐标系与外参

本项目统一按 `parent <- child` 表示坐标变换：

```text
world
`-- base_link             PX4 机体/仿真 IMU 坐标系
    `-- livox_frame       MID360 测量坐标系
```

Point-LIO 实机配置使用雷达在 IMU 机体坐标系下的标定结果：

```text
base_link <- livox_frame
translation: [0.011, 0.02329, -0.04412] m
rotation: identity
```

为使雷达原点高于底盘碰撞体顶面并改善下视覆盖，仿真专用安装位姿调整为：

```text
base_link <- livox_frame
translation: [0.011, 0.02329, 0.4] m
rotation RPY: [0, 0.78539816339, 0] rad
```

该值只存在于 Gazebo 模型和 `mid360_sim.yaml`，不得覆盖实机 `mid360.yaml`。
Point-LIO 仿真配置使用 MAVROS 输出的国际单位制 IMU 加速度，因此设置
`acc_norm: 9.81`。

## 可移植性规则

- 环境由仓库内脚本配置，不向 `.bashrc` 或 `.profile` 写入必要的全局变量。
- PX4 和工作空间路径通过启动参数或环境变量提供。
- 实机传感器和仿真传感器使用独立启动入口。
- 内置第三方代码必须记录准确的上游版本和本地兼容性改动。
- 生成的扫描模式必须明确标记，并能在不修改源码的情况下替换为制造商完整 CSV。

## 验证层级

1. **插件冒烟验证**：Gazebo 能够加载 MID360 模型并发布点云。
2. **ROS 接口验证**：适配节点输出真实驱动消息类型，且点数不为零。
3. **SLAM 接口验证**：Point-LIO 能够消费点云和指定 IMU 话题。
4. **Phase 2 采集验证**：直接运动、真值 TF、点云累积和 PCD 保存均正常。
5. **稳定采集运动验证**：完整原地圆周无位置跳变，运动期间点云连续，PCD 能保存。
6. **Phase 3/4 验证**：裁剪、PCA、开放 NURBS、UV 方向和逆映射均有有限有效数据。
7. **PX4 系统验证**：Phase 7 恢复 Rover、PX4 SITL、MAVROS 和跟踪控制。
8. **实机迁移验证**：只替换仿真启动入口和配置文件，恢复 Livox 实机驱动和实机
   参数。
