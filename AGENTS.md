# 真空吸附机器人规划工程规则

本规则适用于整个仓库。修改代码、配置、脚本、数据说明和项目自有文档时必须遵守。

## 模块边界

- `simulation_ws`：Gazebo Classic、MID360、派生车模、原始点云采集器、位置采集脚本和仿真启动文件。
- `slam_ws`：Point-LIO、Livox 驱动和实机采集器；不得引入仿真专用实现。
- `adhesion_robot_ws`：机器人应用逻辑、轨迹 ROS 桥接与面向实机的控制代码。
- `surface_fitting`：Git 子模块，上游 NURBS、UV 映射和曲率核心；不得引入 ROS、PX4、
  Gazebo 或项目专用逻辑。
- `surface_fitting_adapter`：父仓库的离线规划适配层，承担 PCD/mesh 输入、自动冗余剔除、PCA、
  闭合侧面分片、报告、网格和 UV CSV 输出。不得依赖 ROS、PX4 或 Gazebo 运行时。
- `surface_trajectory_planner`：父仓库的纯 C++ 曲面轨迹子工程，承担双 patch 有效域过滤、
  统一 `(s,theta)` 坐标、覆盖轨迹、时间离散和机体外参转换。不得依赖 ROS、PX4、
  Gazebo 或 PCL。
- `data`：本地采集和拟合输出。大体积点云、网格和 UV CSV 默认不提交。

不得重新创建 `reconstruction_ws`。原有 ROI、VoxelGrid、SOR、PCA、MLS 和 GP3 诊断
能力只能在 `surface_fitting_adapter` 的功能补充层维护。

## Adapter 代码架构

`surface_fitting_adapter/src` 保留接口适配、功能补充和独立点云前处理三个项目实现文件：

| 文件 | 唯一职责 |
| --- | --- |
| `interface_adapter.cpp` | 命令行参数、PCD/mesh 输入选择、输出目录与上游接口编排 |
| `feature_extension.cpp` | PCA、STL 采样、端面筛除、分片、GP3 诊断和指标输出 |
| `cloud_preprocessor.cpp` | 与 ROS/Gazebo 解耦的有限值、ROI、体素、主平面和离群点剔除 |

公共数据结构与函数声明放在 `include/surface_fitting_adapter.hpp`。仅为修复可复用上游问题
且已取得明确维护方案时，才可修改子模块；项目适配逻辑必须留在父仓库。

`surface_fitting` 固定使用隔离 PCL 1.14，由 `scripts/build_surface_fitting.bash` 安装到
`$HOME/.local/vacuum_robot/pcl-1.14`。不得将该前缀加入 ROS catkin 的全局
`CMAKE_PREFIX_PATH`，避免 Point-LIO 的 PCL 1.10 ABI 混用。

## 闭合曲面与规划

- 单个上游开放 NURBS 不得被声明为周期闭合面。
- 叶根闭合需求仅为侧面一周，不包含前后端面或水密实体。
- 当前标准实现为按 PCA 主轴角度拆成两个带重叠区的开放 patch；每个轨迹点必须携带
  `patch_id`。
- `combined_surface.stl` 只用于组合显示，不是拓扑焊接网格。
- 接缝切换前必须验证重叠区的位置、法向、切向和逆映射连续性。
- 点云 ROI、去噪与干扰剔除属于离线后处理，不得参与仿真小车的运动许可；仿真采集器只能保存原始点云。
- NURBS `u/v` 是 patch 内部参数，不得直接声明为物理轴向/周向坐标。规划状态使用由三维
  几何建立的 `(s,theta)`，PCA 主轴定义为 `z_surface`。
- `surface_trajectory_planner` 只能在有效半周和接缝混合带内使用 UV 样本，不得在 NURBS
  错误外延区域生成轨迹。
- 接触点轨迹与机体轨迹必须通过 `surface_contact <- base_link` 外参分离；零外参只能用于
  接口验证，不得作为实机标定结论。
- ROS 轨迹发布、LIO 投影和底盘控制应作为独立桥接模块，不得写入纯几何规划器。
- `adhesion_robot_ws/src/surface_trajectory_bridge` 只发布参考 `Path`、目标 `PoseStamped` 和
  轨迹索引，不得直接生成底盘速度或绕过后续安全控制器。

## 构建与运行导航

处理某一模块前先阅读对应项目文档，避免扫描整个工作树。

| 范围 | 文档 | 入口 |
| --- | --- | --- |
| 工程总览与常用命令 | `README.md` | 当前阶段、构建、启动和参数简表 |
| 文档总索引 | `docs/README.md` | 构建、说明、实验文档导航 |
| 工程总纲与科研路线 | `docs/说明文档/Phase0_工程总纲与科研路线.md` | 分阶段出口、论文主线和实验矩阵 |
| 仿真架构 | `docs/说明文档/Phase1_仿真系统架构.md` | 工作空间边界、运行时数据流 |
| MID360 仿真 | `docs/说明文档/Phase1_MID360仿真使用说明.md` | 仿真构建、接口和环境加载 |
| 叶片采集 | `docs/说明文档/Phase2_叶片点云采集使用说明.md` | 直接运动、PCD 保存和验收 |
| 叶片仿真 | `docs/说明文档/Phase2_叶片采集仿真使用说明.md` | 叶片世界、吸附力、RViz、WASD |
| PCD 前处理 | `docs/说明文档/Phase3_点云预处理与PCA说明.md` | adapter 的 ROI、滤波、PCA、MLS、GP3 |
| 点云冗余剔除 | `docs/说明文档/Phase2_点云冗余剔除方法与使用说明.md` | 手动/自动方法、RANSAC 主平面和 adapter 命令 |
| NURBS 接口 | `docs/说明文档/Phase3_surface_fitting接口解析.md` | 上游与 adapter 分层、UV 接口 |
| 拟合调参 | `docs/说明文档/Phase3_NURBS拟合参数调节说明.md` | 参数语义、基线和比较方法 |
| 闭合侧面 | `docs/说明文档/Phase4_闭合侧面双Patch拟合说明.md` | 双 patch、接缝与组合显示 |
| 曲面轨迹 | `docs/说明文档/Phase5_曲面坐标与覆盖轨迹规划.md` | `(s,theta)`、外参、离散输出和验收 |
| 实机采集 | `docs/说明文档/实机_MID360点云采集说明.md`、`docs/说明文档/实机_MID360点云扫描与三维建图流程.md` | 驱动、点云保存、rosbag、扫描策略与漂移检查 |
| PX4 封存链 | `docs/说明文档/Phase7_PX4-Classic-Rover兼容说明.md` | 恢复前条件与已知限制 |
| 构建与迁移 | `docs/构建文档/` | 历史构建、Git 提交、实机同步 |
| 实验记录 | `docs/实验报告/` | 验收结果、问题、原因和建议 |

默认采集构建顺序为 `ROS Noetic -> slam_ws -> simulation_ws`；运行前使用
`source scripts/setup_collection_env.bash`。默认叶片采集不启动 PX4、MAVROS 或 Point-LIO。
Phase 7 才使用 `scripts/build_simulation_env.bash` 和 `scripts/setup_simulation_env.bash`。

## 文档规则

- 根目录只保留项目总览 `README.md` 与本规则 `AGENTS.md` 两份项目 Markdown。
- `docs/构建文档/`：环境、构建、迁移和复用报告，文件名使用
  `YYYY-MM-DD_内容.md`；自动清单置于其 `自动清单/` 子目录。
- `docs/说明文档/`：功能解析、接口和操作说明，文件名使用
  `PhaseN_内容.md` 或 `实机_内容.md`。
- `docs/实验报告/`：验证结果、问题、原因和改进建议，文件名使用 `YYYY-MM-DD_内容.md`。
- `docs/README.md` 是唯一文档索引；新增、移动或废弃项目文档时必须同步更新。
- 项目自有 Markdown 的正文、标题、表头、结论和注释必须使用简体中文。命令、路径、
  话题、参数、软件名、提交 ID 和原始输出保持原样。
- 不翻译、不移动、不改写第三方完整功能包内的官方文档；项目对第三方的选型、来源和
  本地修改说明仍属于项目文档，必须使用中文。
- 文档只记录已验证事实。预期、风险和待验证工作必须明确标记，不得写成已完成结论。

## 配置与接口

- 实机标定是外参事实来源；仿真配置使用明确的 `*_sim.yaml`，不得覆盖实机配置。
- 坐标变换按 `parent <- child` 记录，注明单位和 RPY 约定。
- 稳定雷达接口：`/livox/lidar`，类型 `livox_ros_driver2/CustomMsg`；雷达 frame 为
  `livox_frame`，飞控机体/IMU frame 为 `base_link`。
- 仿真适配节点负责将仿真消息转换为稳定接口；实机启动文件只能加载真实 Livox 驱动。
- 不得为项目传感器直接改写 PX4 上游机型；派生模型置于
  `simulation_ws/src/vacuum_robot_simulation/models` 并记录来源和修改。

## 验收要求

传感器或仿真变更至少确认：受影响 catkin 工作空间可构建、Gazebo 无插件加载错误、
`/livox/lidar` 类型与点数正确、TF/外参一致、实机启动仍使用实机驱动。

adapter 变更至少确认：隔离 PCL 1.14 构建成功、自动剔除报告生成、PCD 与 mesh 输入各有一次有限输出、
旧数据输出未被覆盖、`fit_metrics.yaml` 与中文实验报告生成、双 patch 时接缝指标存在。

trajectory planner 变更至少确认：Eigen3 独立构建成功、输出无非有限值、轴向间距和环数
符合配置、patch 切换处无位置跳变、法向和四元数单位化、旧 Phase 3/4 输出未被覆盖。

不得提交任意工作空间的 `build/`、`devel/`、`install/`、`log/`、`.catkin_workspace`、
PCD、bag、LVX、STL、VTK、轨迹 CSV 或机器本地 PCL 前缀。提交前运行 `git diff --check`、
`git status --short` 和 `git submodule status`。
