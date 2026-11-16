# 真空吸附机器人规划工程规则

本规则适用于整个仓库。修改代码、配置、脚本、数据说明和项目自有文档时必须遵守。

## 成熟算法优先与交付规则

- 实现定位、建图、配准、规划、优化或控制算法前，先检索官方仓库、论文和现有成熟实现，并核查与本工程系统、传感器、许可证的兼容性。
- 优先下载、固定版本、构建并验证已有实现，再增加最小必要的接口适配。已有成熟算法满足需求时，不另写替代核心。
- 选型文档必须列出上游 URL、提交 ID、子模块、实际源码位置、适配层位置、构建命令、验证结果与已知限制；仅创建同名目录或启动文件不能称为已经集成。
- 确需自行实现的工程逻辑应说明已有方案为何不适用、实现边界和验证方法。不得因自己更熟悉某种写法而跳过检索。
- 每轮任务交付前同步更新中文 README、AGENTS 导航、详细说明，并生成相应构建记录和实验报告。保留失败结果，明确“实现、编译、运行、精度验收、实机验收”的区别；新文档必须进入 docs/README.md。

## 工作空间职责

- `simulation_ws`：Gazebo Classic、MID360、派生车模、原始点云采集器、位置采集脚本和仿真启动文件。
- `slam_ws`：Point-LIO、FAST-LIO 构建适配、Livox 驱动、六自由度定位接口和实机采集器；仿真传感器生成留在 simulation_ws。
- `slam_ws/third_party/FAST_LIO`：固定提交的官方子模块及 ikd-Tree；`slam_ws/src/fast_lio` 在构建目录完成 driver2 消息兼容，不手改上游源码。
- 沿用既有顶层工作空间目录；定位源码与其依赖统一归入 `slam_ws`，新增功能优先放入已有模块，不在根目录另设第三方或平行工作空间目录。
- `adhesion_robot_ws`：机器人应用逻辑、轨迹 ROS 桥接与面向实机的控制代码。
  `surface_motion_control` 承担几何闭环与停车检查；不要将控制写入只发布参考的 `surface_trajectory_bridge`。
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
| 路线复审 | `docs/说明文档/Phase0_2026-09课题路线复审.md` | 当前优先级、科研收敛与证据等级 |
| LIO 与曲面重建 | `docs/说明文档/Phase6_LIO选型与曲面重建使用说明.md` | 双后端、外参、实机采集、PCD 到轨迹 |
| 两轮检测主流程 | `docs/说明文档/Phase6_先建图后二轮检测流程.md` | 首轮手操建图、双地图产物、固定图定位与第二轮跟踪 |
| 曲面闭环 | `docs/说明文档/Phase7_曲面贴附仿真与闭环跟踪.md` | 完整法向贴附、IMU、几何跟踪与验证 |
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

六自由度新链使用 `scripts/build_surface_lio.bash`；运行控制前额外加载
`adhesion_robot_ws/devel/setup.bash --extend`。旧默认不启动 LIO 的说明只适用于原定点扫描；
新 `surface_lio_collection.launch` 显式启动选定 LIO，不启动 PX4。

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
  `livox_frame`；不要把雷达内置 IMU 原点、飞控 IMU 原点和 `base_link` 默认视为相同。
- 仿真适配节点负责将仿真消息转换为稳定接口；实机启动文件只能加载真实 Livox 驱动。
- 不得为项目传感器直接改写 PX4 上游机型；派生模型置于
  `simulation_ws/src/vacuum_robot_simulation/models` 并记录来源和修改。

## 定位与控制的构建指导

- 正式任务采用两轮流程：首轮手操六自由度扫描建图，离线优化/补扫/验收后冻结地图，再生成完整检测范围轨迹；第二轮先在固定图上重定位和手操验证，再开启自动跟踪。不得将未知图中一边规划一边自主全周跟踪作为默认目标或前置门槛。
- 定位地图与叶片任务点云必须同源、同坐标基准、绑定版本。清理非叶片点云只作用于任务分支；定位分支保留稳定且可重复观测的环境结构。第二轮可维护局部 LIO 点图，但不得在线改写已验收任务地图和参考路径。
- 两轮接口、验收顺序和实现状态以 `docs/说明文档/Phase6_先建图后二轮检测流程.md` 为准。先验图加载不等于正确定位；不得把历史真值地图加 mesh 轨迹实验写成已完成手操建图到二轮检测。
- 先读取 Phase 0 路线复审、Phase 6 接口和 Phase 7 验收文档。优先复用成熟估计器，依据同 bag 和目标硬件测量选择后端。
- LIO 支持六自由度；禁止新增将 roll/pitch/z 清零或要求法向朝上的采集限制。
- `imu <- lidar`、`imu <- base_link`、`world <- camera_init`、`surface_contact <- base_link` 分别管理，注明标定状态。现有实机外参符号争议必须测量核实后修改。
- 统一接口保留 `/lio/raw_odom`、`/lio/cloud_registered`、`/lio/odom`、`/localization/odom`；后端和驱动互斥。
- 仿真真值只用于评估或显式一次初始对齐；运行中不得以真值替代 LIO 并声称闭环成功。估计机体使用 `base_link_lio` 避免与真值 TF 混淆。
- 理想贴附运动学、真实接触动力学、无噪声 IMU 和实物测量的证据分别记录；理想贴附不代表已验证吸附力、履带滑移或 LESO。
- 参数 `valid` 仅表示已实现的时间/跳变检查，不能证明不存在慢漂移、退化或协方差已标定。定位失败时先排查观测与标定，再调控制器。
- 固定地图配准必须声明地图的来源、坐标系和独立采集批次；禁止将它作为无先验建图的证据。局部注册 PCD 不随世界定位修正自动重写。
- ICP 的收敛和低残差不能作为定位可信的唯一依据；对称曲面必须验证错误配准和慢漂移。闭环验收失败不得通过放宽保护门限、替换为动态真值反馈来规避。
- 短环点云的最大 PCA 方向可能是径向，不能无条件当作叶片轴线。使用显式轴提示时记录来源；轨迹必须继承拟合的 surface_axis、surface_origin 和 patch_0_center_direction，避免 UV 半周归属错位。
- 点云拟合成功不等于闭环可执行：先检查覆盖、几何误差、接缝、机体外参和差速运动约束。
- 新增或修改接口需要可重复验证；不要为了追求静态文件数量限制拆掉必要的职责边界，也不要无依据地扩建抽象层。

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
