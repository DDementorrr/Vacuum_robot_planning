# Phase 6 LIO 选型与曲面重建使用说明

## 1. 结论与适用边界

正式应用采用[先建图后二轮检测](Phase6_先建图后二轮检测流程.md)：本文采集入口用于
首轮及定位诊断，第二轮需加载已验收固定图并完成重定位。LIO 局部估计仍可继续运行，
但不能把首轮累计 PCD 自动等同于已优化地图，或把加载先验图自动等同于定位正确。

2026-09-07 的工程决策是保留 Point-LIO，增加固定版本的 FAST-LIO2 对照后端，不以未经
同数据测试的算力判断替换实机默认值。实机新入口默认 Point-LIO；仿真新入口默认
FAST-LIO，属于验证候选，并非已经证明在 Jetson 上更优。

两者均为六自由度激光惯性里程计，不要求车辆水平、只在地面行驶或保持世界 z 轴朝上。
旧曲面插件的竖直射线与 `normal.Z()>0.1` 才是原贴附仿真的上表面限制。LIO 能输出
六自由度并不代表任意曲面环境都有充分可观测性：近似圆柱只提供径向约束，沿主轴位移
与绕轴转动可能退化；局部平面不能约束所有切向位移。IMU 不能无限期消除这些漂移。

因此“只扫描无特征叶片也能稳定全周重建”目前不能作为保证。实机需让雷达同时看见
稳定的非对称环境结构，必要时增加几何靶、视觉标志/相机或低频绝对定位，并记录退化与
失败样本。不可将人工锁定高度、真值位置反馈伪装成 LIO 的效果。

## 2. 上游实现选择

| 实现 | 能力与代价 | 当前采用方式 |
| --- | --- | --- |
| FAST-LIO2 | ikd-Tree 与迭代误差状态滤波，直接点到地图匹配，支持 ARM；实际负载取决于点数、地图分辨率和线程 | 拉取官方固定提交，新增 driver2 构建适配 |
| Point-LIO | 逐点处理、高带宽，对振动及剧烈运动有针对性；高输出频率不等于本平台必然耗能更多 | 保留现有源码和旧启动入口，用统一入口做 A/B |
| FAST_LIO_LOCALIZATION | 已有地图上的全局配准与局部里程计融合，不是未知地图全周重建器 | 后续固定地图重定位候选，本轮未安装 |
| GLIM | 三维激光惯性建图、全局优化、人工闭环和地图修正工具 | 长序列离线精修候选，本轮不把其依赖叠加进 Noetic 主工作空间 |
| LI-Init | 雷达与 IMU 时间偏移、外参初始化 | 外置 IMU 标定候选，需有充分运动激励 |
| PCL ICP | 固定地图与当前扫描的刚体配准，不需要重写求解器 | `vacuum_robot_lio/src/lio_map_registration.cpp` 调用系统 PCL，作为有初始对齐的验证基线 |

来源（2026-09-07 核查）：

- [FAST-LIO 官方仓库](https://github.com/hku-mars/FAST_LIO)：算法、ARM、点时间与外参定义。
- [Point-LIO 官方仓库](https://github.com/hku-mars/Point-LIO)：高带宽、振动与激烈运动能力。
- [FAST_LIO_LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)：已建地图重定位。
- [GLIM](https://github.com/koide3/glim) 与 [使用说明](https://github.com/koide3/glim/blob/master/docs/quickstart.md)：全局优化及人工闭环。
- [LI-Init](https://github.com/hku-mars/LiDAR_IMU_Init)：时空外参初始化。
- [PCL ICP 官方教程](https://pointclouds.org/documentation/tutorials/iterative_closest_point.html)：配准核心直接复用；不自写最近点迭代求解器。

本轮没有把 FAST_LIO_LOCALIZATION 整包叠加到现有定位后端：其历史 ROS/Python/Open3D
环境需要额外迁移，且会重复引入一份 FAST-LIO。采用已有系统 PCL 完成最小固定地图
配准，保留来源和对照文档；这不是全局搜索定位，也不带回环图优化。

FAST-LIO 上游位于 `slam_ws/third_party/FAST_LIO`，提交
`7cc4175de6f8ba2edf34bab02a42195b141027e9`；ikd-Tree 提交
`e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4`。`slam_ws/src/fast_lio` 只在构建目录
生成 `livox_ros_driver -> livox_ros_driver2` 命名空间替换，不改上游滤波算法或源码。
编译使用系统 PCL，不能加载离线 NURBS 的 PCL 1.14 前缀。当前为单工作线程构建基线，
所以不能直接拿上游多线程结果比较 CPU。

## 3. 三类外参必须分开

1. `imu <- lidar`：LIO 的 `mapping/extrinsic_T/R`，雷达在所用 IMU 中的位置姿态。
2. `imu <- base_link`：里程计机体转换；实机雷达内置 IMU 与飞控原点一般不同。
3. `world <- camera_init`：局部 LIO 地图到任务地图的配准，不是雷达安装倾角。

最后还需独立的 `surface_contact <- base_link`，供离线轨迹应用底盘离面高度。
不能通过改消息 `frame_id`、只左乘姿态旋转而保留原位置来替代完整 SE(3) 转换。
旧 `odom_to_mavros` 含历史固定姿态修正，新入口不启动它；本轮不向飞控发送位姿。

| 配置 | 内容 | 状态 |
| --- | --- | --- |
| `Point-LIO/config/mid360.yaml` | 现有实机 LIO 参数与雷达内置 IMU 外参 | 保留原值 |
| `vacuum_robot_lio/config/fastlio_real.yaml` | 同一实机输入和既有平移符号 | 与 FAST-LIO 官方 MID360 示例的平移符号相反，必须核查原标定方向 |
| `Point-LIO/config/mid360_sim.yaml` | 仿真机体 IMU 到雷达的安装变换 | 新统一入口覆盖 IMU 话题为 `/livox/imu` |
| `vacuum_robot_lio/config/fastlio_sim.yaml` | `[0.011,0.02329,0.4]` m、绕 y 轴 45 度 | 与当前仿真 SDF 一致 |
| `vacuum_robot_lio/config/extrinsics_real.yaml` | 机体外参与任务地图配准 | `calibrated: false`，零值是占位，不允许世界系闭环 |
| `vacuum_robot_lio/config/extrinsics_sim.yaml` | 仿真 IMU 位于 base_link 原点 | 启动后用已知初始位姿一次对齐 |

实机开启控制前在自己的标定 YAML 中填入测量值和 `calibrated: true`，通过 launch 的
`extrinsics:=绝对路径` 加载。仅设置布尔值不构成标定。Point-LIO 的实机加速度单位配置
仍继承 `acc_norm=1.0`；仿真为 SI 单位。先静止测量 `/livox/imu` 模长，再核验驱动单位。

仿真 FAST-LIO 使用上游 [MARSIM 配置路径](https://github.com/hku-mars/FAST_LIO/blob/main/config/marsim.yaml)
的 `lidar_type: 4`，输入 `/livox/lidar/pointcloud`，匹配当前整帧瞬时 XYZI 射线。
实机 FAST-LIO 使用 `lidar_type: 1` 的 driver2 CustomMsg；Point-LIO 仿真使用零逐点
offset 的 CustomMsg。不能将 MARSIM 类型或仿真零时间偏移配置直接复制到真实雷达。

## 4. 构建和切换

在工程根目录：

```bash
git submodule update --init --recursive
./scripts/build_surface_lio.bash
source scripts/setup_collection_env.bash
```

实机手动移动采集（不需要 Gazebo 或 PX4）：

```bash
source /opt/ros/noetic/setup.bash
source slam_ws/devel/setup.bash
mkdir -p "$HOME/vacuum_robot_data"
roslaunch vacuum_robot_data_collection surface_collection.launch \
  backend:=pointlio profile:=real \
  output_path:="$HOME/vacuum_robot_data/real_pointlio_001.pcd" \
  record:=true bag_prefix:="$HOME/vacuum_robot_data/real_pointlio_001"
```

结束并保存该次数据后，把 `backend:=pointlio` 改为 `backend:=fastlio`，使用另一个输出
目录。不能同时启动两个后端或两个 Livox 驱动。原 `mid360_collection.launch` 与旧
Point-LIO 入口继续可用，未静默更改其话题。

同数据回放：先停止真机驱动，设置 `/use_sim_time=true`，用
`surface_collection.launch profile:=real driver:=false backend:=...` 启动，再
`rosbag play --clock` 回放；回放时只选择 `/livox/lidar /livox/imu`，避免把旧估计输出和
TF 一起注入新估计器。两个算法各用新 ROS 会话、相同 bag、相同裁剪区间与点数。

新接口：

| 话题 | 含义 |
| --- | --- |
| `/livox/lidar`、`/livox/imu` | driver2 CustomMsg 与 IMU 输入 |
| `/lio/raw_odom` | 上游 `camera_init <- body` |
| `/lio/odom` | 外参转换后的局部 `camera_init <- base_link_lio` |
| `/lio/cloud_registered` | 算法注册点云，`camera_init` 中，不再二次变换 |
| `/lio/valid` | 局部估计初始化、时效与跳变检查，控制新采集器是否继续累积 |
| `/localization/odom` | 标定后 `world <- base_link_lio` |
| `/localization/valid` | 初始化、时间和跳变检查通过；不是完整可观测性证明 |
| `/localization/status` | 等待标定、超时、跳变锁停等原因 |
| `/localization/map_alignment` | 可选 PCL 配准得到的 `world <- camera_init`，并非 Gazebo 位姿 |

采集器支持任意姿态注册点云的累积，未丢弃 roll/pitch/z；它不是回环优化器，不会在
LIO 地图漂移后自动重写历史点。长序列应保存原始 bag 并分段保存 PCD，当前累积器仍
使用内存，不能无限时长采集。滤波与叶片剔除只在 adapter 离线执行。
原采集入口没有默认打开质量门限；新 `surface_collection.launch` 使用 `/lio/valid`，
时间超过 0.5 秒或无效时暂停累积。该门限不能识别所有缓慢漂移，保存的 PCD 仍须验收。

固定地图定位通过 `map_registration.launch reference_pcd:=...` 与 LIO 的
`map_correction:=true` 配合。参考 PCD 必须已经在 world 中且初始位姿误差足够小；
参考图应包含实际稳定环境结构，不能只用对称圆柱，也不能混入本轮运动真值。
配准修正只作用于 `/localization/odom` 和 world TF；原 `/lio/cloud_registered` 与已累积
的 camera_init PCD 不被重新优化。对未知表面的高质量重建仍需实测 bag、外参核验及
离线回环/地图精修，不应宣称加入此定位节点就已解决首次建图漂移。

## 5. 曲面扫描实操

先静止初始化 15 至 30 秒，再从低速直线、原地缓转、上表面到侧面、侧面到底面逐级
检查。推荐先以 0.03 至 0.08 m/s 采集，缓启动、缓停止；这是起步试验范围，不是已经
测定的最优速度。避免遮挡雷达、超盲区贴面与突然转动。雷达的采样时间必须正确，
只延长驻留不能消除错误外参或不可观测方向上的漂移。

每次检查：往返重叠边缘、环闭合误差、姿态连续性、IMU 饱和、时间差、CPU/内存峰值。
实机环绕时需有独立几何测量或标志物评估误差；不能以自估轨迹证明自估地图准确。
完整圆柱的轴向和周向对称性意味着仅靠该曲面做最近点投影不足以恢复全局位置。

保存：

```bash
rosservice call /registered_cloud_collector/status
rosservice call /registered_cloud_collector/save
```

RViz 看 `/lio/cloud_registered` 时 Fixed Frame 设为 `camera_init`。未做任务地图标定
时，不要设为 `world`。仿真专用 RViz 在一次初始对齐后才可以用 `world`。

## 6. PCD 到轨迹

```bash
./scripts/build_surface_fitting.bash
./scripts/build_surface_trajectory_planner.bash
python3 scripts/pcd_to_surface_trajectory.py \
  --input /绝对路径/已检查覆盖的叶片扫描.pcd \
  --output data/phase5/pcd_run_001 \
  --crop 0.2 3.0 -3.0 3.0 1.3 6.7 \
  --rings 2 --spacing 0.3 --speed 0.08 \
  --body-translation 0 0 0.052
```

仅采集一小段叶根环时，最大 PCA 特征向量常是径向而非主轴。可根据独立测量在上述命令
追加 `--axis-hint 1 0 0 --axis-origin 0 0 4`，这只是当前 world 模型的已知轴示例，不能
套用到未配准的实机 PCD。参数必须与 PCD 同坐标系，默认仍保留 PCA 推断。输出将分别
记录 `pca_axis`、实际使用的 `surface_axis`、`surface_origin` 和 `surface_axis_source`。

轨迹自动继承 `patch_0_center_direction` 作为 radial_reference。它规定 patch 0 的
有效半周，不能换成任意世界 x/y 方向，否则可能从外延 UV 样本生成错误曲面轨迹。
调整开始扫描的角度应使用 `seam_angle`，不是擅自旋转 radial_reference。

这里 ROI 与高度只用于 **world 中的仿真示例**。LIO PCD 在 `camera_init` 中，必须从其
实际包围盒设置 ROI，不能照抄该示例。0.052 m 只为仿真车体离面高度，实机需测量。
脚本记录输入 SHA256、配置和日志；目录存在时拒绝覆盖。残差超过门限会保留拟合结果
但拒绝自动生成轨迹。几何输出不等于安全可执行轨迹，仍需检查全周覆盖、接缝、轮廓、
机器人尺寸和姿态变化率。`ring_count>0` 优先于 spacing 的规则继承原规划器。

输出为 `fit/`、`trajectory/trajectory_body.csv`、`trajectory.cfg` 和
`pipeline_manifest.json`。轨迹所在坐标系与输入 PCD 相同；用于控制前必须通过对应的
任务地图配准转换到 `world`。禁止通过仅修改 `frame_id` 处理这一步。

本轮扫描 PCD 的轴提示实验把 patch RMS 从约 0.20 m 降到约 0.075 m，但近似接缝最大
误差仍约 0.269 m，默认 0.15 m 门限正确拒绝自动发布。显式放宽到 0.30 m 的输出只用于
诊断；不得把该参数修改解释为几何精度提升。详见本轮实验报告。
