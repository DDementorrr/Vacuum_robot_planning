# Phase 7 曲面贴附仿真与闭环跟踪

正式任务以[先建图后二轮检测](Phase6_先建图后二轮检测流程.md)为主线。本文的真值
参考图加 mesh 轨迹是诊断基线，不能替代首轮手操建图成果到二轮检测的完整验收。

> 2026-09-07 状态：全周理想贴附通过，LIO/ICP 完整闭环精度未通过。运行示例用于
> 仿真诊断，不代表可直接迁移到实机自主运动。见本轮实验报告中的错误配准与停车记录。

## 1. 仿真层级

新入口 `surface_lio_collection.launch` 使用局部法向射线查询、切向前进和绕法向转向。
车体 +z 始终沿局部外法向，允许侧壁和倒置。运动通过理想几何约束保持贴附，没有
世界 z 朝上的限制，也没有叶片点云剔除对运动许可的限制。

该模式为理想吸附运动学，被动约束承担法向支撑；模型设为 static，由插件连续推进。
不是“600 N 已经战胜重力”的动力学证明。原下压力插件、动力学车模与定点扫描脚本
保留；本模式不加载无效的静态模型力插件。真实失压脱附、履带滑移、接触载荷、吸附
控制响应和 LESO 扰动注入必须另建动力学基线。

差速/履带车控制输入为 `linear.x` 和 `angular.z`。任意曲面方向可通过转向后前进达到，
不代表可以像全向车一样直接施加侧向速度。仿真中 `angular.z` 是机体法向轴的角速度，
不是世界 yaw 角速度。

IMU 位于 base_link 原点：角速度由 SO(3) 相邻姿态计算，线加速度为 `R^T(a-g)`，SI
单位，100 Hz，不直接向 LIO 提供世界姿态。当前无随机噪声和偏置游走，属于理想传感器
基线，不是实物 MID360 IMU 的高保真等效模型。雷达整帧射线瞬时采样时设置
`instantaneous_scan=true`，全点零 offset，避免虚构扫描时间造成错误去畸变；真实
driver2 数据保留逐点 offset，不经过仿真消息适配器。

## 2. 启动与手动采集

```bash
source scripts/setup_collection_env.bash
mkdir -p "$HOME/vacuum_robot_data"
roslaunch vacuum_robot_simulation surface_lio_collection.launch \
  gui:=false rviz:=true backend:=fastlio \
  output_path:="$HOME/vacuum_robot_data/sim_fastlio_001.pcd"
```

`backend:=pointlio` 切换算法。`lio:=false truth_cloud:=true` 只验证理想贴附扫描；真值
PCD 使用单独的 `truth_path`。默认世界含非对称环境结构用于可观测性对照；使用
`world:=$(rospack find vacuum_robot_simulation)/worlds/blade_root_collection.world`
可重现无额外结构的退化世界，两种结果必须分开报告。
新入口默认 PCD 文件名包含会话标识，避免多次启动覆盖同名文件；显式指定 output_path
或 truth_path 时由操作者选择新文件名。

另开终端加载相同环境后：

```bash
rosrun vacuum_robot_simulation rover_surface_scan.py --speed 0.08 --duration 180 --settle 15
# 转向后向另一方向采集
rosrun vacuum_robot_simulation rover_surface_scan.py --speed 0 --turn-rate 0.15 --duration 5 --settle 0
# 复用 WASD，指定新曲面命令话题
rosrun vacuum_robot_simulation rover_direct_wasd.py _command_topic:=/simulation/rover_surface/cmd_vel
```

`rover_surface_scan.py` 是定时速度扫描，不是定位闭环；机器人随实际碰撞面弯曲而改变
姿态。不得同时运行扫描脚本、WASD 和闭环控制器。插件有 0.5 秒命令超时，运动限速与
加速度斜坡；接触查询失败保持最后位姿并报告失败，不虚构继续移动。

## 3. 参考轨迹与闭环

独立模块 `adhesion_robot_ws/src/surface_motion_control` 订阅 `/localization/odom` 与
`/localization/valid`。用完整姿态将参考点误差投影到机体，控制前进与绕法向转向；
没有把 roll/pitch 清零，也不订阅 Gazebo 真值。它是切平面 Pure Pursuit 几何基线，尚非 NMPC。
前视距离默认 0.25 m，最近点仅在前方 0.5 m 弧长内搜索，避免密集轨迹点和定位噪声
导致反复追点。使用成熟的 `kappa=2*y/(x*x+y*y)` 转向关系，并非新控制算法。
选型参考 [Nav2 Pure Pursuit 官方说明](https://github.com/ros-navigation/navigation2/blob/main/nav2_regulated_pure_pursuit_controller/README.md)；
Nav2 完整插件依赖 ROS2 和平面代价地图，本工程只适配此几何关系到 ROS1 机体切平面，
未移植其碰撞检查、调速器或宣称具有其完整安全功能。

```bash
source /opt/ros/noetic/setup.bash
source adhesion_robot_ws/devel/setup.bash
roslaunch surface_motion_control track.launch \
  trajectory_csv:=/绝对路径/trajectory_body.csv \
  command_topic:=/simulation/rover_surface/cmd_vel \
  path_translation:='[0.0, -2.65, 1.5]' speed:=0.08
rosservice call /surface_tracker/enable 'data: true'
```

示例平移只适用于在 **原始叶片 mesh 坐标中** 生成的轨迹。world 点云轨迹用零平移；
LIO 点云轨迹需使用对应 `world <- camera_init` 配准的平移与 RPY。外参已在
`trajectory_body.csv` 中应用，不要再次加离面高度。

初始机体须在 `start_index` 对应轨迹点附近（捕获距离 0.75 m、离面误差 0.25 m，法向
夹角余弦大于 0.7）；控制器不会把机器人瞬移到轨迹上。过远时停车并发布原因。轨迹
点顺序推进，不因相邻扫描环空间接近而跳圈。进入末端 0.10 m 弧长且末点机体切向
距离小于 0.04 m 时停车；仍保持原离面与法向检查，这不是三维位置精度保证。

RViz：Fixed Frame=`world`，Path=`/surface_tracker/path`，Pose=`/surface_tracker/target`。
检查 `/surface_tracker/status`、`/surface_tracker/index` 和 `/localization/status`。
定位或健康信号超过 0.5 秒未更新则零命令；原始里程计异常跳变后需人工检查并重启定位。

任务地图与 LIO 初始化系在仿真启动时用已知初始位姿一次对齐，属于明确的仿真标定。
之后不再读取移动真值修正定位。可选固定地图 ICP 更新 world 配准；正式实机需自行
测量初值或重定位，不能使用仿真一次初始位姿机制。

### 3.1 固定地图配准闭环

单独的固定地图节点复用系统 PCL ICP：2 Hz，0.12 m 体素、40 次迭代、0.5 m 最大对应
距离。接受条件为收敛、0.2 m 范围内匹配率大于 70%、匹配 RMS 小于 0.10 m、扫描中心
校正小于 0.5 m、校正角小于 0.15 rad。位姿桥平滑融合配准，超过 2 秒无有效更新则
世界定位无效，控制停车。这些门限不是全局可观测性证明，也不保证 ICP 没有局部极值。

参考图必须是独立批次、world 坐标、含稳定结构的 PCD，不是叶片拟合面自动生成的定位图。
测试中使用前一批理想真值扫描的固定地图，这是“已知地图定位”实验，不是未知地图
建图成功。复现实验前可单独启动：

```bash
source scripts/setup_collection_env.bash
mkdir -p "$HOME/vacuum_robot_data"
roslaunch vacuum_robot_simulation surface_lio_collection.launch \
  lio:=false truth_cloud:=true gui:=false rviz:=false \
  truth_path:="$HOME/vacuum_robot_data/reference_world_001.pcd"
# 另一终端加载环境后，完成单独一轮扫描并保存
rosrun vacuum_robot_simulation rover_surface_scan.py --speed 0.08 --duration 210 --settle 15
rosservice call /raw_cloud_collector/save
```

停止这次仿真，再启动独立闭环会话，禁止同时启动两套 Gazebo 或命令发布者：

```bash
source scripts/setup_collection_env.bash
source adhesion_robot_ws/devel/setup.bash --extend
roslaunch vacuum_robot_simulation surface_tracking.launch \
  trajectory_csv:=$PWD/data/phase5/blade_root_surface_sim_v2/trajectory_body.csv \
  reference_pcd:="$HOME/vacuum_robot_data/reference_world_001.pcd" \
  gui:=false rviz:=true enabled:=false speed:=0.08
# 核对 RViz、定位状态、模型初值后才开启
rosservice call /surface_tracker/enable 'data: true'
```

轨迹 CSV 不随 Git 提交；示例复现先按 Phase 4 命令生成双 patch，输出目录设为
`data/phase3/20260907_current_mesh_metadata`，使用 `--uv-resolution 80 --mesh-resolution 100`，
其余基线参数保持一致。随后：

```bash
surface_trajectory_planner/build/surface_trajectory_generate \
  --config surface_trajectory_planner/config/blade_root_surface_sim.cfg
python3 surface_trajectory_planner/tests/validate_trajectory.py \
  data/phase5/blade_root_surface_sim_v2 --max-step 0.012
```

配置是与本轮拟合批次绑定的仿真诊断样例，不是任意叶片的通用标定。换输入后必须
重新读取 `fit_metrics.yaml` 中的轴线、原点与 patch 半周基准。不同批次用新输出目录。

## 4. 验收

```bash
python3 simulation_ws/src/vacuum_robot_simulation/scripts/validate_surface_lio.py \
  --output /tmp/独立验证批次 --duration 72 --speed 0.25 --drive --require-lio
```

这个脚本会发送运动命令，只能在独占仿真里运行。记录全周角覆盖、法向 z 正负变化、
接触状态、IMU 有限性，以及按时间对应的 LIO/真值误差。实际闭环验收时去掉 `--drive`，
由 tracker 独占控制命令。是否达到精度门限必须看 `metrics.json`，仅进程退出成功不能
视为定位/闭环精度合格。仿真大误差数据不得当作有效叶片点云送入最终规划。

完整轨迹验收可用：

```bash
python3 simulation_ws/src/vacuum_robot_simulation/scripts/validate_surface_lio.py \
  --output /tmp/surface_tracking_unique_run --duration 320 --wall-timeout 900 \
  --require-lio --max-rmse 0.3 --require-completed --min-coverage 5.8 \
  --trajectory-csv data/phase5/blade_root_surface_sim_v2/trajectory_body.csv \
  --path-translation 0 -2.65 1.5
python3 adhesion_robot_ws/src/surface_motion_control/test/test_surface_tracker.py
```

覆盖角度按本 world 的 `(y,z-4)` 计算，只适用于当前叶根，不是任意曲面通用指标。
`truth_path_rmse_m` 是真值到参考折线采样点的最近距离，不是定时轨迹跟踪误差；应同时
查看完成标志、索引、法向范围、定位误差和有效率。合格的接触/IMU 测试不能代替闭环
精度验收。所有失败与改善见本轮实验报告。
