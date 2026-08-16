# MID360 仿真插件选型

## 已评估仓库

| 仓库 | 环境适配情况 | 结论 |
| --- | --- | --- |
| `Livox-SDK/livox_laser_simulation` | 基于 Ubuntu 18.04、ROS Melodic、Gazebo 9 | 仅作为官方上游参考 |
| `fratopa/Mid360_simulation_plugin` | 兼容 ROS Noetic 和 Gazebo 11 | 可用的中间分支 |
| `Tfly6/Mid360_px4_sim_plugin` | 支持 Noetic/Gazebo 11，包含 MID360、PX4 示例和自滤除 | 选作集成基础 |

选用的上游源码树：`44bcd80e0edf6e797edd004cd5bb2bb8fcfd9d18`。

## 本地兼容策略

由于当前代理环境不能稳定地直接克隆 GitHub，插件源码以内置方式保存在
`simulation_ws`。本地修改仅限构建兼容、默认话题和工程集成。项目自有适配节点
把插件消息转换为 `livox_ros_driver2/CustomMsg`，Point-LIO 本身不依赖仿真功能包。

上游精确的 `mid360-real-centr.csv` 约为 25 MB，当时无法通过当前网络链路稳定
下载。初始系统验证使用相同 CSV 格式的确定性轻量级 360 度扫描模式，可验证插件
加载、碰撞扫描、ROS 发布、坐标系和外参，但不表示精确复现 Livox 非重复采样轨迹。
后续替换 CSV 无需修改代码或启动文件。
