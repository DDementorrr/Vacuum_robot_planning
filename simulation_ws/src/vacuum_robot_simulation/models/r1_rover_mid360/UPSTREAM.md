# 模型来源记录

- 几何模型与 PX4 Classic 接口来自 `PX4/PX4-SITL_gazebo-classic`，版本为
  Classic Rover 模型删除提交 `6697ab169ceab512dc706acea63df4c882662c60`
  的前一个版本。
- 网格和模型历史保存在本机 PX4 Gazebo Classic 子模块中。
- MID360 实机外参来源为 `slam_ws/src/Point-LIO/config/mid360.yaml`；仿真模型在
  `config/mid360_extrinsics.yaml` 中单独记录升高和下倾后的安装位姿。

项目修改内容包括：重命名模型；增加固定的 `livox_frame`；嵌入 MID360 射线传感器；
在 `/sim/livox/lidar_raw` 发布仿真原始消息；增加独立吸附力插件；根据叶片外表面
配置接触和制动参数；轮组几何保持上游 `z=0.0215 m`；保留上游模型中的 PX4
Classic MAVLink 和车轮控制插件。RViz 所需标准 PointCloud2 由独立消息适配器发布，
不修改 MID360 插件或 Point-LIO 的 Livox 消息接口。
