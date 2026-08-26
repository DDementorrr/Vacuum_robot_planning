# 点云冗余剔除方法与使用说明

## 1. 职责边界

仿真和 ROS 采集链路只负责发布、坐标变换和原始点云累积，不负责判断某个点是否属于叶片。
这样可以保留完整观测，避免把错误的在线阈值变成小车运动限制，也便于以后更换剔除参数后重复处理同一份原始数据。

当前边界如下：

| 层级 | 允许职责 | 不允许职责 |
| --- | --- | --- |
| MID360/Gazebo | 生成雷达回波 | 地面剔除、ROI 判断、体素降采样 |
| `raw_cloud_collector` | 按真值 TF 累积并保存原始 PCD | 量程、ROI、体素和离群点过滤 |
| `surface_fitting_adapter` | 可复现的自动剔除、统计报告和拟合前处理 | ROS 订阅、Gazebo 控制 |

仿真中出现地面点是预期现象，不再通过仿真采集器删除；正式流程在 adapter 中处理。

## 2. 常用手动剔除流程

手动处理适合第一次检查传感器安装、确定 ROI 和分析异常点来源，不适合作为最终可重复算法。

### 2.1 CloudCompare 流程

1. 打开原始 `PCD`，先另存为工作副本；原始文件不覆盖。
2. 使用 `Edit -> Segment` 或多边形裁剪框选叶片区域，分别保留叶片和删除地面/车体。
3. 对明显孤立点使用 `SOR` 或半径过滤进行辅助检查。
4. 使用 `Edit -> Scalar fields` 检查强度、距离或时间字段，确认没有误删叶片边缘。
5. 保存为新的 `blade_filtered_manual.pcd`，同时记录坐标系、裁剪框和删除原因。

手动流程的核心不是“看起来干净”，而是保留一个可回溯的操作记录：输入文件、裁剪范围、删除对象、输出点数和软件版本。

### 2.2 PCL 可视化检查流程

可以使用 `pcl_viewer` 或 RViz 检查以下结果：

- 原始点云：确认地面、车体、叶片和无回波异常是否同时存在；
- ROI 后点云：确认叶尖、前缘和后缘没有被框选截断；
- 自动剔除后点云：确认保留下来的叶片仍具有连续轴向和周向结构；
- PCA 主轴：检查主轴是否沿叶片轴线，而不是被地面平面吸引。

## 3. 常用自动方法

| 方法 | 适用对象 | 优点 | 主要风险 |
| --- | --- | --- | --- |
| PassThrough/ROI | 已知安装范围 | 快、确定性强 | 坐标改变后参数失效 |
| VoxelGrid | 过密扫描 | 控制点数和密度 | 叶片薄边缘可能被稀释 |
| SOR | 稀疏孤立噪声 | 对扫描离群点稳健 | 参数过大时会削弱边缘 |
| Radius Outlier Removal | 局部稀疏点 | 能清除小片孤立回波 | 密度变化大的叶片上需谨慎 |
| RANSAC 平面 | 地面、墙面等大平面 | 不依赖固定高度 | 曲面局部近似平面时可能误删 |
| 欧式聚类/连通域 | 叶片与环境分离 | 能保留最大连续目标 | 点云断裂时会拆开叶片 |
| 法向/区域生长 | 法向连续曲面 | 适合曲面区域分割 | 法向估计和阈值较敏感 |
| 深度/时间一致性 | 多帧扫描伪影 | 可处理运动拖影 | 需要可靠时间字段和位姿 |

## 4. 当前采用的自动方案

当前最合适的是“保守几何前处理”组合：

```text
有限值检查
  -> 可选 ROI
  -> 可选 VoxelGrid
  -> 重力方向约束的 RANSAC 主平面剔除
  -> 可选 SOR
  -> 可选半径离群点剔除
  -> PCA/NURBS 拟合
```

RANSAC 平面只有同时满足以下条件才会删除：

1. 平面内点比例达到 `plane_min_ratio`；
2. 平面法向与给定重力方向的绝对点积达到 `plane_normal_cos`；
3. 点到平面的距离不超过 `plane_distance`。

因此在当前仿真中，`odom` 坐标的地面 `z=0` 会被剔除；叶片曲面不会因为仅仅“接近平面”而自动删除。对实机数据，若点云坐标不是重力对齐坐标，应先在外部完成 TF 变换，或修改 `gravity_axis`，不能盲目套用仿真参数。

## 5. adapter 使用命令

先构建隔离 PCL 1.14 的拟合工具：

```bash
./scripts/build_surface_fitting.bash
```

推荐对原始仿真 PCD 使用新输出目录：

```bash
LD_LIBRARY_PATH="$HOME/.local/vacuum_robot/pcl-1.14/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
surface_fitting_adapter/build/blade_surface_fit \
  --input data/phase2/blade_root_surface.pcd \
  --input-type pcd \
  --output-dir data/phase3/blade_root/adapter_auto_clean_2026-08-17 \
  --fit-mode pca \
  --voxel 0.03 \
  --remove-plane true \
  --plane-distance 0.03 \
  --plane-min-ratio 0.15 \
  --plane-normal-cos 0.85 \
  --sor-mean-k 30 \
  --sor-stddev 1.0 \
  --radius 0.08 \
  --radius-min-neighbors 3 \
  --mls-radius 0.08 \
  --gp3-radius 0.12
```

输出包括：

- `prepared.pcd`：自动剔除后的拟合输入；
- `cloud_cleanup_report.md`：每一步保留点数、主平面内点数和触发状态；
- `fit_metrics.yaml`：拟合与接缝指标；
- 后续的 patch、UV 网格和 STL 输出。

参数调节原则：先只启用主平面剔除，再观察报告；叶片边缘断裂时减小 SOR 的标准差阈值强度或关闭半径滤波；地面没有被识别时检查 `gravity_axis`、点云 frame 和 RANSAC 距离阈值。任何自动剔除都不能覆盖原始 PCD。

## 6. 当前限制

自动方法不能凭空恢复雷达没有观测到的叶片背面。若包络扫描后仍缺少区域，先检查采集位姿、雷达外参和垂直视场，再调整剔除参数。点云清理只能删除冗余点，不能补齐采集覆盖。
