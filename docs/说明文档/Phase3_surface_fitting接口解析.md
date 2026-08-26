# Phase 3 surface_fitting 接口解析

## 分层边界

| 层 | 位置 | 职责 |
| --- | --- | --- |
| 上游核心 | `surface_fitting` 子模块 | NURBS 拟合、UV 正反向映射、曲率和网格导出 |
| 接口适配 | `surface_fitting_adapter/src/interface_adapter.cpp` | CLI、PCD/mesh 输入选择、输出目录和运行报告调用 |
| 功能补充 | `surface_fitting_adapter/src/feature_extension.cpp` | PCA、STL 采样、端面筛除、双 patch 分片、诊断和输出 |
| 点云前处理 | `surface_fitting_adapter/src/cloud_preprocessor.cpp` | 与 ROS/Gazebo 解耦的自动冗余剔除、体素、主平面和离群点处理 |

adapter 的 `src` 只能保留上述两个项目实现文件。不得将项目专用逻辑写回未发布的
`surface_fitting` 子模块，也不得把 ROS、PX4 或 Gazebo 依赖引入上游核心。

## 上游接口

核心类 `surface_reconstructor::Nurbs` 提供：

| 能力 | 接口 | 工程用途 |
| --- | --- | --- |
| 曲面拟合 | `fitSurface`、`fitSurfaceByCorners` | PCA 包围盒或四角初始化开放 NURBS |
| UV 正向映射 | `getPos`、`getNormal` | UV 到位置和法向 |
| 世界点逆映射 | `getClosestPoint` | 定位点或轨迹点投影回 UV |
| 微分几何 | `getPosDeriv`、`getCurvature` | 后续姿态与曲率约束 |
| 网格导出 | `saveSurfaceAsStl` | 离线查看拟合曲面 |

`dynamic_planning::InvKin` 面向五自由度飞行器或机械臂，不适用于当前差速吸附车，
不进入当前规划主线。

## PCA 是否保留

必须保留。UV 是局部参数，但上游不保证每次拟合的 U/V 方向与叶片轴线一致。adapter
将 PCA 最长特征向量定向到世界 `+X` 半空间，用于：

1. 固定叶片轴向和 patch 分片参考。
2. 判断点云轴向覆盖与截面闭合度。
3. 定义闭合侧面的角度坐标、seam 和重叠区。
4. 为后续曲面元数据保存稳定的工程语义。

规划仍以 NURBS UV 为主，PCA 不是第二套轨迹坐标系。

## 输入、输出与可视化

`--input-type pcd` 输入传感器点云；`--input-type mesh` 输入二进制 STL，并按
`--mesh-scale` 统一单位。每个 patch 输出 `surface.stl`、`uv_grid.csv` 和
`uv_scan_path.csv`。`uv_grid.csv` 可以用：

```bash
python3 scripts/uv_grid_to_pcd.py INPUT/uv_grid.csv /tmp/uv_grid.pcd
```

转换后用 `pcl_ros/pcd_to_pointcloud` 发布到 RViz。详细参数见
[Phase 3 NURBS 拟合参数调节说明](Phase3_NURBS拟合参数调节说明.md)，闭合侧面设计见
[Phase 4 闭合侧面双 Patch 拟合说明](Phase4_闭合侧面双Patch拟合说明.md)。
