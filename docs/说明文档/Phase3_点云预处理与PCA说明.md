# Phase 3 点云预处理与 PCA 说明

## 模块边界

点云预处理能力已由 `surface_fitting_adapter` 接管，不再保留独立的
`reconstruction_ws`。adapter 从磁盘读取 PCD，不订阅 Gazebo 话题，也不依赖仿真真值
TF；仿真与实机只要输出兼容的 XYZ 或 XYZI PCD，即可复用同一离线链路。

`surface_fitting_adapter/src/interface_adapter.cpp` 只负责参数解析、输入类型选择和输出
组织；`src/feature_extension.cpp` 负责项目功能补充：ROI、滤波、PCA、MLS、GP3 诊断、
mesh 侧面采样和闭合侧面分片。NURBS 核心保持在 `surface_fitting` 子模块中。

## 处理链

```text
PCD -> 有限值检查 -> 可选 CropBox -> 可选 VoxelGrid
    -> 重力方向主平面剔除 -> 可选 SOR/ROR -> PCA
    -> 可选 MLS -> 可选 GP3 诊断 -> NURBS 开放 patch
```

- PCA 给出中心、特征值和最长主轴，用于固定叶片轴向、分片和数据质量判断。
- MLS 输出法向平滑点云；GP3 生成质量诊断网格，不是最终曲面模型。
- NURBS 才是 UV 正反向映射与轨迹的曲面事实来源。

## 构建

系统 PCL 1.10 不含 `on_nurbs`，必须使用隔离 PCL 1.14：

```bash
./scripts/build_surface_fitting.bash
```

该脚本把 PCL 1.14 安装到 `$HOME/.local/vacuum_robot/pcl-1.14`，不得把该路径加入 ROS
catkin 的全局环境，避免与 Point-LIO 的系统 PCL 1.10 发生 ABI 混用。

## PCD 运行示例

```bash
LD_LIBRARY_PATH="$HOME/.local/vacuum_robot/pcl-1.14/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
surface_fitting_adapter/build/blade_surface_fit \
  --input data/phase2/blade_full.pcd --input-type pcd \
  --output-dir data/phase3/blade_root/adapter_run \
  --crop 0 10 -2.85 4.95 1.4 6.6 \
  --voxel 0.03 --remove-plane true --plane-distance 0.03 \
  --plane-min-ratio 0.15 --plane-normal-cos 0.85 \
  --sor-mean-k 30 --sor-stddev 1.0 \
  --mls-radius 0.08 --polynomial-order 2 \
  --gp3-radius 0.12 --gp3-mu 2.5 --gp3-neighbors 100 \
  --fit-mode pca --ref-normal 0 0 1
```

只限制 X 会保留地面、掉落后采集区域或远景；ROI 必须联合限制 X/Y/Z。实机数据不能
直接复用 Gazebo `odom` 数值，运行前应记录坐标系、外参版本、时间同步方式和实际包围盒。

## 输出与验收

| 文件 | 含义 |
| --- | --- |
| `prepared.pcd` | ROI、体素和统计滤波后的 NURBS 输入 |
| `prepared_smoothed.pcd` | MLS 平滑和法向输出，仅在启用 MLS 时生成 |
| `prepared_mesh.vtk` | GP3 质量诊断网格，仅在 MLS 和 GP3 均启用时生成 |
| `patch_0/input.pcd` | 该 NURBS patch 的实际输入 |
| `patch_0/surface.stl` | 拟合曲面网格 |
| `fit_metrics.yaml` | 点数、PCA 主轴、参数和近似误差 |
| `拟合实验报告.md` | 本次输出的中文说明 |

历史实验中，`blade_root_filtered.pcd` 的 `125827` 点经 adapter 启用 MLS 后得到
`125812` 个平滑点，并成功输出 GP3 VTK 网格。该结果说明处理链完整可用，不意味着
输出目录中的 `cloud_cleanup_report.md` 记录自动剔除的每一步点数。当前有限视角 PCD
是否适合闭合重建，必须结合报告、叶片覆盖率和 PCA 主轴共同判断，不能只看拟合是否成功。
