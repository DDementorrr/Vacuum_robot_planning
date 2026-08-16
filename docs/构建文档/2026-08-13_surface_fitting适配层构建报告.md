# surface_fitting 适配层构建报告

生成日期：2026-08-13。

## 变更

- 删除独立 `reconstruction_ws`，将 ROI、VoxelGrid、SOR、PCA、MLS 和 GP3 诊断迁入
  `surface_fitting_adapter`。
- adapter 的 `src` 仅保留 `interface_adapter.cpp` 和 `feature_extension.cpp`：前者负责
  输入/输出接口，后者负责项目功能补充。
- 新增二进制 STL 侧面采样、端面剔除、PCA 轴向、闭合侧面双 patch 和接缝近似指标。
- 更新采集与仿真构建脚本，移除对旧 catkin 工作空间的加载和构建。

## 构建命令与结果

```bash
./scripts/build_surface_fitting.bash
```

构建成功。工具使用隔离 PCL 1.14，输出为：

```text
surface_fitting_adapter/build/blade_surface_fit
```

系统 VTK CMake 配置发出若干缺失可选目标的警告，但 PCL 发现、链接和可执行文件生成均
成功。该警告没有阻断当前构建；若未来需要 VTK Python 或 OpenGL 工具，应单独修复系统
VTK 安装，而不是改动 adapter。

## 兼容性验证

- Mesh：叶根 STL 双 patch 拟合成功，输出位于
  `data/phase3/blade_root_mesh_fit/baseline_v2/`。
- PCD：`blade_root_filtered.pcd` 的 `125827` 点单 patch 拟合成功，输出位于
  `data/phase3/blade_root/adapter_validation/`。
- PCD 预处理：启用 MLS 与 GP3 后产生 `125812` 个平滑点和 `prepared_mesh.vtk`，输出位于
  `data/phase3/blade_root/adapter_preprocess_validation/`。
- 旧 PCD NURBS 输出 `data/phase3/blade_root/surface_fit/` 未修改。

## 组合 STL 修复

初版 `combined_surface.stl` 错误地将二进制 patch STL 当作 ASCII 文本拼接，造成验证软件
无法读取。2026-08-15 已修复为直接从每个拟合 NURBS 的三角面缓存写出标准二进制 STL，
不再拼接子文件字节。

基线和四组参数目录已全部重新生成。2026-08-15 的最终实现使用半平面三角形裁剪、两条
seam 分支匹配和拉链式过渡带；基线组合文件为 `22383` 个三角面，满足二进制 STL 的
`84 + triangle_count * 50` 结构校验。各 patch 的未裁剪原始网格另存为
`surface_untrimmed.stl`。

完整指标与参数对比见
[2026-08-13 叶根 Mesh 双 Patch 拟合实验报告](../实验报告/2026-08-13_叶根Mesh双Patch拟合实验报告.md)。
