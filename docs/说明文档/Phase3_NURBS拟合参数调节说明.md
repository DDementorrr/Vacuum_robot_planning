# Phase 3 NURBS 拟合参数调节说明

## 适用范围

本说明对应 `surface_fitting_adapter/build/blade_surface_fit` 和上游固定版本
`surface_fitting@128be982391eddf294023a5cd74a56fc4d7e0beb`。参数只应在同一输入、同一
采样密度、同一分片策略下比较；不要把不同 PCD 覆盖率或不同 mesh 缩放的误差直接横比。

## 可调参数

| 参数 | 作用 | 调节方向 |
| --- | --- | --- |
| `--interior-smoothness` | 内部曲面平滑约束 | 增大可抑制局部波纹，过大将损失局部形状或拉大接缝 |
| `--interior-weight` | 点到曲面的内部数据权重 | 增大可更贴近输入点，也可能跟随噪声 |
| `--fit-mode pca|corners` | 初始 NURBS 曲面 | 完整开放片可比较两者；当前叶根 mesh 基线使用 `corners` |
| `--uv-resolution` | CSV UV 采样密度 | 只影响导出与近似误差采样，不改变求解本身 |
| `--mesh-resolution` | STL 三角化密度 | 只影响显示网格，不改变求解本身 |
| `--patch-overlap-degrees` | 闭合侧面两片的重叠角度 | 增大有利于接缝校验，过大使 patch 数据重复并增加求解范围 |
| `--mesh-samples` | STL 面积采样点数 | 提高可减少采样随机性，但增加时间和内存 |
| `--endcap-normal-threshold` | 端面剔除阈值 | 接近 1 保留更多侧面；过低可能误删高曲率区域 |

上游还固定使用 NURBS 阶数 `4`、两次 refinement 和十次迭代。adapter 当前不暴露这些
值，不能在报告中把它们伪称为可调参数。

## 边界参数限制

上游 `fitSurface()` 与 `fitSurfaceByCorners()` 只把输入点填入 `NurbsDataSurface::interior`，
没有填充 `boundary` 约束。因此 `--boundary-smoothness` 与 `--boundary-weight` 会被记录，
但在当前输入路径中基本不影响求解。需要真实边界约束时，应先在上游或新的项目功能层
明确边界点提取和测试方案，不能靠盲目调参解决。

## 推荐流程

1. 固定输入、单位、ROI、mesh 采样点数和分片策略。
2. 首先检查点云是否有限、是否包含端面或地面、PCA 主轴是否符合叶片轴向。
3. 从 `interior-smoothness=0.1`、`interior-weight=1.0` 起跑基线。
4. 分别只改一个变量：平滑可试 `0.01`、`0.1`、`1.0`；数据权重可试 `1.0`、`10.0`。
5. 同时看每片 RMS、最大误差、重叠区近似接缝误差、STL 形状和 UV 连续性。
6. 只在形状、误差和接缝均可接受时记录为新基线；输出目录必须使用新名称。

## 2026-08-13 叶根 mesh 对比

输入为 `WindTurbine_Blade_Root.STL`，缩放 `0.001`，面积采样 `30000` 点，端面阈值
`0.85`，双 patch 重叠 `15` 度，`corners` 初始化。结果保存在
`data/phase3/blade_root_mesh_fit/parameter_sweep/`。

| 配置 | 平滑 | 数据权重 | patch_0 RMS(m) | patch_1 RMS(m) | 接缝 RMS(m) |
| --- | ---: | ---: | ---: | ---: | ---: |
| `smooth_low` | 0.01 | 1.0 | 0.11836 | 0.12446 | 0.07298 |
| `baseline` | 0.1 | 1.0 | 0.11814 | 0.12408 | 0.07286 |
| `smooth_high` | 1.0 | 1.0 | 0.11949 | 0.12426 | 0.09602 |
| `data_strong` | 0.1 | 10.0 | 0.11912 | 0.12571 | 0.07291 |

当前输入下 `0.1/1.0` 是最合适的基线：高平滑明显增大接缝误差，较高数据权重没有
改善误差。该结论仅针对当前高质量 mesh 采样，不能直接用于未清理、有限视角的实机 PCD。
