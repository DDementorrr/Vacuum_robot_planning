# Phase 4 闭合侧面双 Patch 拟合说明

## 结论

当前采用“按主轴角度拆成两片带重叠区的开放 NURBS patch，再组合显示”的方法，
而不把单个开放 NURBS 的 `u=0` 和 `u=1` 强行视为同一条周期边界。该方法采纳原仓库
构建者的建议，适配当前 PCL `on_nurbs` 开放曲面实现。

闭合要求仅针对叶根柱面侧向一周，不拟合前后端面，也不声明形成三维实体的水密封闭。

## 与单 Patch 闭合方案的比较

| 方案 | 优点 | 风险 | 结论 |
| --- | --- | --- | --- |
| 单开放 patch 强制回环 | 输出文件少 | 上游没有周期 NURBS 初始化或 seam 连续约束，边界与逆映射不可靠 | 不采用 |
| 两片分割后拼合 | 每片保持开放曲面假设，可在重叠区独立验收 | 需要管理 patch ID、重叠与轨迹切换 | 当前采用 |
| 三至四片 | 适合局部遮挡或复杂非圆截面 | 元数据和轨迹切换更复杂 | 视实机覆盖情况扩展 |

## 实现

1. 对侧面点云执行 PCA，最长特征向量为叶片轴向，并固定到世界 `+X` 半空间。
2. 在垂直主轴平面建立角坐标。
3. 以 `0` 和 `pi` 为两个 patch 中心，各覆盖半周加重叠角度的一半。
4. 每片独立调用上游开放 NURBS；默认重叠角度为 `15` 度。
5. 对同一批重叠输入点分别投影到两片曲面，计算投影距离的近似接缝 RMS/最大误差。
6. 拟合阶段保留重叠数据，输出阶段按每片的无重叠半周角域对三角形做半平面多边形
   裁剪，生成 seam 交点，不删除穿过边界的整片三角面。
7. 将裁剪平面中的两条相反 seam 分支分别提取，按主轴坐标插值到各自的中线，回写
   单片 STL；组合 STL 再使用拉链式过渡三角带连接两侧不同的边界采样密度。
8. 未裁剪的诊断曲面另存为 `surface_untrimmed.stl`。

`combined_surface.stl` 包含两个裁剪后的 patch 和两条 seam 过渡带。它消除了几何空隙，
但不是周期 NURBS，也不能替代跨 patch 的位置、法向、切向和逆映射连续性验收。

## 运行

```bash
LD_LIBRARY_PATH="$HOME/.local/vacuum_robot/pcl-1.14/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
surface_fitting_adapter/build/blade_surface_fit \
  --input INPUT.STL --input-type mesh --output-dir OUTPUT_DIR \
  --closed-side true --mesh-scale 0.001 --mesh-samples 30000 \
  --endcap-normal-threshold 0.85 --patch-overlap-degrees 15 \
  --fit-mode corners --interior-smoothness 0.1 --interior-weight 1.0
```

输出中 `patch_0/` 和 `patch_1/` 均包含单独的网格与 UV CSV；`fit_metrics.yaml` 包含
每片误差和 `seam.approximate_*`。轨迹规划必须携带 `patch_id`，仅在重叠区通过位置、
法向和切向连续性验收后切换 patch。

## 后续门槛

- 实机 PCD 应先去除地面、车体、重复层和端面后再尝试闭合侧面。
- 采样覆盖不足一周时只能拟合可见开放 patch，不能伪造闭合。
- 若 15 度重叠区仍无法稳定投影，应先检查 PCA 轴向、点云清理和分片 seam 位置，再考虑
  提高 patch 数量。
- 在执行轨迹前，需要将 NURBS 元数据、参考法向、主轴、输入 frame 和外参版本固化为
  可迁移配置；当前 CSV 是离线交换格式，不是在线曲面对象序列化。
