# 曲面拟合报告

输入点云：`data/phase3/blade_root/blade_root_filtered.pcd`。有效点数：`125827`。

拟合初始化：`corners`。参考法向：`[0, 0, 1]`。

输出 `surface.stl` 为拟合曲面网格；`uv_grid.csv` 提供 UV 到世界坐标和法向量；`uv_scan_path.csv` 提供蛇形覆盖顺序。UV 范围为当前开放 NURBS patch 的归一化 `[0, 1] x [0, 1]`，不表示闭合曲面的周期坐标。

该工具不保存可跨进程加载的 NURBS 控制点。需要在线逆映射时，应在同一进程内保留拟合对象并调用 `getClosestPoint`；跨进程流程以本次导出的 CSV 为稳定交换格式。
