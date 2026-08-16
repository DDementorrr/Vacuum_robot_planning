# 网格侧面采样报告

输入 STL：`simulation_ws/src/vacuum_robot_simulation/models/wind_turbine_blade_root/meshes/WindTurbine_Blade_Root.STL`。

STL 已按 `0.001` 缩放；总三角面：`3262`；保留侧面三角面：`2360`；采样点：`30000`。

端面筛选条件：`abs(normal dot PCA_axis) < 0.85`。本流程只拟合柱面侧向，不拟合前后端面。
