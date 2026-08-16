# PX4 Gazebo Classic Rover 兼容方案

## 当前封存状态

2026-07-17 起，该链路不再作为 Phase 2 数据采集入口。PX4 能启动、MAVROS 能连接、
手动输入能解锁并产生四路同号输出，但 Classic ODE 在首个非零轮速命令后发生锁步。
曾验证目标轮速仅约 `0.119 rad/s`，不是输出过大或左右轮符号冲突。

Gazebo Classic 子模块当前增加了实验性 `force_direct` 控制类型，项目模型也选择该
类型；代码已编译，但在切换 Phase 2 主线前没有完成动态验收。因此不得把 PX4 小车
运动写成已通过，也不得用它替代当前直接采集入口。

Phase 7 恢复前至少需要：

1. 根据实机参数重新建立仿真质量、轮径、轮距、转动惯量和执行器模型。
2. 明确选择轮轴力矩或速度执行器，并完成 Gazebo 锁步回归测试。
3. 验证手动、Offboard、正反转、差速转向和停止状态。
4. 验证吸附力下的曲面接触稳定性，再接入轨迹跟踪。

PX4 提交 `62122279d8` 包含现代 Gazebo Rover airframe，但已经不再包含 Gazebo
Classic Rover airframe 和模型。Classic 模型在仿真子模块提交
`6697ab169ceab512dc706acea63df4c882662c60` 中被删除。

项目模型从该删除提交的父版本导出。PX4 侧仅增加一个项目专用自启动文件：

```text
ROMFS/px4fmu_common/init.d-posix/airframes/
  1061_gazebo-classic_r1_rover_mid360
```

该文件加载当前 `rc.rover_differential_defaults`，并恢复 PX4 最后一个官方 Classic
R1 模型使用的输出功能映射：

| SDF 输入索引 | PX4 输出 | 功能 |
| --- | --- | --- |
| 0、1 | MAIN 1、2 | 左轮电机 101 |
| 5、6 | MAIN 6、7 | 右轮电机 102 |

此方案不修改控制算法或现代 Gazebo 模型。替换或变基 PX4 仓库后，需要重新应用该
airframe 及其 CMake 清单项，然后重新构建 `px4_sitl_default`。
