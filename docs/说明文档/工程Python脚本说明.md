# Python 脚本清单

项目自有 Python 入口如下。第三方功能包内脚本不在此重复列出。

| 功能包 | 脚本 | 用途 |
| --- | --- | --- |
| `vacuum_robot_simulation` | `scripts/rover_direct_wasd.py` | Phase 2 无 PX4 WASD 控制 |
| `vacuum_robot_simulation` | `scripts/validate_direct_motion.py` | Gazebo 直接运动自动验收 |
| `vacuum_robot_simulation` | `scripts/validate_mid360_topics.py` | MID360 三路点云一致性验收 |
| `vacuum_robot_simulation` | `scripts/validate_phase2_pcd.py` | 二进制 PCD 点数、有限值和边界验收 |
| `vacuum_robot_simulation` | `scripts/validate_surface_motion.py` | 曲面接触、位移和姿态跟随自动验收 |
| 工程脚本 | `scripts/uv_grid_to_pcd.py` | 将 NURBS UV 网格采样 CSV 转为 RViz 可显示的 PCD |
| `vacuum_robot_simulation` | `scripts/validate_kinematic_collection.py` | 默认采集底盘完整圆周、位姿稳定和点云连续性验收 |
| `vacuum_robot_simulation` | `scripts/rover_wasd_control.py` | 封存的 PX4/MAVROS 手动控制 |
| `vacuum_robot_simulation` | `scripts/validate_rover_motion.py` | 封存的 PX4 运动验收 |

`adhesion_robot_ws/src` 中的实机控制脚本：

| 功能包 | 脚本 |
| --- | --- |
| `adhesion_robot_rc_control` | `scripts/rc_override_rover_test.py` |
| `adhesion_robot_rc_control` | `scripts/rc_velocity.py` |
| `adhesion_robot_rc_control` | `scripts/rc_velocity_.py` |
| `adhesion_robot_rc_control` | `scripts/velocity_run.py` |

默认的 Offboard 启动辅助命令：

```bash
docker/scripts/start_offboard.sh velocity_run.py
```
