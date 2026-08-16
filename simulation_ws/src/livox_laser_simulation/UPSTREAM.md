# 上游来源记录

- 上游仓库：`https://github.com/Tfly6/Mid360_px4_sim_plugin.git`
- 源码树：`44bcd80e0edf6e797edd004cd5bb2bb8fcfd9d18`
- 获取时间：2026-07-14。当时当前网络环境无法直接执行 Git clone，因此通过
  GitHub API 获取源码。

本地修改包括：使用 CMake 检测到的系统 Protobuf 替代硬编码的
`libprotobuf.so.9`；链接 `RayPlugin`；完整声明 catkin 依赖；为初始集成验证提供
生成的轻量扫描模式。原插件复制的旧 ODE 碰撞实现已替换为 Gazebo 11 维护的
`ODEMultiRayShape`，动态射线方向和 Livox 消息发布逻辑仍保留在插件中。

上游仓库没有许可证文件，且功能包清单中的许可证为 `TODO`。将该内置功能包分发到
本项目之外前，必须先确认并解决许可证问题。
