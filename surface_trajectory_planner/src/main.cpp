#include "trajectory_planner.hpp"

#include <exception>
#include <iostream>
#include <string>

namespace {

void printUsage(const char* executable) {
  std::cout
      << "用法: " << executable << " --config CONFIG_PATH\n\n"
      << "读取双 patch UV 网格，在 (s, theta) 曲面参数空间生成蛇形覆盖轨迹。\n"
      << "配置示例见 config/blade_root_baseline.cfg。\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc == 2 && std::string(argv[1]) == "--help") {
      printUsage(argv[0]);
      return 0;
    }
    if (argc != 3 || std::string(argv[1]) != "--config") {
      printUsage(argv[0]);
      return 2;
    }

    auto config = surface_trajectory_planner::loadConfig(argv[2]);
    surface_trajectory_planner::SurfaceTrajectoryPlanner planner(
        std::move(config));
    planner.run();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "轨迹生成失败: " << error.what() << '\n';
    return 1;
  }
}
