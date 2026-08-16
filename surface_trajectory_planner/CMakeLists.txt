cmake_minimum_required(VERSION 3.10)
project(surface_trajectory_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(surface_trajectory_planner_lib
  src/trajectory_planner.cpp
)
target_include_directories(surface_trajectory_planner_lib PUBLIC include)
target_link_libraries(surface_trajectory_planner_lib PUBLIC Eigen3::Eigen)
target_compile_options(surface_trajectory_planner_lib PRIVATE -Wall -Wextra -Wpedantic)

add_executable(surface_trajectory_generate src/main.cpp)
target_link_libraries(surface_trajectory_generate PRIVATE surface_trajectory_planner_lib)

enable_testing()
add_test(
  NAME surface_trajectory_help
  COMMAND surface_trajectory_generate --help
)
