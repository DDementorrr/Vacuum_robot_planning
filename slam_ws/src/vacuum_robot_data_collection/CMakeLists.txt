cmake_minimum_required(VERSION 3.0.2)
project(vacuum_robot_data_collection)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  pcl_conversions
  roscpp
  sensor_msgs
  std_srvs
  std_msgs
)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(Boost REQUIRED COMPONENTS filesystem system)

catkin_package(CATKIN_DEPENDS pcl_conversions roscpp sensor_msgs std_srvs std_msgs)

include_directories(${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(registered_cloud_collector src/registered_cloud_collector.cpp)
target_link_libraries(registered_cloud_collector
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  Boost::filesystem
  Boost::system
)

install(TARGETS registered_cloud_collector
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
