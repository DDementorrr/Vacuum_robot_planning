cmake_minimum_required(VERSION 3.0.2)
project(vacuum_robot_simulation)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  livox_laser_simulation
  livox_ros_driver2
  nav_msgs
  pcl_conversions
  pcl_ros
  roscpp
  sensor_msgs
  std_msgs
  std_srvs
)
find_package(gazebo REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io)
find_package(Boost REQUIRED COMPONENTS filesystem system)

catkin_package(CATKIN_DEPENDS
  geometry_msgs
  livox_laser_simulation
  livox_ros_driver2
  nav_msgs
  pcl_conversions
  pcl_ros
  roscpp
  sensor_msgs
  std_msgs
  std_srvs
)

include_directories(${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(mid360_message_adapter src/mid360_message_adapter.cpp)
add_dependencies(mid360_message_adapter ${catkin_EXPORTED_TARGETS})
target_link_libraries(mid360_message_adapter ${catkin_LIBRARIES})

add_executable(raw_cloud_collector src/raw_cloud_collector.cpp)
add_dependencies(raw_cloud_collector ${catkin_EXPORTED_TARGETS})
target_link_libraries(raw_cloud_collector
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  Boost::filesystem
  Boost::system
)

add_library(adhesion_force_plugin SHARED src/adhesion_force_plugin.cpp)
target_link_libraries(adhesion_force_plugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(surface_following_plugin SHARED src/surface_following_plugin.cpp)
target_link_libraries(surface_following_plugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(direct_kinematic_drive_plugin SHARED src/direct_kinematic_drive_plugin.cpp)
target_link_libraries(direct_kinematic_drive_plugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

install(TARGETS adhesion_force_plugin surface_following_plugin direct_kinematic_drive_plugin
  raw_cloud_collector mid360_message_adapter
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(PROGRAMS
  scripts/validate_surface_lio.py
  scripts/rover_surface_scan.py
  scripts/rover_wasd_control.py
  scripts/rover_direct_wasd.py
  scripts/rover_pose_scan.py
  scripts/validate_direct_motion.py
  scripts/validate_rover_motion.py
  scripts/validate_mid360_topics.py
  scripts/validate_phase2_pcd.py
  scripts/validate_surface_motion.py
  scripts/validate_kinematic_collection.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config launch models worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
