cmake_minimum_required(VERSION 3.10)
project(surface_fitting_adapter)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(SURFACE_FITTING_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../surface_fitting"
    CACHE PATH "surface_fitting 子模块路径")

find_package(PCL 1.14 REQUIRED COMPONENTS
  common
  features
  filters
  io
  kdtree
  search
  segmentation
  surface
)
find_package(VTK REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem system)

include_directories(
  include
  "${SURFACE_FITTING_ROOT}/include"
  ${PCL_INCLUDE_DIRS}
  ${VTK_INCLUDE_DIRS}
)
add_definitions(${PCL_DEFINITIONS})

add_library(surface_contact_project SHARED
  "${SURFACE_FITTING_ROOT}/src/nurbs.cpp"
  "${SURFACE_FITTING_ROOT}/src/invkin.cpp"
)
target_link_libraries(surface_contact_project
  ${PCL_LIBRARIES}
  ${VTK_LIBRARIES}
)

add_executable(blade_surface_fit
  src/interface_adapter.cpp
  src/cloud_preprocessor.cpp
  src/feature_extension.cpp
)
target_link_libraries(blade_surface_fit
  surface_contact_project
  ${PCL_LIBRARIES}
  ${VTK_LIBRARIES}
  Boost::filesystem
  Boost::system
)
