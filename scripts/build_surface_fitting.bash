#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_JOBS="${BUILD_JOBS:-2}"
PCL_TAG="${PCL_TAG:-pcl-1.14.0}"
PCL_SOURCE="${PCL_SOURCE:-${HOME}/.cache/vacuum_robot_pcl-1.14-src}"
PCL_BUILD="${PCL_BUILD:-${HOME}/.cache/vacuum_robot_pcl-1.14-build}"
PCL_PREFIX="${PCL_PREFIX:-${HOME}/.local/vacuum_robot/pcl-1.14}"
SURFACE_BUILD="${PROJECT_ROOT}/surface_fitting_adapter/build"

if ! git -C "${PROJECT_ROOT}/surface_fitting" rev-parse --git-dir >/dev/null 2>&1; then
  echo "surface_fitting 子模块未初始化" >&2
  echo "请执行: git submodule update --init surface_fitting" >&2
  exit 1
fi

if [[ ! -f "${PCL_PREFIX}/include/pcl-1.14/pcl/surface/on_nurbs/fitting_surface_tdm.h" ]]; then
  if [[ ! -d "${PCL_SOURCE}/.git" ]]; then
    git clone --depth 1 --branch "${PCL_TAG}" \
      https://github.com/PointCloudLibrary/pcl.git "${PCL_SOURCE}"
  fi
  cmake -S "${PCL_SOURCE}" -B "${PCL_BUILD}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="${PCL_PREFIX}" \
    -DBUILD_surface_on_nurbs=ON \
    -DBUILD_apps=OFF \
    -DBUILD_tools=OFF \
    -DBUILD_examples=OFF \
    -DBUILD_global_tests=OFF \
    -DBUILD_visualization=OFF \
    -DBUILD_outofcore=OFF \
    -DBUILD_people=OFF \
    -DBUILD_recognition=OFF \
    -DBUILD_tracking=OFF \
    -DBUILD_stereo=OFF \
    -DBUILD_simulation=OFF \
    -DWITH_OPENNI=OFF \
    -DWITH_OPENNI2=OFF \
    -DWITH_VTK=ON
  cmake --build "${PCL_BUILD}" -j"${BUILD_JOBS}"
  cmake --install "${PCL_BUILD}"
fi

cmake -S "${PROJECT_ROOT}/surface_fitting_adapter" -B "${SURFACE_BUILD}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DPCL_DIR="${PCL_PREFIX}/share/pcl-1.14"
cmake --build "${SURFACE_BUILD}" -j"${BUILD_JOBS}"

echo "surface_fitting 构建完成: ${SURFACE_BUILD}/blade_surface_fit"
