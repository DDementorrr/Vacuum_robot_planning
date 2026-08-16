#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${ROOT_DIR}/surface_trajectory_planner/build"
BUILD_JOBS="${BUILD_JOBS:-2}"

cmake -S "${ROOT_DIR}/surface_trajectory_planner" \
  -B "${BUILD_DIR}" \
  -DCMAKE_BUILD_TYPE=Release
cmake --build "${BUILD_DIR}" -j"${BUILD_JOBS}"

printf '曲面轨迹规划器构建完成: %s\n' "${BUILD_DIR}/surface_trajectory_generate"
