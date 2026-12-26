#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="${WS_DIR:-${SCRIPT_DIR}}"

PROFILE="${PROFILE:-full}"                # full|runtime|nav|scheduler|chassis|sim|mapping
CLEAN_ON_ARCH_CHANGE="${CLEAN_ON_ARCH_CHANGE:-1}"
CLEAN_ON_PATH_CHANGE="${CLEAN_ON_PATH_CHANGE:-1}"
CATKIN_EXTRA_CMAKE_ARGS=()

WS_DIR="$(cd "${WS_DIR}" && pwd -P)"

HOST_ARCH="$(uname -m)"
HOST_OS="$(uname -s)"

if [[ "${HOST_OS}" != "Linux" ]]; then
  echo "[ERROR] Only Linux is supported by this script. Current: ${HOST_OS}"
  exit 1
fi

case "${HOST_ARCH}" in
  x86_64) ARCH_TAG="x86_64" ;;
  aarch64|arm64) ARCH_TAG="aarch64" ;;
  *)
    echo "[ERROR] Unsupported architecture: ${HOST_ARCH}. Expected x86_64 or aarch64."
    exit 1
    ;;
esac

if [[ -z "${CATKIN_JOBS:-}" ]]; then
  if [[ "${ARCH_TAG}" == "aarch64" ]]; then
    CATKIN_JOBS=2
    CATKIN_LOAD=2
  else
    CATKIN_JOBS="$(nproc)"
    CATKIN_LOAD="$(nproc)"
  fi
else
  CATKIN_LOAD="${CATKIN_LOAD:-${CATKIN_JOBS}}"
fi

echo "[INFO] workspace: ${WS_DIR}"
echo "[INFO] host arch: ${HOST_ARCH} -> ${ARCH_TAG}"
echo "[INFO] profile: ${PROFILE}"
echo "[INFO] catkin jobs: -j${CATKIN_JOBS} -l${CATKIN_LOAD}"

BUILD_CACHE="${WS_DIR}/build/CMakeCache.txt"

backup_catkin_spaces() {
  local reason_tag="$1"
  local timestamp
  timestamp="$(date +%Y%m%d_%H%M%S)"
  for directory in build devel install; do
    local source_path="${WS_DIR}/${directory}"
    local backup_path="${WS_DIR}/${directory}.bak.${reason_tag}.${timestamp}"
    if [[ -e "${source_path}" ]]; then
      mv "${source_path}" "${backup_path}"
      echo "[INFO] moved ${directory} -> $(basename "${backup_path}")"
    fi
  done
}

if [[ -f "${BUILD_CACHE}" ]]; then
  EXPECTED_SOURCE="$(cd "${WS_DIR}/src" && pwd -P)"
  PREV_SOURCE="$(grep -E '^CMAKE_HOME_DIRECTORY:INTERNAL=' "${BUILD_CACHE}" | sed 's/^[^=]*=//' || true)"
  if [[ -n "${PREV_SOURCE}" && "${PREV_SOURCE}" != "${EXPECTED_SOURCE}" ]]; then
    if [[ "${CLEAN_ON_PATH_CHANGE}" == "1" ]]; then
      echo "[WARN] build cache source path mismatch:"
      echo "[WARN]   cached:  ${PREV_SOURCE}"
      echo "[WARN]   current: ${EXPECTED_SOURCE}"
      backup_catkin_spaces "path-mismatch"
    else
      echo "[ERROR] build cache was created from another workspace: ${PREV_SOURCE}"
      echo "[ERROR] set CLEAN_ON_PATH_CHANGE=1 or move build/devel/install aside."
      exit 1
    fi
  fi
fi

if [[ -f "${BUILD_CACHE}" ]]; then
  PREV_ARCH="$(grep -E '^CMAKE_SYSTEM_PROCESSOR:INTERNAL=' "${BUILD_CACHE}" | sed 's/.*=//' || true)"
  if [[ -n "${PREV_ARCH}" && "${PREV_ARCH}" != "${HOST_ARCH}" && "${PREV_ARCH}" != "${ARCH_TAG}" ]]; then
    if [[ "${CLEAN_ON_ARCH_CHANGE}" == "1" ]]; then
      echo "[WARN] build cache architecture mismatch: ${PREV_ARCH} -> ${HOST_ARCH}"
      backup_catkin_spaces "arch-${PREV_ARCH}"
    else
      echo "[ERROR] build cache architecture mismatch: ${PREV_ARCH} -> ${HOST_ARCH}"
      echo "[ERROR] set CLEAN_ON_ARCH_CHANGE=1 or manually clean build/devel/install."
      exit 1
    fi
  fi
fi

run_catkin_with_deps() {
  echo
  echo "[INFO] building packages with dependencies: $*"
  (
    cd "${WS_DIR}"
    set +u
    source /opt/ros/noetic/setup.bash
    set -u
    catkin_make --only-pkg-with-deps "$@" -j"${CATKIN_JOBS}" -l"${CATKIN_LOAD}" \
      "${CATKIN_EXTRA_CMAKE_ARGS[@]}"
  )
}

prepare_livox_ros1() {
  bash "${WS_DIR}/scripts/build_livox_ros1.sh"
  CATKIN_EXTRA_CMAKE_ARGS=(
    -DROS_EDITION=ROS1
    "-DLIVOX_LIDAR_SDK_LIBRARY=${WS_DIR}/../temp/grinder_sim_livox/sdk/sdk_core/liblivox_lidar_sdk_static.a"
    "-DCMAKE_CXX_FLAGS=-I${WS_DIR}/src/drivers/ws_livox/src/Livox_SDK2/include"
  )
}

# Keep each profile in a single dependency closure. A subsequent whitelist
# must not silently replace an earlier one in the same build.
nav_pkgs=(
  move_base carrot_planner clear_costmap_recovery rotate_recovery navfn
  global_planner dwa_local_planner map_server teb_local_planner
  regulated_pure_pursuit_controller teb_local_planner_tutorials
)
runtime_pkgs=(grinder_chassis_driver grinder_scheduler super_lio livox_ros_driver2)
mapping_pkgs=(super_lio super_lio_loop cloud_to_occupancy_grid)

case "${PROFILE}" in
  full)
    prepare_livox_ros1
    CATKIN_EXTRA_CMAKE_ARGS+=(-DSUPER_LIO_REQUIRE_INDUSTRIAL_BACKEND=ON)
    run_catkin_with_deps "${runtime_pkgs[@]}" super_lio_loop cloud_to_occupancy_grid "${nav_pkgs[@]}"
    ;;
  runtime|scheduler)
    prepare_livox_ros1
    run_catkin_with_deps "${runtime_pkgs[@]}"
    ;;
  nav)
    run_catkin_with_deps "${nav_pkgs[@]}"
    ;;
  chassis)
    run_catkin_with_deps grinder_chassis_driver
    ;;
  sim)
    prepare_livox_ros1
    run_catkin_with_deps \
      grinder_gazebo \
      grinder_scheduler \
      super_lio \
      cloud_to_occupancy_grid \
      move_base \
      carrot_planner \
      regulated_pure_pursuit_controller
    ;;
  mapping)
    prepare_livox_ros1
    CATKIN_EXTRA_CMAKE_ARGS+=(-DSUPER_LIO_REQUIRE_INDUSTRIAL_BACKEND=ON)
    run_catkin_with_deps "${mapping_pkgs[@]}"
    ;;
  *)
    echo "[ERROR] unknown PROFILE=${PROFILE}"
    echo "[ERROR] valid values: full|runtime|nav|scheduler|chassis|sim|mapping"
    exit 1
    ;;
esac

echo
echo "[INFO] build finished for profile=${PROFILE} arch=${ARCH_TAG}"
echo "[INFO] source ${WS_DIR}/devel/setup.bash before running nodes."
