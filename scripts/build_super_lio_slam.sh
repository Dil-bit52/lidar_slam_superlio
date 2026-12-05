#!/usr/bin/env bash
# Build lidarslam + Super-LIO frontend in a single self-contained colcon workspace.
set -eo pipefail

usage() {
  cat <<'EOF' >&2
Usage:
  bash scripts/build_super_lio_slam.sh [options]

Options:
  --jobs <N>                  Parallel build jobs (sets CMAKE_BUILD_PARALLEL_LEVEL and --parallel-workers)
  --cmake-prefix-path <DIR>   Extra CMake prefix path (for example custom g2o prefix)
  --with-rko-lio              Also build rko_lio instead of ignoring it
  --build-testing             Build CTest/ament tests (-DBUILD_TESTING=ON; default: OFF)
  --test                      Run super_lio_unit_tests and launch config pytest checks after building
  -h, --help                  Show this help
EOF
}

fail() {
  echo "error: $*" >&2
  exit 2
}

require_value() {
  local option="$1"
  local value="${2:-}"
  if [[ -z "${value}" || "${value}" == -* ]]; then
    fail "option requires a value: ${option}"
  fi
  OPTION_VALUE="${value}"
}

JOBS=""
CMAKE_PREFIX_ARG=""
WITH_RKO_LIO=false
BUILD_TESTING=OFF
RUN_TESTS=false
OPTION_VALUE=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --jobs)
      require_value "$1" "${2:-}"
      JOBS="${OPTION_VALUE}"
      [[ "${JOBS}" =~ ^[1-9][0-9]*$ ]] || fail "--jobs must be a positive integer: ${JOBS}"
      shift 2
      ;;
    --cmake-prefix-path)
      require_value "$1" "${2:-}"
      CMAKE_PREFIX_ARG="${OPTION_VALUE}"
      shift 2
      ;;
    --with-rko-lio)
      WITH_RKO_LIO=true
      shift
      ;;
    --build-testing)
      BUILD_TESTING=ON
      shift
      ;;
    --test)
      RUN_TESTS=true
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      fail "unknown option: $1"
      ;;
  esac
done

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
USER_CMAKE_PREFIX_PATH="${CMAKE_PREFIX_PATH:-}"

_clean_path=""
IFS=':' read -r -a _path_entries <<< "${PATH}"
for _entry in "${_path_entries[@]}"; do
  [[ -n "${_entry}" ]] || continue
  [[ "${_entry}" == "${HOME}/.local/bin" ]] && continue
  [[ -n "${VIRTUAL_ENV:-}" && "${_entry}" == "${VIRTUAL_ENV}/bin" ]] && continue
  [[ -n "${CONDA_PREFIX:-}" && "${_entry}" == "${CONDA_PREFIX}/bin" ]] && continue
  _clean_path="${_clean_path:+${_clean_path}:}${_entry}"
done
export PATH="${_clean_path}"

unset PYTHONHOME VIRTUAL_ENV CONDA_PREFIX CONDA_DEFAULT_ENV
export PYTHONNOUSERSITE=1

if ! command -v ros2 >/dev/null 2>&1; then
  unset PYTHONPATH
  for candidate in "${ROS_DISTRO:-}" humble jazzy; do
    if [[ -n "${candidate}" && -f "/opt/ros/${candidate}/setup.bash" ]]; then
      # shellcheck source=/dev/null
      source "/opt/ros/${candidate}/setup.bash"
      break
    fi
  done
elif [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  unset PYTHONPATH
  # shellcheck source=/dev/null
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
fi

command -v ros2 >/dev/null 2>&1 || fail "ros2 not found; source a ROS 2 setup.bash first"
command -v colcon >/dev/null 2>&1 || fail "colcon not found; install python3-colcon-common-extensions"

cd "${REPO_ROOT}"

COLCON_CMD=(
  colcon build
  --symlink-install
  --packages-up-to lidarslam super_lio
)

if [[ "${WITH_RKO_LIO}" == false ]]; then
  COLCON_CMD+=(--packages-ignore rko_lio)
fi

if [[ -n "${JOBS}" ]]; then
  export CMAKE_BUILD_PARALLEL_LEVEL="${JOBS}"
  COLCON_CMD+=(--parallel-workers "${JOBS}")
fi

CMAKE_ARGS=(
  -DCMAKE_BUILD_TYPE=Release
  "-DBUILD_TESTING=${BUILD_TESTING}"
)

if [[ -n "${CMAKE_PREFIX_ARG}" ]]; then
  CMAKE_PREFIX_SEMI="${CMAKE_PREFIX_ARG//:/;}"
  RPATH_LIST=""
  IFS=';' read -r -a _prefix_parts <<< "${CMAKE_PREFIX_SEMI}"
  for _p in "${_prefix_parts[@]}"; do
    [[ -n "${_p}" ]] || continue
    if [[ -n "${RPATH_LIST}" ]]; then
      RPATH_LIST="${RPATH_LIST};${_p}/lib"
    else
      RPATH_LIST="${_p}/lib"
    fi
  done
  CMAKE_ARGS+=(
    "-DCMAKE_PREFIX_PATH=${CMAKE_PREFIX_SEMI}"
    "-DCMAKE_INSTALL_RPATH=${RPATH_LIST}"
    -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON
  )
elif [[ -n "${USER_CMAKE_PREFIX_PATH}" ]]; then
  CMAKE_PREFIX_SEMI="${USER_CMAKE_PREFIX_PATH//:/;}"
  CMAKE_ARGS+=(
    "-DCMAKE_PREFIX_PATH=${CMAKE_PREFIX_SEMI}"
    -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON
  )
fi

"${COLCON_CMD[@]}" --cmake-args "${CMAKE_ARGS[@]}"

if [[ "${RUN_TESTS}" == true ]]; then
  # shellcheck source=/dev/null
  source "${REPO_ROOT}/install/setup.bash"
  ros2 run super_lio super_lio_unit_tests
  PYTHONNOUSERSITE=1 python3 -m pytest \
    "${REPO_ROOT}/lidarslam/test/test_super_lio_launch_config.py" \
    "${REPO_ROOT}/lidarslam/test/test_rko_lio_launch_config.py"
fi
