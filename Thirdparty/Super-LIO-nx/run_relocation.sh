#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

usage() {
  cat <<'USAGE'
请明确选择重定位模式：
  ./run_relocation.sh superlio [ROS2 launch 参数...]
      纯 Super-LIO 重定位

  ./run_relocation.sh bbs [ROS2 launch 参数...]
      Super-LIO + 3D-BBS 全局重定位
      地图目录：相邻的 ../map_relocation/
USAGE
}

mode="${1:-}"
if [[ -z "$mode" ]]; then
  usage
  exit 0
fi
shift

case "$mode" in
  superlio)
    launch_file=relocation.py
    ;;
  bbs)
    launch_file=relocation_3d_bbs.py
    source "$SCRIPT_DIR/../3d_bbs/ros2_test/install/setup.bash"
    ;;
  *)
    printf '未知重定位模式：%s\n\n' "$mode" >&2
    usage >&2
    exit 2
    ;;
esac

cd "$SCRIPT_DIR"
source /opt/ros/humble/setup.bash
source install/setup.bash

exec ros2 launch super_lio "$launch_file" "$@"
