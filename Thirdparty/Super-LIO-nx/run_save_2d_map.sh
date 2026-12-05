#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

usage() {
  cat <<'USAGE'
请明确选择二维地图保存模式：
  ./run_save_2d_map.sh superlio
      保存到：最新一次 map_superlio/<时间>/2d_grid.{pgm,yaml}

  ./run_save_2d_map.sh static
      保存到：最新一次 map_static/<时间>/2d_grid.{pgm,yaml}

  ./run_save_2d_map.sh pgo [PGO会话目录]
      根据 optimized_poses.txt 和 patches/ 生成二维栅格
      默认处理最新一次 map_pgo/<时间>/2d_grid.{pgm,yaml}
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
    latest_mode_dir="$(find "$SCRIPT_DIR/src/super_lio/map_superlio" \
      -mindepth 1 -maxdepth 1 -type d -regextype posix-extended \
      -regex '.*/[0-9]{8}_[0-9]{6}' -printf '%p\n' \
      2>/dev/null | sort | tail -n 1)"
    ;;
  static)
    latest_mode_dir="$(find "$SCRIPT_DIR/src/super_lio/map_static" \
      -mindepth 1 -maxdepth 1 -type d -regextype posix-extended \
      -regex '.*/[0-9]{8}_[0-9]{6}' -printf '%p\n' \
      2>/dev/null | sort | tail -n 1)"
    ;;
  pgo)
    if [[ -n "${1:-}" ]]; then
      latest_mode_dir="$(realpath "$1")"
      shift
    else
      latest_mode_dir="$(find "$SCRIPT_DIR/src/super_lio/map_pgo" \
        -mindepth 1 -maxdepth 1 -type d -regextype posix-extended \
        -regex '.*/[0-9]{8}_[0-9]{6}' -printf '%p\n' \
        2>/dev/null | sort | tail -n 1)"
    fi
    ;;
  *)
    printf '未知二维地图保存模式：%s\n\n' "$mode" >&2
    usage >&2
    exit 2
    ;;
esac

if [[ -z "$latest_mode_dir" ]]; then
  printf "没有找到 %s 建图会话。请先运行 ./run_mapping.sh %s。\n" \
    "$mode" "$mode" >&2
  exit 1
fi
output_path="$latest_mode_dir/2d_grid"
printf "二维地图输出目录：%s\n" "$latest_mode_dir"

cd "$SCRIPT_DIR"
source /opt/ros/humble/setup.bash
source install/setup.bash

if [[ "$mode" == "pgo" ]]; then
  exec python3 src/super_lio/scripts/generate_pgo_2d_map.py \
    "$latest_mode_dir" -o "$output_path" "$@"
fi
exec python3 src/super_lio/scripts/save_2d_map.py -f "$output_path" "$@"
