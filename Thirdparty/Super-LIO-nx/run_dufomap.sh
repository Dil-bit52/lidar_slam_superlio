#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DUFOMAP_ROOT="${DUFOMAP_ROOT:-$SCRIPT_DIR/../dufomap-nx}"
DUFOMAP_BIN="$DUFOMAP_ROOT/build/dufomap_pgo"
PGO_ROOT="$SCRIPT_DIR/src/super_lio/map_pgo"

usage() {
  cat <<'USAGE'
用法：
  ./run_dufomap.sh [PGO会话目录] [--pose-file 位姿文件] [DUFOMap参数...]

不指定会话目录时，默认处理最新的 map_pgo/<时间>/ 会话。
默认使用会话根目录的 optimized_poses.txt；`--pose-file` 可指定最终 HBA 位姿。
输出文件始终保存为：<PGO会话目录>/dufomap_cleaned.pcd

示例：
  ./run_dufomap.sh
  ./run_dufomap.sh src/super_lio/map_pgo/20260811_143825
  ./run_dufomap.sh src/super_lio/map_pgo/20260811_143825 \
    --pose-file src/super_lio/map_pgo/20260811_143825/hba_candidate/optimized_poses.txt
  ./run_dufomap.sh src/super_lio/map_pgo/20260811_143825 --overwrite
USAGE
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

if [[ -n "${1:-}" && "${1:-}" != --* ]]; then
  session_dir="$(realpath "$1")"
  shift
else
  session_dir="$(find "$PGO_ROOT" \
    -mindepth 1 -maxdepth 1 -type d -regextype posix-extended \
    -regex '.*/[0-9]{8}_[0-9]{6}' -printf '%p\n' \
    2>/dev/null | sort | tail -n 1)"
fi

if [[ -z "$session_dir" || ! -d "$session_dir" ]]; then
  printf '没有找到 PGO 会话目录。\n' >&2
  exit 1
fi

pose_file="$session_dir/optimized_poses.txt"
forwarded_arguments=()
while (( $# > 0 )); do
  case "$1" in
    --pose-file)
      if (( $# < 2 )); then
        printf '缺少 --pose-file 参数值。\n' >&2
        exit 2
      fi
      pose_file="$(realpath "$2")"
      shift 2
      ;;
    --output)
      printf '输出路径由包装脚本固定为会话根目录的 dufomap_cleaned.pcd。\n' >&2
      exit 2
      ;;
    *)
      forwarded_arguments+=("$1")
      shift
      ;;
  esac
done
if [[ ! -f "$pose_file" ]]; then
  printf '位姿文件不存在：%s\n' "$pose_file" >&2
  exit 1
fi
if [[ ! -d "$session_dir/patches" ]]; then
  printf '分片目录不存在：%s\n' "$session_dir/patches" >&2
  exit 1
fi
if [[ ! -x "$DUFOMAP_BIN" ]]; then
  if [[ ! -f "$DUFOMAP_ROOT/CMakeLists.txt" ]]; then
    printf '未找到 DUFOMap 工具仓库：%s\n' "$DUFOMAP_ROOT" >&2
    printf '可通过 DUFOMAP_ROOT=/绝对路径 指定。\n' >&2
    exit 1
  fi
  printf '正在构建 DUFOMap 工具……\n'
  cmake -S "$DUFOMAP_ROOT" -B "$DUFOMAP_ROOT/build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$DUFOMAP_ROOT/build" -j"$(nproc)"
fi

printf 'PGO 会话：%s\n' "$session_dir"
printf 'DUFOMap 位姿：%s\n' "$pose_file"

run_directory="$session_dir"
temporary_input=""
if [[ "$pose_file" != "$session_dir/optimized_poses.txt" ]]; then
  temporary_input="$(mktemp -d "$session_dir/.dufomap_input.XXXXXX")"
  trap 'rm -rf -- "$temporary_input"' EXIT
  ln -s "$pose_file" "$temporary_input/optimized_poses.txt"
  ln -s "$session_dir/patches" "$temporary_input/patches"
  run_directory="$temporary_input"
fi

"$DUFOMAP_BIN" "$run_directory" \
  --output "$session_dir/dufomap_cleaned.pcd" \
  "${forwarded_arguments[@]}"
