#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SESSION_DIR="$(realpath "${1:?usage: run_hba_postprocess.sh PGO_SESSION_DIR}")"
HBA_ROOT="${HBA_ROOT:-$(realpath "$SCRIPT_DIR/../hba_offline_validation" 2>/dev/null || true)}"
HBA_DIR="$SESSION_DIR/hba_candidate"
POSE_TOOL="$SCRIPT_DIR/src/super_lio/scripts/hba_postprocess.py"

LAYERS="${HBA_LAYERS:-3}"
THREADS="${HBA_THREADS:-8}"
LOCAL_VOXEL="${HBA_LOCAL_VOXEL:-2.5}"
GLOBAL_VOXEL="${HBA_GLOBAL_VOXEL:-4.0}"
DOWNSAMPLE="${HBA_DOWNSAMPLE:-0.1}"
MAP_LEAF="${HBA_MAP_LEAF:-0.2}"

for path in "$SESSION_DIR/optimized_poses.txt" "$SESSION_DIR/patches"; do
  if [[ ! -e "$path" ]]; then
    printf 'HBA 输入不存在：%s\n' "$path" >&2
    exit 1
  fi
done
if [[ -z "$HBA_ROOT" || ! -f "$HBA_ROOT/CMakeLists.txt" ]]; then
  printf '未找到 HBA 工具仓库。可通过 HBA_ROOT=/绝对路径 指定。\n' >&2
  exit 1
fi
if [[ -e "$HBA_DIR" ]]; then
  printf 'HBA 候选目录已存在，不会覆盖：%s\n' "$HBA_DIR" >&2
  printf '请先检查并自行保留或删除该目录。\n' >&2
  exit 1
fi

HBA_BUILD="$HBA_ROOT/build"
if [[ ! -x "$HBA_BUILD/hba_offline" ||
  ! -x "$HBA_BUILD/build_hba_map" ]]
then
  printf '正在构建 HBA 离线工具……\n'
  cmake -S "$HBA_ROOT" -B "$HBA_BUILD" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$HBA_BUILD" -j"$(nproc)"
fi
for command in python3; do
  if ! command -v "$command" >/dev/null; then
    printf '缺少命令：%s\n' "$command" >&2
    exit 1
  fi
done

mkdir "$HBA_DIR"
ln -s "$SESSION_DIR/patches" "$HBA_DIR/pcd"
python3 "$POSE_TOOL" prepare \
  "$SESSION_DIR/optimized_poses.txt" "$HBA_DIR/pose_initial.json"
cp "$HBA_DIR/pose_initial.json" "$HBA_DIR/pose.json"

printf '正在运行 HBA：layers=%s threads=%s local=%s global=%s downsample=%s\n' \
  "$LAYERS" "$THREADS" "$LOCAL_VOXEL" "$GLOBAL_VOXEL" "$DOWNSAMPLE"
hba_log="$(mktemp)"
if [[ -x /usr/bin/time ]]; then
  if ! /usr/bin/time -v "$HBA_BUILD/hba_offline" "$HBA_DIR" \
    "$LAYERS" 0 "$THREADS" "$LOCAL_VOXEL" "$GLOBAL_VOXEL" "$DOWNSAMPLE" \
    >"$hba_log" 2>&1
  then
    cat "$hba_log" >&2
    rm -f "$hba_log"
    exit 1
  fi
else
  if ! "$HBA_BUILD/hba_offline" "$HBA_DIR" \
    "$LAYERS" 0 "$THREADS" "$LOCAL_VOXEL" "$GLOBAL_VOXEL" "$DOWNSAMPLE" \
    >"$hba_log" 2>&1
  then
    cat "$hba_log" >&2
    rm -f "$hba_log"
    exit 1
  fi
fi
rm -f "$hba_log"
cp "$HBA_DIR/pose.json" "$HBA_DIR/pose_hba.json"
python3 "$POSE_TOOL" export \
  "$SESSION_DIR/optimized_poses.txt" "$HBA_DIR/pose_hba.json" \
  "$HBA_DIR/optimized_poses.txt"
python3 "$POSE_TOOL" compare \
  "$SESSION_DIR/optimized_poses.txt" "$HBA_DIR/pose_hba.json" \
  "$HBA_DIR/comparison.txt"

printf '正在生成带 intensity 的 HBA 地图……\n'
"$HBA_BUILD/build_hba_map" "$SESSION_DIR/patches" \
  "$HBA_DIR/optimized_poses.txt" "$HBA_DIR/hba_map.pcd" "$MAP_LEAF" \
  >/dev/null
rm -f "$HBA_DIR/pose.json" "$HBA_DIR/pose_initial.json" \
  "$HBA_DIR/pose_hba.json" "$HBA_DIR/pcd"

recommendation="$(awk -F= '$1 == "recommendation" {print $2}' "$HBA_DIR/comparison.txt")"
if [[ "$recommendation" == "keep_hba" ]]; then
  printf '\n质量检查通过，自动保留 HBA 结果。\n'
  printf 'PGO 地图：%s\n' "$SESSION_DIR/pgo_map.pcd"
  printf 'HBA 地图：%s\n' "$HBA_DIR/hba_map.pcd"
  printf '对比指标：%s\n' "$HBA_DIR/comparison.txt"
  exit 0
fi

printf '\n质量检查未通过或证据不足，自动继续使用 PGO。\n'
rm -rf -- "$HBA_DIR"
exit 3
