#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

usage() {
  cat <<'USAGE'
请明确选择建图模式：
  ./run_mapping.sh superlio [ROS2 launch 参数...]
      纯 Super-LIO 建图
      输出目录：src/super_lio/map_superlio/<YYYYMMDD_HHMMSS>/

  ./run_mapping.sh pgo [--record-bag] [ROS2 launch 参数...]
      Super-LIO + PGO 建图
      输出目录：src/super_lio/map_pgo/<YYYYMMDD_HHMMSS>/
      Ctrl+C 退出时先保存后端数据，再尝试生成 PGO 优化地图
      保存完成后自动运行离线 HBA、按质量门选择 PGO/HBA，并生成二维栅格
      --record-bag：同时录制 /IMU /rslidar_points /lio/odom /tf /tf_static（默认关闭）
                    输出到项目上一级 bags/<YYYYMMDD_HHMMSS>/

  ./run_mapping.sh static [ROS2 launch 参数...]
      Super-LIO + M-detector 动态点过滤建图
      输出目录：src/super_lio/map_static/<YYYYMMDD_HHMMSS>/

  ./run_mapping.sh save
      主动保存 static 模式的当前 3D 地图

  ./run_mapping.sh merge superlio [输出 PCD] [体素大小]
  ./run_mapping.sh merge static [输出 PCD] [体素大小]
  ./run_mapping.sh merge pgo [输出 PCD] [体素大小]
      合并所选模式最新会话中的 Super-LIO 前端 PCD/scans_*.pcd
      static：不是 M-detector 过滤后的 static_map.pcd
      pgo：不是 patches，也不会重新执行位姿图优化
      默认输出：同次会话下 merged_<模式>_map_<时间>.pcd
      默认体素大小：0.25 米
USAGE
}

mode="${1:-}"
if [[ -z "$mode" ]]; then
  usage
  exit 0
fi
shift

record_bag=0
if [[ "$mode" == "pgo" && "${1:-}" == "--record-bag" ]]; then
  record_bag=1
  shift
fi

case "$mode" in
  superlio)
    launch_package=super_lio
    launch_file=Lidar_points.py
    run_timestamp="$(date +%Y%m%d_%H%M%S)"
    output_root="$SCRIPT_DIR/src/super_lio/map_superlio/$run_timestamp"
    mkdir -p "$output_root/PCD"
    set -- \
      "map_save_directory:=map_superlio/$run_timestamp" \
      "grid_map_path:=$output_root/2d_grid" \
      "$@"
    ;;
  pgo)
    launch_package=pgo
    launch_file=super_lio_pgo.launch.py
    run_timestamp="$(date +%Y%m%d_%H%M%S)"
    output_root="$SCRIPT_DIR/src/super_lio/map_pgo/$run_timestamp"
    mkdir -p "$output_root/PCD"
    set -- \
      "super_lio_save_directory:=map_pgo/$run_timestamp" \
      "pgo_save_directory:=$output_root" \
      "$@"
    ;;
  static)
    launch_package=super_lio
    launch_file=m20_static_map.launch.py
    run_timestamp="$(date +%Y%m%d_%H%M%S)"
    output_root="$SCRIPT_DIR/src/super_lio/map_static/$run_timestamp"
    mkdir -p "$output_root/PCD"
    set -- \
      "output_path:=$output_root/static_map.pcd" \
      "grid_map_path:=$output_root/2d_grid" \
      "map_save_directory:=map_static/$run_timestamp" \
      "$@"
    source "$SCRIPT_DIR/../M-detector/install/setup.bash"
    ;;
  save)
    source /opt/ros/humble/setup.bash
    source "$SCRIPT_DIR/../M-detector/install/setup.bash"
    if ! timeout 5 ros2 service type /super_lio_static_map/save_map | grep -qx 'std_srvs/srv/Trigger'; then
      printf "静态地图保存服务未运行，请先启动 static 建图。\n" >&2
      exit 1
    fi
    response="$(timeout 600 ros2 service call \
      /super_lio_static_map/save_map std_srvs/srv/Trigger "{}")"
    printf "%s\n" "$response"
    if [[ "$response" != *"success=True"* && "$response" != *"success: true"* ]]; then
      printf "静态地图保存失败。\n" >&2
      exit 1
    fi
    exit 0
    ;;
  merge)
    merge_mode="${1:-}"
    case "$merge_mode" in
      superlio)
        mode_root="$SCRIPT_DIR/src/super_lio/map_superlio"
        ;;
      static)
        mode_root="$SCRIPT_DIR/src/super_lio/map_static"
        ;;
      pgo)
        mode_root="$SCRIPT_DIR/src/super_lio/map_pgo"
        ;;
      *)
        printf "请指定合并模式：superlio、static 或 pgo。\n\n" >&2
        usage >&2
        exit 2
        ;;
    esac

    latest_session_dir="$(find "$mode_root" \
      -mindepth 1 -maxdepth 1 -type d -regextype posix-extended \
      -regex '.*/[0-9]{8}_[0-9]{6}' -printf '%p\n' \
      2>/dev/null | sort | tail -n 1)"
    if [[ -z "$latest_session_dir" ]]; then
      printf "没有找到 %s 建图会话：%s\n" "$merge_mode" "$mode_root" >&2
      exit 1
    fi
    fragment_dir="$latest_session_dir/PCD"
    output_path="${2:-$latest_session_dir/merged_${merge_mode}_map_$(date +%Y%m%d_%H%M%S).pcd}"
    leaf_size="${3:-0.25}"

    if [[ ! -d "$fragment_dir" ]]; then
      printf "分片目录不存在：%s\n" "$fragment_dir" >&2
      exit 1
    fi
    fragment_dir="$(realpath "$fragment_dir")"
    if [[ ! "$leaf_size" =~ ^([0-9]+([.][0-9]*)?|[.][0-9]+)$ ]] ||
       [[ "$leaf_size" =~ ^0*([.]0*)?$ ]]; then
      printf "体素大小必须是正数：%s\n" "$leaf_size" >&2
      exit 2
    fi
    case "$merge_mode" in
      superlio)
        active_pattern='[/]super_lio_node([[:space:]]|$)'
        ;;
      static)
        active_pattern='[/]super_lio_static_offline([[:space:]]|$)'
        ;;
      pgo)
        active_pattern='[/](super_lio_node|pgo_node)([[:space:]]|$)'
        ;;
    esac
    if pgrep -f "$active_pattern" >/dev/null; then
      printf "%s 建图节点仍在运行；请先正常退出，再离线合并分片。\n" \
        "$merge_mode" >&2
      exit 1
    fi

    mapfile -d '' fragments < <(
      find "$fragment_dir" -maxdepth 1 -type f -name 'scans_*.pcd' -print0 | sort -zV
    )
    if (( ${#fragments[@]} == 0 )); then
      printf "没有找到 scans_N.pcd：%s\n" "$fragment_dir" >&2
      exit 1
    fi

    output_dir="$(dirname "$output_path")"
    output_name="$(basename "$output_path")"
    if [[ "$output_name" != *.pcd ]]; then
      printf "输出文件必须以 .pcd 结尾：%s\n" "$output_path" >&2
      exit 2
    fi
    mkdir -p "$output_dir"
    if [[ -e "$output_path" ]]; then
      printf "输出文件已存在，不会覆盖：%s\n" "$output_path" >&2
      exit 1
    fi

    work_dir="$(mktemp -d "$output_dir/.merge_pcd.XXXXXX")"
    trap 'rm -rf -- "$work_dir"' EXIT
    printf "正在合并 %d 个分片……\n" "${#fragments[@]}"
    (
      cd "$work_dir"
      pcl_concatenate_points_pcd "${fragments[@]}"
      pcl_voxel_grid output.pcd filtered.pcd -leaf "$leaf_size,$leaf_size,$leaf_size"
    )
    if [[ ! -s "$work_dir/filtered.pcd" ]]; then
      printf "合并结果为空，未生成地图。\n" >&2
      exit 1
    fi
    mv -- "$work_dir/filtered.pcd" "$output_path"
    printf "离线恢复完成：%s\n" "$output_path"
    exit 0
    ;;
  *)
    printf '未知建图模式：%s\n\n' "$mode" >&2
    usage >&2
    exit 2
    ;;
esac

cd "$SCRIPT_DIR"
source /opt/ros/humble/setup.bash
source install/setup.bash

if [[ "$mode" != "pgo" ]]; then
  printf "本次地图输出目录：%s\n" "$output_root"
  exec ros2 launch "$launch_package" "$launch_file" "$@"
fi

printf "PGO 本次地图输出目录：%s\n" "$output_root"
bag_pid=""
if (( record_bag )); then
  bag_root="${BAG_ROOT:-$(dirname "$SCRIPT_DIR")/bags}"
  bag_output="$bag_root/$run_timestamp"
  mkdir -p "$bag_root"
  printf "同步录包目录：%s\n" "$bag_output"
  setsid taskset -c 4,5,6,7 ros2 bag record -o "$bag_output" /IMU /rslidar_points /lio/odom /tf /tf_static &
  bag_pid=$!
fi
setsid ros2 launch "$launch_package" "$launch_file" "$@" &
launch_pid=$!
shutdown_requested=0
postprocess_requested=0

run_pgo_postprocess() {
  local final_session="$output_root"
  local hba_candidate="$output_root/hba_candidate"
  if [[ ! -f "$output_root/optimized_poses.txt" || ! -d "$output_root/patches" ]]; then
    printf "缺少 optimized_poses.txt 或 patches/，无法运行 HBA 与二维栅格。\n" >&2
    return 1
  fi

  printf "正在自动运行 HBA 并评估结果……\n"
  rm -rf -- "$hba_candidate"
  set +e
  "$SCRIPT_DIR/run_hba_postprocess.sh" "$output_root"
  hba_status=$?
  set -e
  case "$hba_status" in
    0)
      final_session="$hba_candidate"
      printf "HBA 质量门通过，最终选择 HBA。\n"
      ;;
    3)
      printf "HBA 质量门未通过，最终选择 PGO。\n"
      ;;
    *)
      rm -rf -- "$hba_candidate"
      printf "HBA 后处理失败，自动回退到 PGO。\n" >&2
      ;;
  esac

  printf "正在根据最终选中的位姿生成二维栅格地图……\n"
  if [[ "$final_session" == "$hba_candidate" ]]; then
    python3 "$SCRIPT_DIR/src/super_lio/scripts/generate_pgo_2d_map.py" \
      "$hba_candidate" --patch-dir "$output_root/patches" \
      -o "$output_root/2d_grid"
  else
    "$SCRIPT_DIR/run_save_2d_map.sh" pgo "$output_root"
  fi
}

save_pgo_map() {
  trap - INT TERM
  shutdown_requested=1
  if [[ -n "$bag_pid" ]]; then
    printf "\n正在完成 rosbag 写盘……\n"
    kill -INT -- "-$bag_pid" 2>/dev/null || true
    wait "$bag_pid" 2>/dev/null || true
    bag_pid=""
  fi
  printf "\n正在保存 PGO 优化数据……\n"
  if timeout 5 ros2 service type /pgo/save_map | grep -qx 'std_srvs/srv/Trigger'; then
    response="$(timeout 3600 ros2 service call \
      /pgo/save_map std_srvs/srv/Trigger "{}" || true)"
    printf "%s\n" "$response"
    if [[ "$response" != *"success=True"* && "$response" != *"success: true"* ]]; then
      printf "最终 PGO 地图生成失败；请检查 optimized_poses.txt、patches/ 和前端分片。\n" >&2
    else
      postprocess_requested=1
    fi
  else
    printf "PGO 保存服务不可用；可能尚未产生关键帧或节点已退出。\n" >&2
  fi
  kill -INT -- "-$launch_pid" 2>/dev/null || true
}

trap save_pgo_map INT TERM
set +e
wait "$launch_pid"
launch_status=$?
if (( shutdown_requested )); then
  wait "$launch_pid"
  launch_status=0
fi
set -e
if [[ -n "$bag_pid" ]]; then
  printf "建图节点已退出，正在完成 rosbag 写盘……\n"
  kill -INT -- "-$bag_pid" 2>/dev/null || true
  wait "$bag_pid" 2>/dev/null || true
  bag_pid=""
fi
trap - INT TERM
if (( postprocess_requested )); then
  run_pgo_postprocess
fi
printf "地图输出完成：%s\n" "$output_root"
exit "$launch_status"
