# lidar_slam 前端替换为 Super-LIO 的工程实施方案

本方案面向目标仓库 `/home/di/lidar_slam-develop`（本地版本 `0.13.0`，上游快照 `db2d896e`，本地 RKO-LIO 提交 `07161495`）与桌面端 [Super-LIO-nx](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx)，提供一份可直接落地的分阶段实施设计。

整体策略采用**外部进程解耦、先 Portal 后 NCLT、先离线配对 MCAP 验证再接在线与日常入口**的推进路径：先修复 Super-LIO 扫描末端 IMU 漏积分并统一 Portal 车体系过滤口径，产出严格同戳的“车体位姿＋雷达系去畸变点云”配对 MCAP，优先在静止起步的 Portal 受控双访数据上跑通单次成图、长期地图库更新与跨前端兼容验收；随后补齐运动起步初始化与 NCLT 字段解析，用同一套已通过几何核验的接口验证 NCLT 真实传感器数据；最后完善 ROS 2 在线封装并分步切换日常入口。

参考基线：[上游仓库](https://github.com/rsasaki0109/lidar_slam) · [本机版本记录](file:///home/di/lidar_slam_reproduction/environment/source_version.json) · [桌面版 Super-LIO](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx)

---

## 一、`lidar_slam` 建图与地图更新核心链路

`lidar_slam` 采用“前端里程计＋共享无 ROS 图优化后端＋长期地图库 `Store`”三层架构，并同时提供 ROS 2 节点与无 ROS `lidarslam_core` Python 两条运行轨。两条运行轨在底层复用同一套 C++ 无 ROS 后端管线（`OfflinePipeline`、`BackendCore`、`map_export`、`map_store`），保证了单次离线建图、在线 ROS 2 节点与长期地图更新在子图、回环及位姿图优化上的一致性。

```mermaid
flowchart TD
    RAW["原始传感器包或实时流（LiDAR / IMU / 可选 GNSS）"] --> FE_SUPER["Super-LIO 前端（在线节点或离线导出器）"]
    FE_SUPER -->|"同戳配对：odom_lidar + deskewed_scan"| ROS_BE["ROS 2 图后端：graph_slam_ros_adapter"]
    FE_SUPER -->|"配对 MCAP（兼容 /rko_lio/* 话题）"| PY_LIVE["无 ROS Python：lidarslam.live（外部帧入口）"]

    ROS_BE -->|"/map_save 导出"| BUNDLE["单会话 Autoware 地图包"]
    PY_LIVE -->|"BackendPipeline"| OFF_BE["共享无 ROS 后端：OfflinePipeline / BackendCore"]
    OFF_BE --> BUNDLE
    OFF_BE -->|"submaps.bin + pose_graph.g2o"| STORE["长期地图库 Store（store.json / sessions / edits / export）"]

    PY_LIVE -->|"每帧雷达系点云与位姿"| KW["KeyframeWindows（关键帧前后 1 s 窗口）"]
    KW --> RELOC["StartupRelocalization（首访建窗，复访双确认锚定）"]
    PY_LIVE -->|"同戳帧与对应位姿"| CHG["MapChanges（真实雷达原点射线追踪与新点过滤）"]
    RELOC -->|"store_from_session"| HCHK["height_check（倾斜校正 / 沿程高度剖面 / P95 拒收）"]
    HCHK -->|"校正后位姿"| CHG
    HCHK -->|"原子提交"| STORE
    CHG -->|"map_change_evidence.npz"| STORE
    STORE -->|"map_store::exportBundle 叠加掩码与人工编辑"| EXP_STORE["多会话更新后 Autoware 地图包"]
```

| 地图或状态层次 | 何时更新 | 职责与替换边界 |
|---|---|---|
| 前端局部配准地图 | 每次扫描完成配准后 | 为下一帧提供局部近邻。替换前端时，RKO-LIO 的 `VoxelHashMap` 整体切换为 Super-LIO 的 `OctVoxMap`。 |
| 单会话子图与位姿图 | 位移达关键帧间距时新增子图；接受回环或保存时优化全图 | 保存局部子图与位姿，通过“优化后子图位姿 × 原局部点云”全局重排地图，前端替换后完全复用。 |
| 长期地图库 `Store` | 首访建库；复访完成重定位、高度校验与变化追踪后原子提交并重导出 | 保存不可变原始会话、跨会话坐标关系、变化证据与 `edits/` 编辑记录，实现删旧留新、回滚与重导出，前端替换后完全复用。 |

### 1.1 单次建图链路

1. **默认前端输入契约**：[rko_lio_slam.launch.py](file:///home/di/lidar_slam-develop/lidarslam/launch/rko_lio_slam.launch.py) 启动 `rko_lio/offline_node`，其核心 `LIO::register_scan`（见 [lio.cpp](file:///home/di/lidar_slam-develop/Thirdparty/rko_lio/rko_lio/core/lio.cpp#L2824-L2838)）先把点云经外参 `extrinsic_lidar2base` 变到 `base_link` 做去畸变、量程过滤与体素 ICP，随后再乘外参逆变回雷达坐标系，对外发布 `/rko_lio/frame`（雷达坐标系点云）与 `/rko_lio/odometry`（`odom → base_link` 车体位姿，附带配准 Hessian 协方差），两者共享同一整数纳秒时间戳。
2. **后端时间配对与外参守卫**：ROS 2 后端 [graph_slam_ros_adapter.cpp](file:///home/di/lidar_slam-develop/graph_based_slam/src/graph_slam_ros_adapter.cpp) 通过 `message_filters` 配对 `odom_input` 与 `cloud_input`，默认同步队列深度为 `100`（见 [graph_slam_config.hpp](file:///home/di/lidar_slam-develop/graph_based_slam/src/graph_slam_config.hpp#L314)，Portal 与 walking 配置将其覆写为 `256`）；无 ROS 后端 [offline_pipeline.cpp](file:///home/di/lidar_slam-develop/graph_based_slam/src/offline_pipeline.cpp#L1798-L1823) 在内部按 `uint64_t` 纳秒时间戳双向缓存配对，任一方先到均可触发 `processPair()`。配对后由 [cloud_input_extrinsic.hpp](file:///home/di/lidar_slam-develop/graph_based_slam/include/graph_based_slam/cloud_input_extrinsic.hpp#L102-L105) 的 `scanIsInBaseFrame(cloud.frame_id, odom.child_frame_id)` 判定坐标系：两帧名一致且非空时视作已在车体系；两帧名不同时按 `extrinsic_lidar2base_quat_xyzw_xyz` 原地变换 `x, y, z` 并保留 `intensity`。
3. **子图抽帧与事件驱动优化**：[submap_creation.hpp](file:///home/di/lidar_slam-develop/graph_based_slam/include/graph_based_slam/submap_creation.hpp) 将首帧有限位姿建为 0 号子图，后续按三维平移达到 `submap_distance_threshold`（默认 `1.5 m`，Portal 配置 `0.8 m`）且不超过 `100.0 m` 跳变上限生成新子图，支持内存压缩与磁盘缓存。每新增子图，[backend_core.hpp](file:///home/di/lidar_slam-develop/graph_based_slam/include/graph_based_slam/backend_core.hpp) 与 [graph_slam_application.cpp](file:///home/di/lidar_slam-develop/graph_based_slam/src/graph_slam_application.cpp) 立即检索回环候选并经描述子、配准（如 `SMALL_GICP`）、重叠率与漂移门控验证，再用 g2o 联合优化相邻里程计边（`num_adjacent_pose_cnstraints_` 默认为 `5`，见 [graph_slam_config.hpp](file:///home/di/lidar_slam-develop/graph_based_slam/src/graph_slam_config.hpp#L109)）、回环边及可选重力/IMU/GNSS 因子。
4. **离线精修与地图包导出**：[map_export.cpp](file:///home/di/lidar_slam-develop/graph_based_slam/src/map_export.cpp) 按图优化位姿 `graph.optimized_poses` 拼接、降采样并按 20 m 分块导出 `map.pcd`、`pointcloud_map/*.pcd`、`pointcloud_map_metadata.yaml`、`map_projector_info.yaml`、`map_bundle.yaml`、`trajectory_optimized.tum`、`pose_graph.g2o` 与 `loop_edges.csv`。需要注意的是，离线管线在 [offline_pipeline.cpp](file:///home/di/lidar_slam-develop/graph_based_slam/src/offline_pipeline.cpp#L3971-L3976) 中默认额外执行平面 BA 精修（`refine=true`）产出 `trajectory_refined.tum`，而标准 `map_bundle` 与长期地图库 `Store` 均以 `trajectory_optimized.tum` 为准，跨前端评测须保持同一口径。

### 1.2 跨会话长期地图更新链路

桌面端现有的 [run_portal_mapping.py](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/scripts/run_portal_mapping.py) 直接调用无 ROS 的 [live.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py)（`lidarslam.live.replay`）执行 `base / append / update` 三种流程。因此，仅新增 ROS 2 launch 只能覆盖单次 ROS 建图，接入长期地图更新必须打通 `live.py` 这条 Python 链路。

| 阶段 | 源码实现与关键机制 | 前端输入必须满足的契约 |
|---|---|---|
| 首访建库 | `Session` 逐帧向 [relocalization.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/relocalization.py#L27-L79) 的 `KeyframeWindows` 传入雷达系点云与位姿，按关键帧前后各 1 s 拼接、裁剪 40 m 并抽稀至 0.2 m 生成 `keyframe_windows.npz`；`finish()` 将 `submaps.bin`、图、窗口与参数经 `flock` 原子提交写入 [store.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/store.py)。 | 每帧准确的雷达系去畸变点云、车体位姿、精确纳秒戳与一致的外参 `T_B_L`，且保留相邻关键帧之间的连续扫描。 |
| 复访重定位 | [relocalization.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/relocalization.py#L104-L338) 的 `StartupRelocalization` 在 `--relocalize-anywhere` 下用 Scan Context 加 `small_gicp` 搜索历史窗口，要求两个不同关键帧解出的 `store_from_session` 在 `0.5 m` 与 `2 deg` 内一致方接受锚定。 | 局部轨迹尺度、重力朝向与时间连续性准确，且持续调用 `StartupRelocalization.receive()` 推进数据时间基准。 |
| 提交前高度校验 | `Session.finish()` 通过 `before_commit` 调用 [height_check.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/height_check.py)：依次在重叠区做倾斜校正（`correct`）、沿程高程剖面拟合（`profile`，写出 `store_submap_poses.npy`），并在可比子图达 20 张且 P95 高度差超 `1.5 m` 时拒收。 | 独立保持每次会话的局部原点与标定，避免预先拼成无位姿图的单一 PCD。 |
| 变化证据与导出 | 开启高度校正时，[map_changes.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/map_changes.py) 启用延迟追踪（`defer=True`），在最终校正位姿落位后由 [map_change_evidence.hpp](file:///home/di/lidar_slam-develop/graph_based_slam/include/graph_based_slam/map_change_evidence.hpp#L79-L112) 从真实雷达原点 `T_world_B * T_B_L` 向 40 m 内回波端点发射 `0.15 m` 栅格射线，在回波端点前 `0.30 m`（`ray_margin_m`）处提前截止步进以保护命中表面自身不被误记为穿透；旧体素满足视角分离 ≥ `0.5 m` 且 `misses >= 8 * max(1, hits)` 判为移除（`decision == 2`）；`--refine-visibility` 同时抑制瞬态新点。最后 [map_store.cpp](file:///home/di/lidar_slam-develop/graph_based_slam/src/map_store.cpp) 叠加掩码与 `edits/` 重建 `export/`，并支持 `store rollback` 一键撤回。 | 雷达原点坐标、点云坐标系与有效点密度准确；若仅需跨会话静态拼图且不删旧物，可另走离线工具 `graph_slam_multisession_join`（见 [multisession-join.md](file:///home/di/lidar_slam-develop/docs/architecture/multisession-join.md)）。 |

---

## 二、Super-LIO 接入契约、坐标变换与前置缺陷定界

### 2.1 Super-LIO 现有输出语义与接口决策

桌面端建图程序位于 [Super-LIO-nx/src/super_lio](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio)，主流程依次执行 `kf_init → map_init → Propagation_Undistort → DownSample → Observe → UpdateMap → Output`（见 [super_lio.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp) 与 [ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp)）。本次替换只取 Super-LIO 逐帧前端输出，回环优化与地图更新全部交由 `lidar_slam`。

| 现有话题或字段 | 源码实际含义 | 接入决策 |
|---|---|---|
| `/lio/odom_lidar` | 每次正常扫描由 `Output()` 发布一次，已从 IMU 原点换算为车体原点（`odom → base_link`）；未填写 `pose.covariance`，线速度仍沿用规划器约定。 | 复用其扫描级车体位姿与时间戳；首轮保持后端固定/自缩放权重（Portal 与 walking 均未启用前端协方差加权）。 |
| `/lio/odom`、`/lio/robo/odom` | 在 `imuHandler()` 中高频前向预测发布，频率与扫描不同步。 | 保留给原有消费者；图后端只消费扫描级更新位姿。 |
| `/lio/body_cloud` | `Propagation_Undistort` 将点去畸变到 **IMU 坐标系**，`Output()` 传入 `ds_undistort_` 后却把 `frame_id` 标为 `g_body_frame`（`base_link`）。 | 直接接入图后端会触发 `scanIsInBaseFrame()` 跳过外参变换；新增专用雷达坐标系输出 `/super_lio/deskewed_scan`。 |
| `/lio/cloud_world` 与前端 PCD | 已乘 Super-LIO 世界位姿，受独立步长与保存开关控制。 | 仅用于辅助核对坐标；调试单次图建图时关闭 `lio.map.save_map` 避免混淆前端分片与后端产品图。 |
| `state.timestamp` | 现有同步器截断跨界 IMU 导致状态时刻早于扫描末端，且 `toRosTime(double)` 存在大时间戳截断。 | 前置修复末端 IMU 线性插值，并在帧数据结构中全程透传整数 `int64_t end_time_ns`。 |

### 2.2 统一“车体位姿＋雷达系局部点”刚体链与外参换算

记 `T_A_B` 为把 B 系点变换到 A 系的刚体变换，`L`、`I`、`B`、`O` 分别表示雷达、IMU、车体与里程计。保持 Super-LIO 内部估计器继续在原有 IMU 系运行，仅在 `SuperLIO::Output()` 出口统一构造帧产物供 ROS 发布器与离线导出器共用：

```text
p_I       = Super-LIO 去畸变并完成车体系车身过滤的有效点（IMU 坐标系）
p_L       = inv(T_I_L) * p_I
T_B_L     = T_B_I * T_I_L
T_O_B     = T_O_I * inv(T_B_I)
p_O       = T_O_B * T_B_L * p_L = T_O_I * p_I
射线原点  = (T_O_B * T_B_L) 的平移部分
```

**外参单一来源与数值自检**：所有配置统一从同一份标定（`T_B_I` 与 `T_B_L`）派生。其中 Super-LIO 的 `lio.extrinsic.lidar_imu` 接收 `T_I_L = inv(T_B_I) * T_B_L`（格式为平移 XYZ 加列优先 3×3 旋转矩阵），`lio.extrinsic.odom_robo` 接收 IMU 在车体系中的位置与 RPY 角度（代码计算 Z-Y-X 旋转后取转置），而 `lidar_slam` 后端与 Python `Store` 的 `extrinsic_lidar2base_quat_xyzw_xyz` 采用四元数 XYZW 加 XYZ 平移。本机两套基准自检值如下：

- **Portal**：桌面 [construction_maze_portal_mapping.yaml](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/config/construction_maze_portal_mapping.yaml) 的 `lidar_imu` 与 `odom_robo` 合成后，`T_B_L` 精确对应 [rko_lio_portal.yaml](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/config/rko_lio_portal.yaml) 中的平移 `[0.94, 0, 1.98]` m、单位旋转（误差 `3.6e-7` 量级）。若误将外参置为单位阵，射线起点会偏低 `1.98 m`，直接破坏遮挡与删旧判断。
- **NCLT**：按本机 [rko_lio_nclt.yaml](file:///home/di/lidar_slam_reproduction/configs/rko_lio_nclt.yaml) 换算，`T_I_L` 平移应为 `[0.112, 0.176, -0.247]` m，可用作配置转换脚本的单元测试断言。

### 2.3 Portal 过滤口径统一与输出点密度设计

源码核查表明，桌面版 Super-LIO 当前存在**两道不同坐标系的近距球面过滤**，且 `lio.sensor.enable_downsample`（[ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L79-L80)）在全库未被引用、属于死参数：

1. 第一道在 [ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L85-L87) 与 [ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L251-L258) 的 `validPoint()` 中，于 **LiDAR 系**按 `r_L > lio.output.blind`（未显式设置时默认等于 `lio.sensor.blind`，Portal 配置为 `3.6 m`）裁切，因此 `scan_undistort_full_` 已过第一道过滤。
2. 第二道在 [super_lio.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L465-L476) 的 `DownSample()` 中，于偏置安装的 **IMU 系**（相对车体偏移 `[1.214, +0.784, 1.68] m`）再按 `r_I > lio.sensor.blind` 裁切，得到 `localization_cloud_` 后再体素降采样得到 `ds_undistort_`。

按 [evaluate_portal_update.py](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/scripts/evaluate_portal_update.py#L234-L266) 的精确区域定义与 Gazebo 真值，以 RKO-LIO 的车体系过滤 `r_B > 2.5 m`（车身最大半径实测 `r_B = 2.354 m`，已实现零车身漏点）为分母，核查原 `blind: 3.6` 与 `filter_rate: 3` 的留存率如下：

| 采集与区域 | 仅 LiDAR 系 `r_L > 3.6 m` | 双道 `3.6 m`（`r_L` 且 `r_I`） | 再叠加 `filter_rate = 3` | 影响说明 |
|---|---|---|---|---|
| `visit_A` 箱体 `A` | 42.2% | **38.4%** | **12.8%** | 首访旧箱体表面点严重缺失 |
| `visit_B` 箱体 `B` | 77.7% | **77.7%** | **25.7%** | 复访新箱体表面点明显受损 |
| `visit_B` 箱后墙 `wall_behind_A` | 100.0% | **95.7%** | **31.9%** | 双 3.6 m 几乎未伤及复访删旧后墙，主要抽稀来自 `filter_rate = 3` |
| `visit_A / B` 控制墙 `wall_control` | 94.7% / 96.8% | **87.6% / 93.6%** | **29.2% / 31.3%** | 近距段控制墙受偏置 IMU 球面裁切与抽稀叠加影响 |

**实施决定**：首轮直接将 Portal 的近距过滤统一为**车体系球面过滤 `r_B > 2.5 m`**（同时将 `lio.output.blind` 与 `lio.sensor.blind` 降至仅剔除原点极近噪点，如 `0.2 m`，消除偏置 IMU 系带来的左右不对称盲区），避免箱体 A/B 与近墙失真。输出点云方面，优先以经过有效性、量程与车体系过滤且未经体素降采样的点云作为图后端与 `MapChanges` 输入（保留真实 `intensity` 字段），同时在同一回放上对照记录 `ds_undistort_` 及 `filter_rate = 1 / 2 / 3` 对点数、CPU 耗时、新旧物体覆盖与删旧效果的影响。

### 2.4 必须前置处理的核心缺陷与工程约束

1. **扫描末端 IMU 漏积分与时间戳截断（最优先修复）**：[ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L625-L636) 中 `sync_measure()` 在遇到第一条 `imu_time > end_time` 时直接跳出循环，使 [ESKF.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp#L231-L233) 的末端截断分支永远不可达；观测更新随后将 `last_obs_time_` 推进到 `end_time`（[ESKF.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp#L356)），导致每帧 `[last_imu, end_time]` 区间从全轨迹积分中永久丢失，同时令 [super_lio.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L444-L456) 中该区间内的点跳过运动去畸变。全包实测如下：
   - Portal `visit_B`（891 帧）：**796 帧差 6.0 ms，95 帧差 8.0 ms**；Portal `visit_A`（1000 帧）：**812 帧差 8.0 ms**、36 帧差 2.0 ms、3 帧差 4.0 ms、149 帧为 0.0 ms。
   - NCLT `2012-01-15`（3,831 帧）：中位数 **10.044 ms**，P95 20.300 ms，最大 **79.419 ms**；NCLT `live2_base`（5,179 帧有覆盖）：中位数 **10.116 ms**，P95 20.130 ms，最大 **50.022 ms**。
   - 叠加 [ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L268-L274) 中 `toRosTime(double)` 对大 Unix 时间戳（约 `1.33e9` 至 `1.79e9` s）的双精度截断，会引入数百纳秒漂移。
   - **正确修法**：禁止简单删去 `break` 把右侧真实 IMU 塞进 `meas.imu`（那样 `ESKF.cpp:269` 会把 `last_imu_time_` 覆写到 `> end_time`，反而导致下一帧漏积 `[end_time, imu.secs]`）。正确做法是在 `sync_measure()` 中利用 `last_imu <= end_time` 与右侧第一条 `next_imu > end_time` **线性插值生成精确位于 `end_time` 的虚拟 IMU 样本**放入 `meas.imu`，同时保留右侧真实 IMU 在 `imu_buffer_` 队首供下一帧使用；并在 `LidarData` 中增加 `int64_t end_time_ns` 全程透传整数纳秒戳。
2. **NCLT 运动起步初始化冲突（NCLT 对照前修复）**：[super_lio.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L123-L199) 的 `kf_init()` 累计至少 50 条 IMU 按零速估计 `bg` 与重力，随后 `map_init()` 连续把 4 帧扫描按同一静态位姿硬写入 `ivox_` 且无输出。全包真值核实：Portal `visit_A` / `visit_B` 起步静止超过 3 s，可先行验证；而 NCLT `2012-01-15` 与 `live2_base` 从首帧激光时刻起算，首秒真值位移分别为 **1.263 m** 与 **1.434 m**，前 50 条 IMU 平均角速度向量模长 `||mean_gyr||` 分别为 **0.0271 rad/s** 与 **0.0245 rad/s**（均高于 RKO-LIO 在 [lio.cpp](file:///home/di/lidar_slam-develop/Thirdparty/rko_lio/rko_lio/core/lio.cpp#L746) 中使用的 `avg_gyro.norm() > 0.02` 判据）。因此做 NCLT 前须补充运动起步分支。
3. **雷达解析枚举错位与 `end_time` 计算**：[basic/include/basic/ds.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/basic/include/basic/ds.h#L12-L20) 含 `MID360=1`，而 [super_lio/include/common/ds.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/common/ds.h#L15-L24) 移除了 `MID360` 使后续枚举整体前移 1 位，导致随附 `NCLT.yaml` 的 `lidar_type: 5` 落入 `LS16` 触发 `default: return;` 静默丢帧；枚举 `4`（`VEL_NCLT`）又读取微秒 `time` 并将强度设为 `1.0`，与本机 NCLT bag 的 `x, y, z, intensity(float32), t(uint32 ns)`（两包全量强度分别为 `39 至 255` 与 `2 至 255`）不符。同时，`HESAI16` / `VEL_NCLT` / `OUSTER` 分支以末点 `offset_time` 赋 `end_time`，新增 NCLT 解析分支时须对全帧有效点取最大时间戳。
4. **容量、确定性与在线线程安全约束**：
   - [super_lio.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/lio/super_lio.h) 中 `effect_mask_[20000]`、`effect_knn_mask_[20000]` 及相关向量容量固定为 `20000`，须改为随点数动态扩容，并留意 [VoxelGridFilter.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/OctVoxMap/VoxelGridFilter.h#L58-L61) 15 bit 位压缩哈希在体素过小（如 `0.05 m`）且负坐标超 `-50 m` 时的下溢边界。
   - [super_lio.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L510-L560) 的 `Observe()` 使用 `tbb::enumerable_thread_specific` 归约，即使固定多线程数仍无法保证浮点累加顺序一致；离线回归首轮须通过 `tbb::global_control(..., 1)` 建立单线程可重复基线，后续再评估固定分块确定性归约。另外，[alias.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/basic/include/basic/alias.h#L150) 采用 `scalar = float`，其对长轨迹漂移的实际影响以 NCLT 实测结果为准。
   - **在线回调组禁止直接拆分**：[ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L411-L414) 的 `imuHandler()` 在传感器队列锁之外调用 `eskf_->Predict(data, imu_state, robo_state)`，与扫描更新线程的 [ESKF.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp#L143-L209)（`ESKF::Update()`）共享同一批无锁状态成员（`fw_R_`、`fw_p_`、`fw_v_`、`forward_time_`、`ba_`、`bg_`、`g_`）。直接拆分回调组会引发数据竞争；在线改造必须采用“接收回调只负责加锁入队、由单一执行路径统一更新滤波器”的结构，高频 odom 若需独立预测则维护独立状态快照或显式同步。

---

## 三、分阶段实施步骤

### 阶段 0：冻结实验基线与准备构建环境

1. **冻结输入与既有结果**：以 [Portal 受控双访数据](file:///home/di/Desktop/SANJU_CAR_20261119-194343/maps/lidarslam_portal/verify_20261203) 的 `visit_A/bag`、`visit_B/bag` 为首轮输入，记录 `controlled/base/{odometry,backend}.yaml`、`fixture.yaml`、`placement.json` 与 bag 校验值；所有候选实验写入全新输出目录与独立 Store 副本。
2. **补齐目标仓库 ROS 2 构建与 Python 环境链路**：当前 `/home/di/lidar_slam-develop` 为源码快照（无 `build/`、`install/` 与 `.git/`），而仓库验收脚本 `run_offline_determinism_check.sh` 与 `run_map_quality_check.sh` 均依赖 `install/setup.bash` 及编译产物 `graph_slam_offline_runner`、`map_quality_report`。实施前先在 ROS 2 Humble 下为 `/home/di/lidar_slam-develop` 完成 `colcon build`（本机已具备 `librosbag2_storage_mcap.so` 与 `librosbag2_compression_zstd.so`）；同时，Portal 虚拟环境 `/home/di/lidar_slam_reproduction/environment/venv` 中的 `lidarslam` 为独立安装的 wheel，后续修改 `lidarslam_core` 后必须同步重新安装（如可编辑安装或重打 wheel）入该 venv 才会生效。
3. **维持独立 overlay 与许可证隔离**：桌面 `Super-LIO-nx` 与 `basic` 使用 C++20 并锁定 `PCL 1.12.1 EXACT`，首轮以独立 ROS 2 Humble overlay 编译并经消息/MCAP 与目标仓库解耦。合规方面，桌面仓库根 [LICENSE](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/LICENSE) 为 Apache-2.0，而 [super_lio/package.xml](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/package.xml) 与 [basic/package.xml](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/basic/package.xml) 均声明 GPLv3，且 [Manifold.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/basic/include/basic/Manifold.h#L58) 注释引用了上游 BALM 源码。在完成逐文件来源与授权清查前，严禁将 `super_lio` 或 `basic` 纳入目标仓库默认构建依赖或链接进 `lidarslam_core` wheel。

---

### 阶段 1：改造 Super-LIO 帧同步、过滤口径与离线配对导出（Portal 就绪）

| 改动文件 | 具体实施内容 | 完成与单测条件 |
|---|---|---|
| [ds.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/common/ds.h)、[ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L607-L642)、[ESKF.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp#L212-L272) | 1）在 `LidarData` 中保存整数纳秒戳 `int64_t end_time_ns`；2）在 `sync_measure()` 中对 `last_imu <= end_time` 与右侧首个 `next_imu > end_time` 线性插值生成精确位于 `end_time` 的虚拟 IMU 样本并保留右侧真实样本在队首；3）确保 `Propagation_Undistort()` 与 `Output()` 均以 `end_time` 对齐并使用整数纳秒戳盖戳。 | 单元测试覆盖三种情形：① 扫描末端恰好命中 IMU 时刻；② 末端落在两条 IMU 之间；③ 文件尾缺少右侧 IMU 时显式终止并记录尾帧计数。Portal `visit_A` / `visit_B` 有效帧末端积分差降为 `0 ms`。 |
| [super_lio.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L465-L581)、[super_lio.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/lio/super_lio.h) | 1）新增车体系球面过滤参数（Portal 设为 `r_B > 2.5 m`，把 `lio.output.blind` 与 `lio.sensor.blind` 调低至 `0.2 m`），消除偏置 IMU 系二次裁切；2）将 `effect_mask_`、`effect_knn_mask_`、`abcd_vec_`、`effect_knn_idxs_` 改为按帧点数动态扩容；3）成员化 `kf_init()` 与 `Propagation_Undistort()` 中的 `static` 局部变量，修正 `state.p = (state.R.R_ * g_odom_robo.R_) * g_odom_robo.t_` 消除坡道原点偏移；4）支持通过参数控制 TBB 线程数（离线验证固定为 `1`）。 | `filter_rate = 1` 时高密点云（超 `20000` 点）运行无越界崩溃；Portal 箱体 A/B 与控制墙点云留存率与 RKO-LIO `r_B > 2.5 m` 口径一致；连续单进程多实例无静态状态串扰。 |
| [super_lio.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L590-L637)、[ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L645-L710) | 在 `SuperLIO::Output()` 中生成统一帧结构体（含 `end_time_ns`、车体位姿 `T_O_B` 与乘 `inv(T_I_L)` 还原回雷达系的 XYZI 去畸变点云），通过虚方法或回调同时供在线 ROS 发布器（`/super_lio/deskewed_scan` + `/lio/odom_lidar`）与离线导出器消费，保留原有桌面话题语义不变。 | 单帧逐点检验 `T_O_B * T_B_L * p_L == T_O_I * p_I` 达浮点舍入精度，雷达零点在车体系中恰为 `[0.94, 0, 1.98]` m。 |
| 桌面工程新增离线导出工具（参考 [super_lio_static_offline.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/M-detector/src/super_lio_static_offline.cpp)） | 实例化 `ROSWrapper(..., /*enable_io=*/false)` 与覆写 `Output()` 的 `SuperLIO` 子类，通过 CLI 参数指定输入 bag、雷达/IMU/可选 GNSS 话题与配置文件；按顺序 `pushImu / pushLidar → processOnce`，EOF 排尽全部有 IMU 覆盖的帧，直接写出兼容话题名 `/rko_lio/frame` 与 `/rko_lio/odometry`（可选透传原 `NavSatFix`）的配对 MCAP 及 JSON 运行清单（原始扫描数、初始化跳过帧、有效输出帧、尾帧数、原始 IMU 数、配置与外参摘要）。 | 同一输入 bag 在单线程模式下连续运行 3 次，产出 MCAP 帧数、时间戳序列与轨迹结果完全一致；两话题 100% 精确纳秒配对，无空云与 NaN。 |

---

### 阶段 2：打通 Python 长期地图库接入并完成 Portal 受控双访验证

1. **改造 [live.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py)**：
   - **抽出逐帧消费公共段**：保留现有 RKO-LIO `Session._forward` 路径不动，抽离出消费单对 `(cloud, odom)` 的内部方法。
   - **严格配对与顺序语义**：复用 [io.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/io.py) 已有的 `SensorLog`（原生支持 `PointCloud2` 与 `Odometry` 无 ROS 解码）读取配对 MCAP；按 `(header.stamp.sec, header.stamp.nanosec)` 缓存配对，配齐一帧后从 `PackedCloud` 解码雷达系 XYZ 给 `KeyframeWindows.add_scan`，将原 `PackedCloud`（保留 XYZI）与 `Odometry` 按先云后里程计顺序交给 `BackendPipeline`，确保 `_pose()` 回调立即产出该帧位姿后再送入 `MapChanges.observe()`，并持续向 `StartupRelocalization.receive()` 推进接收时间戳。
   - **三处外参统一校验**：外部模式下强制校验并从显式参数或 `backend_params` 提取非空的 `extrinsic_lidar2base_quat_xyzw_xyz`，同时传入 `BackendPipeline`、`KeyframeWindows` 与 `MapChanges`，彻底杜绝缺失 `odometry_params` 时窗口与射线原点静默回退为单位阵的缺陷。
   - **生命周期解耦**：外部模式跳过 `make_driver()`，在内存记录外部里程计轨迹以便 `finish()` 写出 `odometry_tum.txt`，从前端清单回填 `imu_messages` 与初始化/尾帧计数写入 `session.json`，并保持历史 Store 读取与回滚完全兼容。
2. **扩展 CLI 与 Portal 脚本**：
   - 在 [__main__.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/__main__.py) 增加 `live --frontend-input <paired_mcap>` 选项，显式区分原始传感器 bag 与配对前端输出 bag，并重新安装 `lidarslam_core` 至 `/home/di/lidar_slam_reproduction/environment/venv`。
   - 在 [run_portal_mapping.py](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/scripts/run_portal_mapping.py) 中增加 `--frontend {rko_lio,super_lio}` 参数，在收据与逻辑校验中把 `raw_bag`（继续供 [evaluate_portal_update.py](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/scripts/evaluate_portal_update.py) 读取 `/portal_bot/odom` 真值、`fixture.yaml` 与 `placement.json`）与 `frontend_bag`（供 `live.replay` 消费）拆分为两个独立字段，保持 `base / append / update` 输出结构不变。
3. **执行首轮 Portal 对照实验**：
   - **实验 A（Portal 受控双访）**：用 Super-LIO 离线导出 `visit_A` 与 `visit_B` 的配对 MCAP，运行 `base / append / update` 并由 `evaluate_portal_update.py` 评估旧箱体 A、新箱体 B、箱后墙与控制墙，同时抽查 `visit_A`（36 处，最大 `1.500 s` / 位移 `1.200 m`）与 `visit_B`（49 处，最大 `1.300 s`，含连续两次 `1.200 s` 空窗）大雷达间隙前后的局部轨迹连续性。
   - **实验 B（跨前端平滑迁移）**：复制已有 RKO-LIO Portal `base` 库，用同一份 Super-LIO `visit_B` 配对 MCAP 运行 `append / update`，核验锚定变换、旧图墙面对齐、区域评估及 `store rollback` 后重导出结果。

---

### 阶段 3：补齐 NCLT 运动起步与传感器解析，验证真实传感器数据

在阶段 2 几何与变化检测闭环全部通过后，针对 NCLT 真实传感器数据补齐两项前端能力：

1. **新增 NCLT 精确字段解析分支**：在 [ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L489-L584) 中增加匹配本机 [convert_nclt_session.py](file:///home/di/lidar_slam-develop/scripts/convert_nclt_session.py) 布局（`x, y, z, intensity(float32), t(uint32 ns)`）的独立分支，按 `header + t * 1e-9` 计算点时间，对全帧有效点取最大时间戳作为 `end_time` 与 `end_time_ns`，并保留真实 `intensity`；遇到缺字段、空帧或时间回退时输出明确诊断日志。同步检查 `HESAI16` / `VEL_NCLT` / `OUSTER` 分支，改为全帧最大时间赋 `end_time`。若后续接入 Livox MID-360，需先确认消息类型为带点时间的 `PointCloud2` 或 `Livox CustomMsg`，后者须经独立转换并保留逐点偏移。
2. **实现运动起步初始化与单帧建图**：在 `SuperLIO::kf_init()` 中计算首窗 IMU 的平均角速度向量模长 `||mean_gyr||`（对标 RKO-LIO 阈值 `0.02 rad/s`），同时结合角速度/加速度波动判据以覆盖高速直线匀速起步场景；一旦判定运动起步，保持陀螺与加计零偏置初始化并采用标称重力参考，同时将 `map_init()` 切换为单帧写入局部地图后立即进入配准与输出流程。先用 NCLT 前 5 s 起步段对比真值检验轨迹连续性，再以固定后端配置 [lidarslam_mid360_rko_graph_walking.yaml](file:///home/di/lidar_slam_reproduction/configs/lidarslam_mid360_rko_graph_walking.yaml) 跑通 `2012-01-15` 建库与 `live2_base` 复访（同时留意 `MapChanges.pending` 的 600 帧未锚定缓冲上限在更长场景中的影响）。

---

### 阶段 4：完善 ROS 2 在线封装与日常入口推广

1. **修复在线 ROS 2 并发与队列瓶颈**：
   - 改造 [ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L307-L470) 与 [super_lio_node.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_node.cpp)：将 `imuHandler()` 拆为仅加锁入队，由单一处理路径顺序消费 IMU 与扫描并更新 `ESKF`（若需保留高频 `/lio/odom`，在主路径每次更新后原子发布只读状态快照供高频预测读取，消除数据竞争）。
   - 新增 `lio.ros.publish_tf` 参数开关（默认可关闭以防与下游冲突），将 `/super_lio/deskewed_scan` 与 `/lio/odom_lidar` 的发布队列深度参数化且默认设为 `>= 128`（对齐 `rko_lio_slam.launch.py` 的背压缓冲配置）。
2. **新增在线集成 Launch**：在 `lidarslam/launch/` 下新增 `super_lio_slam.launch.py`，复用 `rko_lio_slam.launch.py` 的图后端构造逻辑并剥离 RKO 硬编码话题，设置 `use_odom_input=true`、`odom_input → /lio/odom_lidar`、`cloud_input → /super_lio/deskewed_scan` 与同一份 `T_B_L`；在线回放待最后一帧处理完成后调用 `ros2 service call /map_save std_srvs/srv/Empty` 验收。若使用新话题名归档，离线录包与后端运行须同步覆盖 `offline_cloud_topic`、`offline_odom_topic` 并参数化 [record_backend_input.sh](file:///home/di/lidar_slam-develop/scripts/record_backend_input.sh) 的 QoS 与校验。
3. **日常入口切换**：全部验收通过后，先在 Portal 配置中默认启用 `frontend=super_lio`，并长期保留 `frontend=rko_lio` 回退开关；若后续扩展至通用 `lidarslam-map start`，则需同步改造 [run_autoware_map_from_bag.py](file:///home/di/lidar_slam-develop/scripts/run_autoware_map_from_bag.py)、[lidarslam/package.xml](file:///home/di/lidar_slam-develop/lidarslam/package.xml) 及冒烟测试，并先完成阶段 0 所述的许可证清查。

---

## 四、分级验证体系、对照基线与切换判据

### 4.1 四级前置硬门控

1. **几何与时间核验**：单帧逐点检验 `T_O_B * T_B_L * p_L == T_O_I * p_I`、雷达零点在车体系中位置，以及原地转向段无墙体双影；全包核对有效帧 100% 精确纳秒配对、0 ms 扫描末端积分差，从原始扫描总数对账到有效帧（分列初始化帧、坏帧、真实传感器空窗、尾帧及传输丢帧）。
2. **确定性门控**：固定同一份 Super-LIO 配对 MCAP 重跑离线图后端 3 次，要求 `loop_edges.csv`、`trajectory_optimized.tum` 与 `registration_plugin_receipt.yaml` 字节一致；单线程模式下重跑 Super-LIO 离线导出器 3 次，核对帧数、时间序列与轨迹完全一致。
3. **制品与口径统一**：单会话目录检查 `map_bundle.yaml`、分块 PCD、投影信息、位姿图、回环表与 `trajectory_optimized.tum`；多会话 Store `export/` 检查 Autoware 分块边界与 `store.json` 会话/锚定/证据清单。跨前端精度比较统一使用 `trajectory_optimized.tum`（单独列出可选的 `trajectory_refined.tum`），并在复访中同时报告独立 `SE(3)` 对齐误差与固定旧图坐标系误差。
4. **仓库标准验收命令**（在已构建的 `/home/di/lidar_slam-develop` ROS 2 工作空间中执行）：

```bash
bash scripts/run_offline_determinism_check.sh \
  --bag "$BAG" --params "$GRAPH_PARAMS" --runs 3 \
  --output-dir "$OUT/backend-repeat" --save-maps

python3 scripts/verify_map_bundle.py "$SESSION_BUNDLE"
python3 scripts/verify_autoware_map.py "$STORE_EXPORT" --check-bounds
bash scripts/run_map_quality_check.sh \
  --input "$STORE_EXPORT/map.pcd" --output-dir "$OUT/map-quality" --runs 3
bash scripts/run_default_ci_checks.sh
```

### 4.2 三组对照实验与已有 RKO-LIO 基线

| 实验分组 | 实验设计 | 已有 RKO-LIO 参照基线 |
|---|---|---|
| **1. Portal 受控双访**（验证单次成图与删旧/留新） | 用同一 `visit_A` 建 `base`，复制出两份分别以同一 `visit_B` 跑 `append` 与 `update`（唯一差异为开启变化检测）。用 [evaluate_portal_update.py](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/scripts/evaluate_portal_update.py) 评估旧箱体 A、新箱体 B、箱后墙与控制墙，`/portal_bot/odom` 仅作真值。 | 10 cm 栅格（见 [update_evaluation.json](file:///home/di/Desktop/SANJU_CAR_20261119-194343/maps/lidarslam_portal/verify_20261203/controlled/update_evaluation.json)）：旧 A 在 `base / append / update` 分别为 **600 / 600 / 38**，新 B 为 **0 / 839 / 839**，控制墙相对 `append` 额外缺失 **0** 个体素；首访/复访 `SE(3)` 对齐位置 RMSE 为 **0.0301 / 0.0385 m**。 |
| **2. RKO 首访＋Super-LIO 复访**（验证存量库平滑迁移） | 复制既有 RKO Portal `base`，用 Super-LIO 产出的同一份 `visit_B` 配对 MCAP 运行 `append / update`，并与“RKO＋RKO”及“Super＋Super”并行对照，完成后验证 `store rollback` 与重导出。 | 首图已有 `submaps.bin` 与 `keyframe_windows.npz` 可直接复用。若历史资产仅剩单一 PCD，需回溯原始 bag 重建 `Store`。 |
| **3. NCLT 真实双访**（验证运动起步、回环与重定位） | 用 `2012-01-15` 建库、`live2_base`（`2012-01-22`）复访，固定 [lidarslam_mid360_rko_graph_walking.yaml](file:///home/di/lidar_slam_reproduction/configs/lidarslam_mid360_rko_graph_walking.yaml) 与同一外参，记录独立/旧图坐标系误差、锚定时间、高度检查、变化候选、尾帧与资源耗时。 | 见 [reproduction_report.md](file:///home/di/lidar_slam_reproduction/reports/reproduction_report.md) 与 [run_summary.json](file:///home/di/lidar_slam_reproduction/results/session_02/run_summary.json)：原始激光 **3,831 / 5,180** 帧（强度 `39–255` / `2–255`），子图 **238 / 354** 张，回环 **0 / 1** 条，优化轨迹 APE RMSE **0.3746 / 0.3487 m**，复访约 **157.6 s** 锚定，删除证据涉及 **21,527** 个旧体素（仅 4 个可比子图，不用于验收 20 子图高度拟合分支）。 |

### 4.3 切换判据与回退策略

- **切换门槛**：四级前置门控全部通过；Portal 受控回放在打开结果前冻结阈值，建议初验标准为**旧箱体 A 清除率 ≥ 90%、新箱体 B 相对本前端 `append` 保留率 ≥ 95%、控制墙相对 `append` 额外缺失 ≤ 2%**，同时同口径报告独立对齐误差、固定旧图坐标系误差、耗时与峰值 RSS；NCLT 须成功通过起步段检验与复访锚定，无无法解释的新增丢帧或明显错误回环；发布级通用场景另按仓库门控要求满足 APE RMSE ≤ `0.10 m` 与 Autoware 验证（高度修正承诺须另选重叠子图 ≥ 20 的复访验证）。
- **排障与回退**：帧级门控失败先查外参、插值末端时间与输入字段；单次成图正常但删错旧墙优先排查雷达射线原点（外参是否漏传）、复访锚定变换与 `filter_rate` 采样密度；高速在线回放掉帧先比对离线导出器与 DDS 首末帧及队列深度。候选未过验收时，Portal 入口直接切回 `frontend=rko_lio` 继续基于原 Store 工作，所有实验均在独立副本中进行，不影响已有地图资产。
