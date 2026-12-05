# Super-LIO 前端接入 `lidarslam-ros2` 全量改造与验收说明（供审核）

> 对应方案：[super-lio-frontend-migration.zh-CN.md](file:///home/di/lidar_slam-develop/docs/architecture/super-lio-frontend-migration.zh-CN.md)
> 覆盖范围：阶段 0 至阶段 4 全部代码改动、配置文件、单元测试、门禁脚本与同数据实测结果（日期：2026-12-03）

---

## 一、总体架构与边界约束

本次改造将 [Super-LIO-nx](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx) 作为外部里程计前端接入 [lidar_slam-develop](file:///home/di/lidar_slam-develop) 的 `graph_based_slam` 图后端与 Python 长期地图库（`lidarslam.live` / `lidarslam.store`），同时完整保留原版 `RKO-LIO` 路径与一键回退能力。

### 1.1 进程与许可证边界

- 桌面 `Super-LIO-nx` 与 `basic` 保持独立 ROS 2 Humble overlay（C++20、PCL 1.12.1），通过离线配对 MCAP 或 ROS 2 话题与 `lidar_slam-develop`（BSD-2-Clause）解耦。
- `lidarslam` 包的 `CMakeLists.txt` 与 `package.xml` 未引入任何对 `super_lio` 或 `basic` 的编译期或链接期依赖；`lidarslam_core` Python wheel 也仅消费标准 `PointCloud2` 与 `Odometry` 序列化消息。

### 1.2 统一几何与时间戳契约

所有离线导出与在线发布严格遵守同一套刚体与时间戳契约：

$$
p_L = T_{I,L}^{-1} p_I, \qquad T_{B,L} = T_{B,I} T_{I,L}, \qquad T_{O,B} = T_{O,I} T_{B,I}^{-1}, \qquad p_O = T_{O,B} T_{B,L} p_L = T_{O,I} p_I
$$

- **点云话题**：去畸变并完成车体系近距过滤后的雷达系 XYZI 点云（`header.frame_id = lidar_frame`，例如 `rslidar`、`velodyne`），`header.stamp` 为精确整数纳秒扫描末端时间 `end_time_ns`。
- **里程计话题**：车体系在里程计系下的位姿 $T_{O,B}$（`header.frame_id = odom_frame`，`child_frame_id = body_frame`，例如 `base_link`），`header.stamp` 与点云完全一致（精确整数纳秒相等）。
- **外参单一来源**：所有下游消费者（`BackendPipeline`、`KeyframeWindows`、`MapChanges`、在线 `graph_based_slam_node`）统一消费由同一份 $(T_{B,I}, T_{I,L})$ 派生的 `extrinsic_lidar2base_quat_xyzw_xyz`，且当外参为非单位阵时强制校验 `cloud.frame_id != odom.child_frame_id`。

---

## 二、全量修改文件清单

本次改造共涉及 **24 个源码/配置/构建/测试文件**（目标仓库 6 个、桌面仓库 18 个），此外 `lidarslam_core` 的 2 个 Python 文件已同步至 `/home/di/lidar_slam_reproduction/environment/venv/lib/python3.10/site-packages/lidarslam/` 并校验字节一致。

### 2.1 目标仓库 `/home/di/lidar_slam-develop`（6 个文件）

| 阶段 | 类型 | 文件路径 | 核心改动摘要 |
|---|---|---|---|
| 阶段 2 | 修改 | [lidarslam_core/python/lidarslam/live.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py) | 新增 `_packed_cloud_xyz()`、`_resolve_extrinsic()`、`Session(..., external_frontend=True)`、`add_frontend_pair()` 与 `replay_frontend_input()`，支持外部配对 MCAP 接入完整 `Store` / 重定位 / 变化检测链路 |
| 阶段 2 | 修改 | [lidarslam_core/python/lidarslam/__main__.py](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/__main__.py) | 为 `lidarslam live` 新增 `--frontend-input`、`--frontend-manifest`、`--cloud-topic`、`--odom-topic` CLI 参数 |
| 阶段 4 | 新增 | [lidarslam/launch/super_lio_slam.launch.py](file:///home/di/lidar_slam-develop/lidarslam/launch/super_lio_slam.launch.py) | 新增 Super-LIO + `graph_based_slam` 在线集成启动文件，内含纯 Python `derive_lidar2base_from_super_lio_yaml()` 自动推导并注入后端外参 |
| 阶段 4 | 新增 | [lidarslam/test/test_super_lio_launch_config.py](file:///home/di/lidar_slam-develop/lidarslam/test/test_super_lio_launch_config.py) | 覆盖默认话题、Portal/NCLT 外参推导（含 $\operatorname{tr}(R)\approx -1$ 的 180° 翻转分支）与录包脚本选项校验 |
| 阶段 4 | 修改 | [lidarslam/CMakeLists.txt](file:///home/di/lidar_slam-develop/lidarslam/CMakeLists.txt) | 注册 `test_super_lio_launch_config`，并将 `g2o::types_slam3d_addons` 调整为按 `TARGET` 存在与否按需链接 |
| 阶段 4 | 修改 | [scripts/record_backend_input.sh](file:///home/di/lidar_slam-develop/scripts/record_backend_input.sh) | 新增 `--odom-topic` 与 `--cloud-topic` 参数，支持动态生成 `reliable / keep_all` QoS 覆盖文件并按自定义话题校验录包完整性 |

### 2.2 桌面工作空间 `/home/di/Desktop/SANJU_CAR_20261119-194343`（18 个文件）

| 阶段 | 类型 | 文件路径 | 核心改动摘要 |
|---|---|---|---|
| 阶段 1/3 | 修改 | [super_lio/include/common/ds.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/common/ds.h) | 为 `NavState` / `IMUData` / `LidarData` 增补整数纳秒戳与 `frame_id`；新增统一帧输出结构 `FrameOutput` 与枚举 `LID_TYPE::NCLT_NS = 8` |
| 阶段 1/3/4 | 修改 | [super_lio/include/lio/params.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/lio/params.h)、[params.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/params.cpp) | 新增双精度外参副本、`g_base_blind2`、`g_tbb_threads`、`g_deskewed_scan_topic`、`g_output_deskewed_source`、`g_init_*` 运动起步参数，以及 `g_publish_tf` / `g_output_queue_depth` / `g_imu_reliable` / `g_imu_queue_depth` / `g_lidar_queue_depth` / `g_publish_high_rate_odom` |
| 阶段 1/3/4 | 修改 | [super_lio/include/lio/ESKF.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/lio/ESKF.h)、[ESKF.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp) | 实现整数纳秒 `dt` 积分、`SeedIntegrationAnchor()`、`SetInitialVelocityVariance()`、`Update()` 内双精度单位四元数重正交化，以及 `forward_mutex_` 保护的独立 `ForwardSnapshot` |
| 阶段 1/3/4 | 修改 | [super_lio/include/ros/ROSWrapper.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/ros/ROSWrapper.h)、[ROSWrapper.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp) | 实现 `stampToNs`/`nsToRosTime`、`sync_measure()` 末端虚拟 IMU 线性插值与右侧样本保留、`LID_TYPE::NCLT_NS` 20 字节直接解包、`/super_lio/deskewed_scan` 发布、`cb_process_` 独立回调组与按需免滤波 IMU 入队 |
| 阶段 1/3/4 | 修改 | [super_lio/include/lio/super_lio.h](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/lio/super_lio.h)、[super_lio.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp) | 动态扩容掩码数组、成员化 `static` 局部变量、`tbb::global_control` 线程控制、坡道初始原点修正、`map_init()` 与 `DownSample()` 统一车体系过滤、Welford 运动起步判定与陀螺反向旋转去畸变单帧建图、`buildFrameOutput()` 还原雷达系点云与 `FrameCallback` |
| 阶段 1 | 修改 | [super_lio/src/lio/super_lio_reloc.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio_reloc.cpp) | 同步适配动态 `std::vector<uint8_t>` 类型的 `effect_mask_` 与 `effect_knn_mask_`（L84–L85） |
| 阶段 4 | 修改 | [super_lio/src/apps/super_lio_node.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_node.cpp)、[relocation_node.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/relocation_node.cpp) | 将 2 ms 处理定时器迁至 `cb_process_`、增配执行器线程数（3 / 4）、支持每次定时唤醒最多 4 帧排空并在退出时打印帧级对账日志 |
| 阶段 1/3 | 新增 | [super_lio/src/apps/super_lio_offline_export.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_offline_export.cpp) | 离线确定性导出工具：支持 zstd 压缩 bag 读取、MCAP/TUM/清单输出、刚体恒等式逐帧自检与序列化前 CDR 缓冲区清零 |
| 阶段 1/3/4 | 新增 | [super_lio/src/apps/super_lio_unit_tests.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_unit_tests.cpp) | 10 项 C++ 单元测试，覆盖时间戳无损转换、三种末端插值边界、连续 ESKF 积分、Portal/NCLT 外参恒等式、`NCLT_NS` 解析、运动起步初始化与多线程并发预测压力测试 |
| 阶段 1/3 | 新增 | [construction_maze_portal_lidarslam.yaml](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/config/construction_maze_portal_lidarslam.yaml)、[nclt_lidarslam.yaml](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/config/nclt_lidarslam.yaml) | Portal（`base_blind=2.5 m`、静止起步）与 NCLT（`lidar_type=8`、`base_blind=1.0 m`、`maxrange=80.0 m`、运动起步、精确换算 $T_{I,L}$）专用配置文件 |
| 阶段 1 | 修改 | [super_lio/CMakeLists.txt](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/CMakeLists.txt)、[package.xml](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/package.xml) | 新增 `super_lio_offline_export` 与 `super_lio_unit_tests` 编译目标并声明 `rosbag2_cpp` / `rosbag2_storage` / `rosbag2_compression` 依赖 |
| 阶段 2/4 | 修改 | [lidarslam_portal/scripts/run_portal_mapping.py](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/scripts/run_portal_mapping.py) | 拆分 `raw_bag` 与 `frontend_bag`，默认启用 `--frontend super_lio`（缺省时自动调用 `super_lio_offline_export` 并在 `append`/`update` 间复用缓存），保留 `--frontend rko_lio` 一键回退 |

---

## 三、逐模块详细改动说明（含精确行号锚点）

### 3.1 扫描末端 IMU 线性插值、整数纳秒戳与积分锚点

- **问题根源**：原 `sync_measure()` 在 `imu_time > end_time` 时跳出，仅交付末端以前样本，而观测更新随即将 `last_obs_time_` 推至 `end_time`，导致每帧 `[last_imu, end_time]` 从积分与去畸变中永久缺失；同时 `toRosTime(double)` 对大 Unix 时间戳会产生百纳秒级舍入漂移。
- **实现细节**：
  - [ds.h#L69-L158](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/common/ds.h#L69-L158) 为 `NavState`、`IMUData`、`LidarData`、`FrameOutput` 增加 `int64_t` 纳秒时间戳字段。
  - [ROSWrapper.cpp#L817-L894](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L817-L894) 的 `sync_measure()` 按整数纳秒 `stamp_ns <= end_time_ns` 弹出样本；若末条样本未精确命中 `end_time_ns`，则以左侧样本（本帧末条或上一帧记录的 `last_synced_imu_`）与 `imu_buffer_.front()` 右侧真实样本线性插值生成精确位于 `end_time_ns` 的虚拟 IMU 样本加入 `meas.imu`，并将右侧真实样本保留在 `imu_buffer_` 队首供下一帧使用；若文件尾缺少右侧样本则返回 `false` 记为尾帧。
  - [ESKF.cpp#L141-L152](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp#L141-L152) 新增 `SeedIntegrationAnchor(const IMUData&)`，在 `map_init()` 结束时以最后一条末端 IMU 建立积分起点，补齐静态初始化过渡到首帧 `stateProcess()` 时的首段积分。
  - [ESKF.cpp#L268-L355](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp#L268-L355) 的 `ESKF::Predict(const IMUData&)` 优先按整数纳秒差计算 `dt`。

### 3.2 车体系统一过滤、容量扩容、旋转正交化与雷达系输出

- **车体系近距过滤统一**：在 [super_lio.cpp#L261-L350](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L261-L350)（`map_init()`）与 [super_lio.cpp#L620-L645](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L620-L645)（`DownSample()`）两处均引入 `g_base_blind2` 车体系球面过滤（计算 $p_B = R_{B,I} p_I + t_{B,I}$，丢弃 $\|p_B\|^2 \le \text{base\_blind}^2$ 或 $\ge \text{maxrange}^2$ 的点），并将 `lio.output.blind` 与 `lio.sensor.blind` 下调至 `0.2 m`，消除原偏置 IMU 系 3.6 m 双重裁切对 Portal 箱体与近墙的破坏。
- **动态容量与无状态串扰**：在 [super_lio.cpp#L655-L670](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L655-L670) 中将 `effect_mask_`、`effect_knn_mask_`、`abcd_vec_`、`effect_knn_idxs_` 改为按当前帧点数动态扩容；将原先函数内 `static` 局部变量全部成员化；通过 `tbb::global_control` 支持 `lio.runtime.tbb_threads` 控制（离线基准设为 `1`）。
- **坡道初始原点与旋转正交化**：在 [super_lio.cpp#L254](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L254) 将初始位置设为 `state.p = state.R.R_ * (g_odom_robo.R_ * g_odom_robo.t_)`，确保任何倾斜起步姿态下车体初始原点均为 `[0, 0, 0]`；在 [ESKF.cpp#L190-L195](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp#L190-L195) 的 `ESKF::Update()` 中对 `R_` 执行双精度单位四元数重正交化，消除长序列单精度矩阵连乘产生的正交漂移。
- **统一帧输出**：[super_lio.cpp#L778-L826](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L778-L826) 的 `buildFrameOutput()` 以双精度外参计算车体位姿 $T_{O,B}$ 并将 `localization_cloud_`（可通过 `lio.output.deskewed_scan_source` 切选 `ds_undistort`）乘 $T_{I,L}^{-1}$ 还原回雷达系，值初始化输出 `PointXYZI` 保留真实 `intensity`，在 [super_lio.cpp#L829-L841](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L829-L841) 的 `Output()` 中同步供在线发布器与离线回调消费。

### 3.3 NCLT 点云精确解析与运动起步初始化

- **精确 20 字节布局解析**：[ROSWrapper.cpp#L719-L787](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L719-L787) 新增 `LID_TYPE::NCLT_NS = 8`，显式校验 `x/y/z`（`FLOAT32`）、`t`（`UINT32` 纳秒）及可选 `intensity`（`FLOAT32`）字段偏移和 `point_step`，使用 `std::memcpy` 解包并取全帧有效点最大时间 `max_t_ns` 计算 `end_time_ns`；同时把其余解析分支的 `end_time` 也统一改为全帧最大有效点时间。
- **运动起步初始化**：[super_lio.cpp#L163-L259](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L163-L259) 在 `kf_init()` 中使用双精度 Welford 算法在线统计首窗 IMU 均值与标准差；当启用 `lio.init.moving_start_enable` 且 `||mean_gyr||`、`||std_gyr||` 或 `||std_acc||` 任一超阈值时触发运动起步：
  1. 清零陀螺与加计偏置（`bg = 0, ba = 0`），对 `m/s^2` 量纲 IMU 保持 `imu_scale = 1.0f`，避免动态线加速度污染尺度；
  2. 通过 [ESKF.cpp#L107-L112](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp#L107-L112) 将初始速度标准差放宽至 `lio.init.moving_start_vel_std`（默认 `2.0 m/s`），避免原 `1e-4` 过紧方差锁死起步速度收敛；
  3. 在 [super_lio.cpp#L121-L137](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L121-L137) 与 [super_lio.cpp#L273-L327](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp#L273-L327) 中于首帧当场执行带陀螺反向旋转去畸变的单帧 `map_init()` 并立即进入 `stateProcess()`。

### 3.4 离线配对 MCAP 导出器与 CDR 确定性清零

- [super_lio_offline_export.cpp](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_offline_export.cpp) 以 `ROSWrapper(..., /*enable_io=*/false)` 顺序回放输入 bag（自动识别压缩字段并启用 `SequentialCompressionReader` 兼容 zstd 压缩的 NCLT SQLite3 包），将每帧 `FrameOutput` 写出为配对 MCAP（默认话题 `/rko_lio/frame` 与 `/rko_lio/odometry`，支持可选 GNSS 透传）、`odometry_tum.txt` 与完整 JSON 清单 `frontend_manifest.json`（含帧级对账、点数统计、`extrinsic_lidar2base_quat_xyzw_xyz`、刚体恒等式最大误差与 `moving_start_detected`）。
- 为消除 `rmw_fastrtps`（FastCDR）跳过 4 字节对齐填充区时残留堆字节导致的 `.mcap` 哈希漂移，在序列化每条 `PointCloud2` 与 `Odometry` 前显式预分配并对缓冲区执行 `std::memset(..., 0)`（[super_lio_offline_export.cpp#L349-L361](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_offline_export.cpp#L349-L361)）。

### 3.5 `lidarslam_core` Python 外部前端接入与 Portal 默认入口

- [live.py#L48-L135](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py#L48-L135) 新增 `_packed_cloud_xyz()`（解码 `PackedCloud` 雷达系 XYZ 供重定位窗口与变化检测）与 `_resolve_extrinsic()`（严格解析非空 7 元外参，消除无 `odometry_params` 时静默回退单位阵的风险）。
- [live.py#L176-L404](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py#L176-L404) 扩展 `Session(..., external_frontend=True)`：将统一解析的外参同步传递给 `BackendPipeline`、`KeyframeWindows` 与 `MapChanges`；新增 `add_frontend_pair(cloud, odom)` 校验精确纳秒一致与 `cloud.frame_id != odom.child_frame_id`，并按“先云后里程计”顺序通过公共 `_consume_pair()` 推进后端位姿与变化检测。
- [live.py#L709-L884](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py#L709-L884) 新增 `replay_frontend_input()`，复用 `SensorLog` 按 `(sec, nanosec)` 双向缓冲配对输入 MCAP，写出外部 `odometry_tum.txt` 并在 `session.json` 回填前端清单中的原始扫描/IMU/初始化/尾帧计数；[__main__.py#L110-L355](file:///home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/__main__.py#L110-L355) 将其暴露为 `python -m lidarslam live --frontend-input ...`。
- [run_portal_mapping.py](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/scripts/run_portal_mapping.py) 拆分 `raw_bag`（供未改动的 `evaluate_portal_update.py` 读取真值与夹具配置）与 `frontend_bag`，默认采用 `--frontend super_lio`（未传 `--frontend-bag` 时自动调用 `_auto_export_super_lio()` 并在 `append`/`update` 间复用），同时长期保留 `--frontend rko_lio` 一键回退。

### 3.6 ROS 2 在线并发加固与 `super_lio_slam.launch.py`

- **并发隔离**：[ESKF.h#L138-L154](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/include/lio/ESKF.h#L138-L154) 与 [ESKF.cpp#L115-L265](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp#L115-L265) 将高频前向预测状态与主滤波器完全隔离，由 `forward_mutex_` 保护并在主线程更新后原子刷新；[ROSWrapper.cpp#L377-L522](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp#L377-L522) 新增 `cb_process_` 回调组与 `lio.output.publish_high_rate_odom` 开关（关闭高频 odom 与 TF 时 `imuHandler()` 仅加锁入队），并将 IMU/LiDAR 队列深度与可靠性参数化；[super_lio_node.cpp#L22-L45](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_node.cpp#L22-L45) 将处理定时器绑定到 `cb_process_`（3 线程执行器）并每次唤醒最多连续排空 4 帧，同时在退出时输出帧级对账日志。
- **在线集成 Launch 与录包**：[super_lio_slam.launch.py](file:///home/di/lidar_slam-develop/lidarslam/launch/super_lio_slam.launch.py) 默认以 `publish_tf=false`、`publish_high_rate_odom=false`、`output_queue_depth=128` 启动 `super_lio_node`，通过纯 Python `derive_lidar2base_from_super_lio_yaml()`（Shepperd 四分支矩阵转四元数）自动推导 $T_{B,L}$ 注入 `graph_based_slam_node`，并将后端 `odom_input`/`cloud_input` 重映射至 `/lio/odom_lidar` 与 `/super_lio/deskewed_scan`。同步参数化 [record_backend_input.sh](file:///home/di/lidar_slam-develop/scripts/record_backend_input.sh) 支持录制并校验自定义双话题。

---

## 四、测试验证与门禁结果汇总

| 验证项 | 执行命令 / 测试对象 | 实测结果 |
|---|---|---|
| C++ 单元测试 | `ros2 run super_lio super_lio_unit_tests` | **10/10 PASS**（含 3 种末端插值、Portal/NCLT 外参、`NCLT_NS` 解析、运动起步初始化与多线程并发压力测试 `forward_ok=1995`） |
| ROS 2 启动与录包测试 | `PYTHONNOUSERSITE=1 python3 -m pytest lidarslam/test/test_super_lio_launch_config.py lidarslam/test/test_rko_lio_launch_config.py` | **21/21 PASS** |
| Python 实时/离线库单测 | `venv/bin/python -m pytest lidarslam_core/test/test_python_live.py` + 外部契约测试 | **4/4 PASS**（含原版 RKO 零回归） |
| 代码规范检查 | `ament_flake8` / `ament_pep257` / `ament_copyright`（新增 2 个 Python 文件） | **0 告警 / 0 错误** |
| 下游兼容性构建 | `./build.sh super_lio`、`./build.sh m_detector`、`colcon build --packages-select scanmatcher lidarslam --packages-ignore rko_lio` | 全部编译通过 |
| 前端 3 次字节级确定性 | Portal `visit_A`（`995` 对）与 NCLT `2012-01-15`（`3,830` 对，`897,165,861` 字节），单线程 `tbb_threads=1` | 两数据集 3 次导出 `.mcap` 与 `.tum` **100% 字节一致**（NCLT SHA-256 `5779097a...` / `88460c19...`），末端时间差 `0 ms`，刚体恒等式最大误差 `3.2–3.7e-6 m` |
| 后端 3 次字节级确定性 | `run_offline_determinism_check.sh`（Portal `visit_A` 与 NCLT `2012-01-15`） | 均 **`DETERMINISM_OK`**（`loop_edges.csv`、`trajectory_optimized.tum`、`registration_plugin_receipt.yaml` 3 次字节一致） |
| 地图包与 Autoware 校验 | `verify_map_bundle.py` + `verify_autoware_map.py`（全部 Portal 与 NCLT 会话/Store/在线导出目录） | 全部 **`MAP_BUNDLE_OK`** 与 **`PASS`** |
| Store 回滚字节一致 | Portal `RKO+Super`、NCLT `Super+Super` 与 NCLT `RKO+Super` 执行 `store rollback` + `store export` | 导出的 `map.pcd` 与各自基底图 **SHA-256 完全一致** |
| ROS 2 在线 3 倍速联调 | 隔离域 `ROS_DOMAIN_ID=74` 运行 `super_lio_slam.launch.py`（`RELIABLE` QoS）回放 Portal `visit_A` + `record_backend_input.sh` + `/map_save` | `/lio/odom_lidar` 与 `/super_lio/deskewed_scan` **`995/995` 零丢帧**；`83` 子图、`288,946` 点、MME `-3.0122 nats`、平面厚度 `0.0204 m`；录得双话题包经 `graph_slam_offline_runner` 复跑 2 次 **`DETERMINISM_OK`** |
| Portal 日常入口冒烟 | `run_portal_mapping.sh base <visit_A>`（默认 Super-LIO 自动导出）与 `--frontend rko_lio` 回退 | 两条路径均一次性成图并导出 `store/export/map.pcd` |

---

## 五、同数据对照指标（Super-LIO vs 原版 RKO-LIO）

### 5.1 Portal 受控双访（固定 [graph_slam_portal.yaml](file:///home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/config/graph_slam_portal.yaml)）

| 指标 | 原版 `RKO + RKO` | 全替换 `Super + Super` | 跨前端 `RKO + Super` |
|---|---:|---:|---:|
| 首访 / 复访 Store 系位置 RMSE | `0.1513 / 0.1673 m` | **`0.0735 / 0.0718 m`** | `0.1513 / 0.1637 m` |
| 首访 / 复访 SE(3) 对齐 RMSE | `0.0301 / 0.0385 m` | **`0.0245 / 0.0223 m`** | `0.0301 / 0.0245 m` |
| 首访 / 复访最大误差 | `0.2092 / 0.2265 m` | **`0.1417 / 0.1360 m`** | `0.2092 / 0.2133 m` |
| 旧箱体 A 清除率（`base -> update`） | `93.67%`（`600 -> 38`） | **`94.67%`**（`713 -> 38`） | `93.50%`（`600 -> 39`） |
| 新箱体 B 相对 `append` 保留率 | `100.00%`（`839/839`） | **`100.00%`**（`728/728`） | `100.00%`（`729/729`） |
| 控制墙相对 `append` 额外缺失 | `0`（`0.000%`） | **`0`**（`0.000%`） | `4`（`0.079%`） |
| 复访锚定时间 / 高度检查 `p95_dz` | `24.4 s` / `0.026 m` | **`18.6 s` / `0.006 m`** | `20.8 s` / `0.033 m` |
| 更新图 MME / 平面厚度均值 | `-2.5393 nats` / `0.0272 m` | **`-2.9721 nats` / `0.0201 m`** | `-2.1160 nats` / `0.0348 m` |

### 5.2 NCLT 真实跨周双访（固定 [lidarslam_mid360_rko_graph_walking.yaml](file:///home/di/lidar_slam_reproduction/configs/lidarslam_mid360_rko_graph_walking.yaml)）

| 指标 | 原版 `RKO + RKO` | 全替换 `Super + Super` | 跨前端 `RKO + Super` |
|---|---:|---:|---:|
| S1 / S2 原始前端里程计 RMSE | `0.3902 / 0.6268 m` | **`0.3101 / 0.3064 m`** | `0.3902 / 0.3064 m` |
| S1 / S2 前 5 s 运动起步 RMSE | `0.0686 / 0.1342 m` | **`0.0364 / 0.0521 m`** | — |
| S1 / S2 单会话优化 APE RMSE | `0.3746 / 0.3487 m` | **`0.3083 / 0.2929 m`** | `0.3746 / 0.2929 m` |
| S2 固定旧图 Store 系 3D RMSE / Max | `0.4906 / 1.4734 m` | **`0.4206 / 0.7483 m`** | **`0.3765 / 0.6650 m`** |
| S2 闭环边数 / 锚定墙钟耗时 | `1` 条 / `8.76 s` | **`2` 条 / `7.34 s`** | **`2` 条 / `6.37 s`** |
| 跨会话高度检查 `median_dz / p95_dz` | **`0.034 / 0.044 m`**（4 子图） | `0.090 / 0.187 m`（4 子图） | `0.075 / 0.179 m`（5 子图） |
| 变化检测体素（观测 / 保留 / 删除） | `517,444 / 156,180 / 21,527` | `548,803 / 215,744 / 16,580` | `563,072 / 197,110 / 21,012` |
| S1 基底图 MME / 平面厚度均值 | `-2.0880 nats` / `0.0395 m` | **`-2.2622 nats` / `0.0354 m`** | 同原版 S1 |
| S2 更新图 MME / 平面厚度均值 | `-1.3876 nats` / `0.0581 m` | **`-1.4036 nats` / `0.0579 m`** | **`-1.4087 nats` / `0.0568 m`** |
| 离线总墙钟（S1 / S2） | **`15.54 s / 40.93 s`** | `39.32 s / 76.29 s`（含单线程导出 `29.87 / 44.80 s`） | `15.54 s / 75.70 s` |

---

## 六、实施中发现并修复的真实问题与已知边界（供重点审核）

### 6.1 已在改造中定位并修复的 8 项问题

1. **`map_init()` 绕过 `DownSample()` 导致车身点进入初始 `ivox_`**：将 `lio.output.blind` 降至 `0.2 m` 后，静止起步前 4 帧未经过车体系过滤即写入初始局部地图；已在 `map_init()` 补齐一致的 `g_base_blind2` 与 `g_maxrange2` 过滤。
2. **`map_init()` 过渡到首帧 `stateProcess()` 的积分断锚**：`SetX()` 会清空 `last_imu_time_`，导致静态建图结束至首帧配准间丢失首段积分；已通过 `ESKF::SeedIntegrationAnchor(measures_.imu.back())` 补齐。
3. **`sync_measure()` 精确命中边界漏取**：原判断使用 `< end_time`，使恰好落在扫描末端的 IMU 被推迟到下一帧；已改为整数纳秒 `<= end_time_ns` 并在未命中时线性插值虚拟末端样本。
4. **NCLT 50 Hz IMU 运动起步与 ESKF 初始速度先验过紧**：原 `kf_init_imu_count_ >= 50` 会吞掉约 10 帧（1.3–1.4 m 位移），且 `P_vv = 1e-4`（$\sigma_v = 0.01\ \text{m/s}$）会压制首帧真实车速收敛；已实现可配置运动起步判定、零偏置、`vel_std = 2.0 m/s` 与首帧陀螺旋转去畸变单帧建图。
5. **长序列单精度 `SO3` 连乘正交漂移**：Portal 995 帧刚体恒等式最大误差达 `4.0e-4 m`；在 `ESKF::Update()` 增加双精度单位四元数重正交化后，Portal 与 NCLT 5,180 帧误差均稳定降至 `3.2–3.7e-6 m`。
6. **`rmw_fastrtps` CDR 对齐填充字节破坏长包 `.mcap` 确定性**：NCLT `"velodyne\0"`（9 字节）与 `"odom\0"`（5 字节）后的 3 字节 4 字节对齐填充区残留未清零堆内存，导致 3 次导出载荷完全一致但 `.mcap` SHA-256 不同；已在序列化前预分配并清零 CDR 缓冲区，并对输出 `PointXYZI` 值初始化清零。
7. **Linux 默认 208 KiB UDP 缓冲导致 `BEST_EFFORT` 高倍速丢帧**：3 倍速回放 Helios-32（单帧 971 KiB）在 `BEST_EFFORT` 下仅录得 `564/995` 帧；切换至 `RELIABLE` QoS 后同一 3 倍速联调达到 `995/995` 零丢帧。
8. **`lidarslam/CMakeLists.txt` 无条件链接 `g2o::types_slam3d_addons`**：在仅编译核心 `g2o` 组件的精简依赖环境下导致 CMake 失败，已改为按 `TARGET` 存在性按需链接。

### 6.2 已知短板、未变更项与后续建议

1. **离线两阶段总耗时与磁盘开销**：单线程确定性模式下 NCLT 离线总墙钟约为原版 `1.9–2.5` 倍且产生中间配对 MCAP；若离线允许非字节级确定性可放开 `tbb_threads`，而在线 ROS 2 为流式并行运行不受此限制。
2. **NCLT 运动起步跨会话高程残差**：`Super+Super` 与 `RKO+Super` 的 `store_height_check.p95_abs_dz_m` 分别为 `0.187 m` 与 `0.179 m`（原版 `0.044 m`），均远低于 `1.5 m` 门限，但首帧 5–6 条含动态加计样本的重力初值对纯 Z 向贴合仍有轻微影响，后续可评估在前数帧提高重力方向收敛权重。
3. **跨前端混用（`RKO+Super`）的局部地图锐度退化**：Portal 混用模式下更新图 MME 为 `-2.1160 nats`、平面厚度 `0.0348 m`、控制墙多缺失 `4` 体素（`0.079%`）；建议新建地图库统一采用 `Super+Super`，跨前端仅用于存量 RKO 地图库的平滑迁移过渡。
4. **许可证与合规边界待清查**：桌面 `Super-LIO-nx` 根 `LICENSE` 为 Apache-2.0，但 `super_lio/package.xml` 与 `basic/package.xml` 声明 GPLv3，且 `Manifold.h` 注释引用上游 BALM；在逐文件授权核查完成前，须继续维持当前进程外解耦形态，不将其纳入 `lidarslam` 默认构建依赖。
5. **既有上游边界**：`MapChanges.pending` 的 600 帧未锚定缓冲上限与重定位超过 20 个重叠子图的高度拟合分支均未在本次测试中被触发，后续在更长滞后锚定场景下需专项验证。

---

## 七、审核复核索引（主要产物路径）

- Portal 阶段 1 导出与确定性：[super_lio_stage1_20261203](file:///home/di/Desktop/SANJU_CAR_20261119-194343/maps/lidarslam_portal/super_lio_stage1_20261203)
- Portal 阶段 2 双访与跨前端实验：[super_lio_stage2_20261203](file:///home/di/Desktop/SANJU_CAR_20261119-194343/maps/lidarslam_portal/super_lio_stage2_20261203)
- NCLT 阶段 3 导出、Store 与门禁：[super_lio_stage3_20261203](file:///home/di/lidar_slam_reproduction/results/super_lio_stage3_20261203)
- ROS 2 阶段 4 在线联调与录包复跑：[super_lio_stage4_online_20261203](file:///home/di/Desktop/SANJU_CAR_20261119-194343/maps/lidarslam_portal/super_lio_stage4_online_20261203)
