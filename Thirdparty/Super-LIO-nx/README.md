# Super-LIO NX 建图与定位

本仓库基于 [Super-LIO](https://github.com/Liansheng-Wang/Super-LIO) 的 ROS 2 版本，面向山猫 M20 Pro 在 Jetson NX 上的实机建图与重定位。Super-LIO 是一种激光雷达—惯性里程计系统，通过紧凑地图结构实现实时状态估计；原项目论文为 *Super-LIO: A Robust and Efficient LiDAR-Inertial Odometry System with a Compact Mapping Strategy*。

以下命令均在 `/home/nvidia/scanplanner_test/Super-LIO-nx-scanplanner-port` 执行。

## 1. 目录与输入

目录应保持为：

```text
/home/nvidia/scanplanner_test/
├── Super-LIO-nx-scanplanner-port/
├── 3d_bbs/          # 3D-BBS 全局重定位
├── M-detector/      # 动态点过滤建图
├── dufomap-nx/      # PGO 地图离线动态点清理，可选
├── map_relocation/  # 定位使用的正式地图
└── bags/            # PGO 可选录包输出
```

实机输入为：

- 点云：`/rslidar_points`
- IMU：`/IMU`
- ROS 2：Humble

雷达驱动必须使用系统时间，雷达驱动配置中的 `use_lidar_clock` 应为 `false`。启动驱动后检查输入：

```bash
source /opt/ros/humble/setup.bash
ros2 topic hz /rslidar_points
ros2 topic hz /IMU
```

两路话题都应持续发布，再开始建图或定位。

## 2. 构建

### 2.1 Super-LIO 与 PGO

```bash
cd /home/nvidia/scanplanner_test/Super-LIO-nx-scanplanner-port
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

### 2.2 3D-BBS 定位依赖

```bash
cd /home/nvidia/scanplanner_test/Super-LIO-nx-scanplanner-port
cmake -S ../3d_bbs \
  -B ../3d_bbs/build-m20 \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=../3d_bbs/.local-install
cmake --build ../3d_bbs/build-m20 -j"$(nproc)"
cmake --install ../3d_bbs/build-m20

source /opt/ros/humble/setup.bash
BBS3D_PREFIX="$PWD/../3d_bbs/.local-install" \
colcon --log-base ../3d_bbs/ros2_test/log build \
  --base-paths ../3d_bbs/ros2_test \
  --build-base ../3d_bbs/ros2_test/build \
  --install-base ../3d_bbs/ros2_test/install \
  --symlink-install --packages-select ros2_test_rviz2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -Dgpu_bbs3d_PREFIX="$PWD/../3d_bbs/.local-install"
```

### 2.3 M-detector 静态建图依赖

仅在使用 `static` 建图模式时需要：

```bash
cd /home/nvidia/robot_relocation/M-detector
source /opt/ros/humble/setup.bash
source ../Super-LIO-nx/install/setup.bash
colcon build --symlink-install
```

### 2.4 DUFOMap 后处理依赖

仅在需要清理 PGO 地图动态点时构建：

```bash
cd /home/nvidia/robot_relocation/dufomap-nx
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
```

构建完成后回到 Super-LIO：

```bash
cd /home/nvidia/scanplanner_test/Super-LIO-nx-scanplanner-port
```

## 3. 建图

### 3.1 PGO 建图（推荐）

确认传感器已启动，然后运行：

```bash
./run_mapping.sh pgo
```

如需同时保存 `/IMU` 和 `/rslidar_points` 原始数据：

```bash
./run_mapping.sh pgo --record-bag
```

采集完成后按一次 `Ctrl+C`，不要立即关闭终端。脚本会依次完成 rosbag 写盘（如已启用）、保存 PGO 后端数据、生成优化地图并停止节点；随后自动运行离线 HBA，依据长时重访 Z 误差、终点闭合和局部连续性决定保留 HBA 或回退 PGO，最后使用自动选中的位姿生成二维栅格。无需输入 `y` 或 `n`，等待终端显示“地图输出完成”。

HBA 不在在线建图循环中运行，只在 PGO 节点停止后执行。默认参数为 3 层、8 线程、局部体素 2.5 米、全局体素 4.0 米、点云降采样 0.1 米。工具默认位于相邻的 `../hba_offline_validation`，也可通过环境变量 `HBA_ROOT` 指定。建图期间还会维护 `checkpoint_poses.txt` 防止异常中断丢失当前优化位姿；正常 Ctrl+C 保存成功后该检查点会自动删除，因此不会出现在完整会话产物中。

每次结果独立保存到：

```text
src/super_lio/map_pgo/<YYYYMMDD_HHMMSS>/
├── pgo_map.pcd          # PGO 优化后的三维地图
├── optimized_poses.txt  # 最终 PGO 位姿；HBA、地图重建和栅格生成的基线输入
├── keyframes.txt        # 原始局部关键帧位姿的逐帧日志，与 patches 一一对应
├── patches/             # PGO 关键帧局部点云
├── PCD/                 # Super-LIO 前端分片
├── dufomap_cleaned.pcd  # 选择 DUFOMap 后出现，使用最终选中的 PGO/HBA 位姿
├── 2d_grid.pgm          # Ctrl+C 收尾时按最终选中的 PGO/HBA 位姿自动生成
├── 2d_grid.yaml
└── hba_candidate/       # 仅在选择并保留 HBA 后出现
    ├── hba_map.pcd
    ├── optimized_poses.txt
    └── comparison.txt
```

生成该会话对应的二维栅格地图：

```bash
./run_save_2d_map.sh pgo
```

默认处理最新会话；也可指定会话，避免选错数据：

```bash
./run_save_2d_map.sh pgo src/super_lio/map_pgo/<YYYYMMDD_HHMMSS>
```

生成结果统一保存为会话根目录中的 `2d_grid.pgm` 和 `2d_grid.yaml`。自动 HBA 质量门通过时栅格使用 HBA 最终位姿；否则使用 PGO 位姿。

可选：单独运行 DUFOMap。DUFOMap 默认不参与 `run_mapping.sh pgo` 的 Ctrl+C 收尾；当前长时数据中删除比例很低，并可能误删植被、线缆和遮挡边缘等静态薄结构。仅在地图存在明确动态拖影、且准备人工核验输出时使用。默认使用 PGO 位姿；如需使用已保留的 HBA 位姿，可显式指定：

```bash
./run_dufomap.sh src/super_lio/map_pgo/<YYYYMMDD_HHMMSS>

./run_dufomap.sh src/super_lio/map_pgo/<YYYYMMDD_HHMMSS> \
  --pose-file src/super_lio/map_pgo/<YYYYMMDD_HHMMSS>/hba_candidate/optimized_poses.txt
```

两种方式都输出为会话根目录的 `dufomap_cleaned.pcd`。

### 3.2 M-detector 静态建图

```bash
./run_mapping.sh static
```

需要保存三维静态地图时，在另一个终端执行：

```bash
cd /home/nvidia/scanplanner_test/Super-LIO-nx-scanplanner-port
./run_mapping.sh save
```

确认服务返回 `success: true` 后再结束建图。结果位于 `src/super_lio/map_static/<YYYYMMDD_HHMMSS>/`，主要文件为 `static_map.pcd`、`2d_grid.pgm` 和 `2d_grid.yaml`。

如需重新保存最新会话的二维地图：

```bash
./run_save_2d_map.sh static
```

### 3.3 纯 Super-LIO 建图

该模式用于不启用 PGO 和动态点过滤的基线建图：

```bash
./run_mapping.sh superlio
```

正常结束后，可将最新会话的 `PCD/scans_*.pcd` 合并并按 0.25 米体素降采样：

```bash
./run_mapping.sh merge superlio
```

保存最新会话的二维地图：

```bash
./run_save_2d_map.sh superlio
```

`merge` 也支持 `static` 和 `pgo`，但它只合并 Super-LIO 前端分片，不等同于 M-detector 的 `static_map.pcd` 或 PGO 的 `pgo_map.pcd`。

## 4. 准备定位地图

定位默认读取同级目录：

```text
/home/nvidia/robot_relocation/map_relocation/
├── static_map.pcd
├── 2d_grid.pgm
└── 2d_grid.yaml
```

推荐从一次已完成并人工确认有效的 PGO 会话复制：

```bash
SESSION=src/super_lio/map_pgo/<YYYYMMDD_HHMMSS>
cp "$SESSION/pgo_map.pcd" ../map_relocation/static_map.pcd
cp "$SESSION/2d_grid.pgm" ../map_relocation/2d_grid.pgm
cp "$SESSION/2d_grid.yaml" ../map_relocation/2d_grid.yaml
```

若使用 DUFOMap 地图，将第一条复制命令改为：

```bash
cp "$SESSION/dufomap_cleaned.pcd" ../map_relocation/static_map.pcd
```

三维地图和二维地图必须来自同一次、同场景建图会话。确认 YAML 中引用的是同目录图像：

```bash
rg '^image:' ../map_relocation/2d_grid.yaml
```

期望值为 `2d_grid.pgm`。地图更新后还应在 RViz 中确认 PCD 与二维栅格的结构、方向和原点一致。

## 5. 定位

### 5.1 3D-BBS 全局重定位（推荐）

先确认 `/rslidar_points` 和 `/IMU` 正常，再运行：

```bash
./run_relocation.sh bbs
```

默认配置为：

- 三维地图：`../map_relocation/static_map.pcd`
- 二维地图：`../map_relocation/2d_grid.yaml`
- 点云：`/rslidar_points`
- IMU：`/IMU`
- 实机时间：`use_sim_time:=false`
- RViz：开启

需要使用其他地图或关闭 RViz 时：

```bash
./run_relocation.sh bbs \
  map_path:=/绝对路径/static_map.pcd \
  map_yaml:=/绝对路径/2d_grid.yaml \
  rviz:=false
```

3D-BBS 给出全局粗位姿后，Super-LIO 接管连续定位。验收时必须同时满足：

1. RViz 中三维地图与当前雷达点云在建筑边界、道路和固定结构上重合；
2. 二维地图方向、机器人位置与真实场景一致；
3. 机器人移动后位姿连续，没有跳变或明显漂移。

BBS 分数只能作为匹配指标，不能单独证明物理位置正确。

### 5.2 纯 Super-LIO 定位

仅在已知初始位姿时使用。先在 `src/super_lio/config/relocation.yaml` 中设置：

- `lio.map.map_path`：三维地图绝对路径；
- `lio.relocation.init_pose`：`[x, y, z, roll, pitch, yaw]`。

修改配置后重新构建并启动：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select super_lio
./run_relocation.sh superlio
```

同样按 RViz 中地图、实时点云与真实位置的几何一致性验收。
