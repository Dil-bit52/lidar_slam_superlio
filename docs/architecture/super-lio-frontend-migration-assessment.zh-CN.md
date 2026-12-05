# Super-LIO 前端替换审核结论

## 结论

Gemini 的审核抓住了三个会直接影响替换结果的问题：Super-LIO 的 NCLT 运动起步、Portal 的双重近距过滤，以及扫描末端 IMU 积分缺失。原替换方案的总体架构仍然成立，但这三项需要在实施前加入硬性修复和测试。

## 已验证的问题

### NCLT 运动起步

该判断成立。根据本机两份 NCLT bag 和真值，首帧雷达时间起算，`2012-01-15` 前 1 秒位移约 `1.263 m`，`live2_base` 前 1 秒位移约 `1.434 m`。Super-LIO 的 `kf_init()` 至少累计 50 条 IMU 后，用均值估计陀螺零偏，并假定这段时间载体静止。随后 `map_init()` 连续吞掉 4 帧扫描，并将它们按同一个初始位姿写入局部地图。

这与 NCLT 的运动起步条件冲突，会污染初始偏置、重力方向和局部体素地图。NCLT 对照实验前需要增加运动起步分支，并验证零偏、初始姿态、首个有效输出时间和初始地图重影。审核中列出的最大瞬时角速度不能直接代替 RKO-LIO 的运动判据。RKO-LIO 使用初始化时间窗内的平均角速度向量模，还结合后续起步状态处理。

依据：[Super-LIO 初始化](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp:123)、[NCLT 真值](/home/di/lidar_slam_reproduction/datasets/nclt_raw/groundtruth_2012-01-15.csv)、[RKO-LIO 初始化逻辑](/home/di/lidar_slam-develop/Thirdparty/rko_lio/rko_lio/core/lio.cpp:746)

### Portal 双重近距过滤

该判断成立，但审核报告中的百分比必须限定统计区域和分母。Super-LIO 在 `ROSWrapper::stdMsgHandler()` 中先按雷达坐标系执行 `lio.output.blind` 过滤，去畸变后 `DownSample()` 又按 IMU 坐标系执行 `lio.sensor.blind` 过滤。`lio.sensor.enable_downsample` 当前只是读取参数，源码没有用它关闭体素降采样。

我按现有 Portal 区域评估器的箱体区域、Gazebo 真值和原始点云重新统计，以 RKO-LIO 的 `r_B > 2.5 m` 结果为分母，两道 `3.6 m` 过滤后，箱体 A 和 B 分别保留约 `38.4%` 和 `77.7%` 的点。再按 `filter_rate=3` 抽样后，分别约为 `12.8%` 和 `25.7%`。Portal 原始强度实测为全帧 `0.0`。

这说明 `3.6 m` 不适合作为 Portal 箱体和近墙变化检测的初始参数。应统一车体系的车身过滤口径，分别记录原始点、两次过滤后的点、配准点和输出点。复访 B 中，旧箱体 A 后方墙面的原始回波在当前两道过滤后仍保留约 `95.8%`，因此箱体表面点损失不能直接等同于旧箱体清除率。

依据：[过滤代码](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp:68)、[去畸变与降采样](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp:465)、[Portal 区域评估器](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/scripts/evaluate_portal_update.py:234)

### 扫描末端 IMU 积分缺失

该判断成立。`sync_measure()` 会等待 IMU 覆盖扫描末端，却只把末端及以前的真实 IMU 放进当前测量组。右侧第一条 IMU 遇到 `imu_time > end_time` 时直接退出。随后 ESKF 将观测时间推进到扫描末端，但实际状态仍停在末端之前，导致区间积分和帧尾去畸变存在缺口。

Portal B 的 891 帧中，扫描末端与前一条 IMU 的差值为 `6 ms` 的有 796 帧，为 `8 ms` 的有 95 帧。NCLT 两份 bag 以每帧点时间最大值计算，时差中位数约 `10 ms`，最大值分别约 `79.419 ms` 和 `50.022 ms`。审核报告将 NCLT 时差写成最高约 `19.3 ms`，这个统计口径不完整。

修复应在相邻真实 IMU 之间插值生成精确位于扫描末端的虚拟样本，将右侧真实样本留在缓冲区供下一帧使用。发布和归档应尽量透传原始整数纳秒时间，避免 double 往返造成时间戳漂移。测试覆盖末端命中 IMU、末端落在两条 IMU 之间和末尾缺少右侧 IMU 三种情况。

依据：[Super-LIO 同步器](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp:607)、[ESKF 积分](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp:212)

## Gemini 审核中成立但需要限定的内容

- Python 外部帧接入必须显式统一 `odometry_params`、后端参数和 `KeyframeWindows` 使用的雷达到车体外参。缺少前端参数中的外参时，`live.py` 的重定位窗口和变化检测会静默回退到单位阵。
- 外部输入应按纳秒时间戳配对，再按“云后里程计”顺序交给当前 `Session`，这样后端回调完成后才能把对应位姿交给 `MapChanges`。后端自身支持 cloud 或 odometry 任一方先到，因此“先云后里程计”是当前 Python 接口的实现约束，不是后端配对算法的普遍约束。
- Super-LIO 的 `Observe()` 使用 `tbb::enumerable_thread_specific` 做浮点归约。固定多个线程不能保证严格字节确定性。第一阶段应限制为单线程建立基线，再考虑固定分块归约。Super-LIO 使用 `float` 标量也确实需要纳入数百米以上轨迹的误差对照，但源码本身不能证明它必然造成明显退化。
- `super_lio_node` 无条件发布 `odom → base_link` TF，发布队列较浅，且 2 ms 定时器会与传感器处理竞争。在线接入应增加 TF 开关和可配置输出队列。回调组不能简单拆成可并行的两个 ESKF 写入者，接收回调应入队，由单一执行路径更新滤波器。
- `live.py` 的外部模式确实需要解耦 `_driver`，补齐外部轨迹、尾帧和前端统计，并让 Portal 的 `raw_bag` 与 `frontend_bag` 分开记录。当前本机 venv 使用已安装的 `lidarslam`，修改源码后需要重新安装或以 editable 方式加载。
- Super-LIO CMake 固定要求 PCL `1.12.1`。`super_lio/package.xml` 和 `basic/package.xml` 声明 GPLv3，源码还包含引用 BALM 的注释。进入默认发布路径前应完成许可来源核查。引用注释本身不足以单独证明文件的最终许可证归属。

## 需要修正的审核表述

- Portal B 的末端时差不是所有帧固定 `6 ms`，而是 `796` 帧为 `6 ms`、`95` 帧为 `8 ms`。
- NCLT 的 `end_time` 与前一条 IMU 的最大差值按原始点时间计算约为 `79.419 ms` 和 `50.022 ms`，不能概括成最高约 `19.3 ms`。
- 后端离线配对不是只能先云后里程计。`offline_pipeline.cpp` 使用两个按纳秒时间戳索引的 pending 容器，任一消息先到都可以等待另一条消息。
- ROS 后端同步队列默认值为 `100`，Portal 参数才设置为 `256`。邻接约束默认值为 `5`。
- 变化检测射线在端点前 `0.30 m` 处停止追踪自由空间。应将它理解为端点余量，不能描述成“端点前 0.30 m 的旧体素全部记为穿透”。

## 建议的实施顺序

1. 先修扫描末端插值和整数纳秒时间链路。
2. 用 Portal 受控双访修正并验证统一车身过滤，检查旧箱体、新箱体、箱后墙和控制墙。
3. 建立 Super-LIO 单线程离线输出和固定 MCAP，重复三次检查帧数、配对、轨迹和输入字节一致性。
4. 再处理 NCLT 运动起步、NCLT 专用点字段解析和长时间空窗。
5. 最后接入 Python `Session`、Store 更新和在线 ROS 入口，保留 RKO-LIO 回退路径。

原替换方案的职责划分、坐标变换链、ROS 后端复用方式、Store 重定位与变化检测接入方向仍可沿用。该审核结论只修正实施优先级、源码缺陷和统计口径。
