# Super-LIO 前端接入代码审核

审核对象为 2026-12-03 本机两个工作空间的源码、Humble 已安装导出器、Python 运行环境及实施总结引用的验收产物。上游仓库提供 RKO-LIO 和图后端的架构背景，本报告的实现判断以本机版本为准。[实施总结](./super-lio-frontend-migration-implementation-summary.zh-CN.md) · [上游仓库](https://github.com/rsasaki0109/lidar_slam)

## 审核结论

Portal 的 Super-LIO 首访建图、复访定位和变化更新均可复现。当前版本从原始数据重新导出后，旧箱体 A 清除了 95.93%，新箱体 B 的 725 个体素在更新图全部保留，对照墙相对仅追加地图额外缺失 0 个体素。可以继续使用这套已验证的参数。推广到新传感器、外部录包或已有实验目录前，建议先修复下列 P1 项。它们会导致原始输入或验收缓存被覆盖、带错外参的地图仍成功导出，或者节点启动后始终没有有效输出。

## P1　优先修改

### 1. 导出器可能删除原始输入；Portal 重跑可能改写已完成实验的输入

导出器先检查输入存在，随后在 `--overwrite` 下递归删除已有输出目录，最后才打开输入 bag。输入、输出指向同一目录，或输出目录包含输入目录时，原始数据会被删除；即使输入独立，后续读取失败也会丢失上一份有效导出。Portal 自动导出固定使用 `--overwrite`。重复运行同一个 `base` 时，脚本先写固定的 `_super_lio_frontend/base`，随后才因 `base` 已存在而报错。换包或换参数重试时，旧 Store 的输入回执可能指向另一份 MCAP。用临时目录和替身导出器验证，已有 `base` 时导出函数仍被调用一次，之后才抛出 `FileExistsError`。删除风险通过源码确认。[导出器删除操作](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_offline_export.cpp:177) · [输入 reader](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_offline_export.cpp:390) · [Portal 缓存路径](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/scripts/run_portal_mapping.py:112) · [阶段目录检查](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/lidarslam_portal/scripts/run_portal_mapping.py:128)

**修改及验收**：导出前检查规范化路径关系，保护原始 bag、参数和已有实验；先确认或独占实验阶段，再写独立的临时输出。验证消息和清单后发布新结果。用已有阶段、路径别名和导出中途失败做回归，核对原始包及旧产物哈希。

### 2. 外部回放会静默采用与导出清单冲突的外参

`replay_frontend_input()` 仅当调用方的 odometry 和 backend 参数均未提供外参，才使用 manifest 外参。后面的冲突检查只比较前两处。复现用 Portal 同三帧点云和位姿，manifest 指定平移 `(0.94, 0, 1.98) m`，向 backend 传单位阵。运行成功，实际采用单位阵，输出地图由 **10,421 点变成 8,851 点**。后端、重定位窗口和变化检测即使使用同一个数值，也可能一起采用错误标定。消息侧还只检查非单位阵时云帧与子帧不同，未比对清单声明的 LiDAR、body、odom 三个名称。[取值条件](/home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py:749) · [会话初始化](/home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py:208) · [帧校验](/home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py:384)

**修改及验收**：在外部前端入口集中解析三个来源，将显式给出的每组标定与 manifest 比对，允许四元数符号等价；有冲突时在创建地图前指出来源和差值。按已声明或首帧确定的坐标系校验后续消息。测试覆盖单位阵覆盖非单位阵、四元数反号和中途更换雷达帧。

### 3. 严格配对仍接受整对重复及帧间倒序

当前字典只保存尚未配齐的消息，一旦配对就弹出并立即提交。已处理时间戳没有记录，后到齐的旧帧也会直接进入后端。以真实 Portal 消息重新包装小型 MCAP，默认 `strict_pairing=True` 下得到下表。每个用例均生成地图并写出三个位姿，两个未配对计数均为 0。错误次序也进入 `KeyframeWindows` 和变化检测的数据入口。[配对循环](/home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py:803) · [提交顺序](/home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py:346)

| 测试 | 输出里程计时间序列（秒） |
|---|---|
| 三个正常帧 | 3.72、3.92、4.02 |
| 完整重发第一对 | 3.72、3.72、3.92 |
| 第二对先配齐 | 3.92、3.72、4.02 |

**修改及验收**：回放按 header 时间顺序交付完整帧；超过支持的乱序窗口时报告具体时间戳。在直接调用 `add_frontend_pair()` 的路径也要求时间严格递增。在等待队列设置上限，避免长期缺一路时缓存整包点云。上述两种异常和单侧重发、同帧内先 odom 后 cloud 均应有自动用例。

### 4. 在线入口允许使用无效雷达类型和零旋转矩阵，也允许后端跳过真实外参

`super_lio_param_file` 默认空，桌面节点的 `lidar_type` 默认 0，解析器对该值直接返回；LiDAR→IMU 标定的默认 12 项全部为 0，旋转部分也为零。仅指定传感器话题仍缺少必要配置。提供标定后，若误设 `lidar_frame:=base_link` 且车体外参非单位阵，在线发布器仍会把雷达系坐标贴上车体系标签，后端见同名即跳过 LiDAR→base 变换。离线导出器有同名检查，两个入口的行为不同。[启动参数](/home/di/lidar_slam-develop/lidarslam/launch/super_lio_slam.launch.py:354) · [类型默认值](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp:83) · [标定默认值](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp:152) · [云坐标与标签](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/super_lio.cpp:785) · [后端分支](/home/di/lidar_slam-develop/graph_based_slam/src/graph_slam_ros_adapter.cpp:1087)

**修改及验收**：启动前解析实际生效的节点配置，必需项包括已支持的雷达类型和合法刚体标定，检查数组长度、有限值及旋转矩阵。用同一规则验证在线与离线的帧名、显式后端外参与前端推导值。增加缺配置、错帧名和正常 Portal/NCLT 配置的启动测试。

## P2　其余需要修改的行为

| 问题与触发条件 | 建议修改及验收 |
|---|---|
| **CLI 的原始包位置参数破坏清单自动发现。** 只要传原始 LOG，CLI 就构造含 `raw_bag_path` 的非空字典，回放函数因此跳过包内 manifest。对带有效内置清单的三帧包，单用 `--frontend-input` 成功，补上原始 LOG 后报缺少外参。Portal 自动导出的清单通常还放在 `mcap/` 的上一级。[CLI](/home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/__main__.py:301) · [发现条件](/home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py:742) | 先加载明确指定或发现的清单，再核对原始路径、补充元数据。兼容导出器和 Portal 两种布局，避免误绑定同目录的其他包。 |
| **缺少原始话题，导出仍以成功退出。** 给当前导出器一个可正常打开、只含后端双话题的归档 MCAP，并传 Portal 参数，实际输出 `OK: written_pairs=0`，退出码 0。接错 topic 或传错包能污染自动导出流程。Portal 会在之后的回放或提交处失败。[过滤输入](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_offline_export.cpp:390) · [成功返回](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_offline_export.cpp:504) | 打开 bag 后先验证输入话题及类型。没有有效配对时返回明确失败，区分缺话题、初始化未完成和 IMU 覆盖不足，并保留诊断。 |
| **抽稀改变扫描末端。** `NCLT_NS` 在 stride 循环内求最大时间。按当前有效点条件重算真实 NCLT 首 150 帧，步长 2 有 3 帧提前，最大 553,000 ns；步长 32 有 35 帧提前，最大 6,083,000 ns。末端同时决定 IMU 插值和消息时间。现有两份验收 YAML 均用步长 1。[解析循环](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp:761) · [使用末端同步](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp:829) | 先从完整有效点确定帧时间，再选输出点，同查其他雷达分支。对同一原始帧断言调整抽稀只改变点数。NCLT 分支按连续本机字节序读取，若支持有组织或大端云，还需处理行填充和字节序，或显式拒绝。 |
| **配对里程计的 twist 与 ROS 消息约定不符。** 在线和离线均将 IMU 原点在 odom 系的速度写入已声明车体子帧的线速度，角速度留为零。转弯和非零杆臂时，融合或控制消费者会读到错误速度；本次图后端用 pose 建子图，已有地图结果仍可成立。[在线输出](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp:923) · [离线输出](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_offline_export.cpp:344) · [已有车体速度算法](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/ros/ROSWrapper.cpp:554) | 在公共帧输出中计算车体原点、车体系表达的线速度和角速度，采用转弯、非零杆臂的算例。若既有 SCAN-Planner 依赖历史语义，显式保留其专用接口。 |
| **高频预测在有处理延迟时会丢掉已到达的 IMU 细节。** 主滤波每次迭代更新都把前向快照退回扫描观测时刻。此时若 IMU 回调已经走到更晚时间，下一次预测会用端点跨越整段间隔；超过 0.2 s 的分支只更新时间和样本。锁解决数据竞争，尚未补算中间样本。仅影响启用高频 odom 或其 TF 的路径；这是代码推导，未做延迟轨迹实测。[刷新快照](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp:125) · [间隔判断](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp:222) · [迭代刷新点](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/lio/ESKF.cpp:426) | 观测最终收敛后发布快照，并用历史 IMU 从扫描末端重积分至最新时刻。测试用时变角速率、固定处理延迟，与顺序参考轨迹比对。 |
| **录包“ready”只证明两个话题都非空。** 不等长或时间戳互不匹配也能通过脚本。配对两路同时缺帧时，连数量相等都不能发现。归档中的低覆盖与高覆盖示例分别为 564/564、995/995。[校验代码](/home/di/lidar_slam-develop/scripts/record_backend_input.sh:150) | 分开报告数量、唯一时间戳配对数、重复和缺失。有生产端计数时另核覆盖率；把轻量非空检查和完整性检查的结论写清。 |

## 最终代码与验收数据的对应关系

阶段 2 的 Portal 回执明确指向阶段 1 的导出。以这份 MCAP 重跑 `base` 和 `update`，分别得到 995 和 886 个位姿，两阶段的 Store 导出 PCD 及 `trajectory_live.tum` 都与各自归档逐字节一致。再以当前安装的导出器、相同原始包和 YAML 重导出：首访仍是 995 对，时间戳一致，与阶段 1 的位置最大相差 **9.11 mm**。阶段 1 manifest 的刚体诊断为 **0.000415102 m**，本次为 **0.000003698 m**。当前首访独立导出两次，MCAP、TUM 各自逐字节一致。总体结果支持迁移；表中部分验收数字属于不同时间点的实现。[阶段 2 输入回执](/home/di/Desktop/SANJU_CAR_20261119-194343/maps/lidarslam_portal/super_lio_stage2_20261203/super_lio_controlled/base/input.json) · [阶段 1 清单](/home/di/Desktop/SANJU_CAR_20261119-194343/maps/lidarslam_portal/super_lio_stage1_20261203/visit_A_run1/frontend_manifest.json)

两次原始访问均用当前导出器生成 MCAP 后，用同一份 Portal backend YAML 依次跑 `base / append / update`、原仓库的真值及区域评估器和地图质量工具。地图质量工具两次报告字节相同。

| Portal 全 Super-LIO | 实施总结 §5.1 | 本次最终代码 |
|---|---:|---:|
| 首访 / 更新 Store 系位置 RMSE | 0.0735 / 0.0718 m | 0.0732 / 0.0713 m |
| 首访 / 更新 SE(3) 对齐 RMSE | 0.0245 / 0.0223 m | 0.0252 / 0.0222 m |
| 首访 / 更新最大位置误差 | 0.1417 / 0.1360 m | 0.1433 / 0.1316 m |
| 旧箱体 A 剩余 / 首访，清除率 | 38 / 713，94.67% | 29 / 713，95.93% |
| 新箱体 B 相对 append 的保留 | 728 / 728 | 725 / 725 |
| 控制墙相对 append 额外缺失 | 0 | 0 |
| 更新图 MME / 平面厚度均值 | −2.9721 nats / 0.0201 m | −2.9426 nats / 0.0201 m |

建议将归档清单与每次发布的原始包、配置、可执行文件和输出 MCAP 的摘要绑定，按版本列出指标。NCLT 的高度残差仍值得保留为观察项；实施总结中的 4–5 个重叠子图不足以单独确认初始化重力是原因。此次没有重跑 NCLT 全量轨迹与跨周更新，也没有把上表的改善外推到其他设备。

## 测试覆盖及实施总结应修订之处

- 本次运行桌面安装的 C++ 单测程序，10 项通过；目标仓库两份 launch 配置测试共 21 项通过；Python `test_python_live.py` 4 项通过。该 Python 文件测的是既有 RKO live 入口。外部配对、清单冲突和 Portal 已有目录重试应固化为回归测试。桌面 CMake 建立并安装单测可执行文件，建议注册到 CTest。实际运行环境为 Humble；本次在线 DDS 结论引用原录包及其确定性报告，未重新启动全套在线节点或做 Jazzy 构建。[Python 测试](/home/di/lidar_slam-develop/lidarslam_core/test/test_python_live.py:32) · [CMake 目标](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/CMakeLists.txt:125)
- 总结 §3.5 称 `session.json` 含原始扫描、IMU、初始化和尾帧计数。当前代码仅在运行 summary 回填部分计数，外部模式的 `imu_messages` 仍是会话直接收到的 IMU 数。Store 的 session 元数据只补 `frontend` 与 `raw_bag_path`；实查归档首访也是如此。建议显式保存导出清单摘要、原始 IMU/云计数、输出对数和丢帧原因，区分原始 bag 与配对流的计数。[写入逻辑](/home/di/lidar_slam-develop/lidarslam_core/python/lidarslam/live.py:475) · [实存 session.json](/home/di/Desktop/SANJU_CAR_20261119-194343/maps/lidarslam_portal/super_lio_stage2_20261203/super_lio_controlled/base/store/sessions/0000/session.json)
- 刚体恒等式诊断的两侧从同一个已导出点 `p_L` 出发，可验证链式外参和姿态的一致性。如果输出点本身被错误地保留在 IMU 系，两侧仍可能同时成立。建议额外抽取生产路径中去畸变后的原始 `p_I`，与同索引的实际输出 `p_L` 独立比较，分别覆盖 `localization` 与 `ds_undistort`。[导出诊断](/home/di/Desktop/SANJU_CAR_20261119-194343/src/localization/robot_relocation/Super-LIO-nx/src/super_lio/src/apps/super_lio_offline_export.cpp:306)
- 本地复核产物存于临时目录；核心数值已列在本报告中，清理临时目录后仍可查阅。[当次区域与真值评估](/tmp/superlio-review-qWBmx531/current_all/update_evaluation.json) · [地图质量报告](/tmp/superlio-review-qWBmx531/current_quality/run1/map_quality_report.yaml) · [最终导出清单](/tmp/superlio-review-qWBmx531/reexport/frontend_manifest.json)

建议按“先保护数据和标定，再校正帧顺序和启动参数，最后更新基准”的顺序提交修改。每项合并后，可用相同的 Portal 原始双访和 NCLT 回归数据复核，保留 RKO 回退作为对照。
