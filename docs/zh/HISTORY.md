# ROSMASTER R2 建图系统的版本演进与故障实录

[English](../HISTORY.md) · **简体中文** · [项目报告](../../README.zh-CN.md) · [回放对照](REPLAY.md) · [会话总表](../../reports/field_sessions.csv)

7 月 22 日，监督器保存了 SLAM Toolbox 的地图，将会话标为 `complete`。录制程序收到了 420 帧激光，轨迹却只有 3 个点。翻到[节点日志](../../scan_archives/20260722_latest/20260722_003226_slam_toolbox/nodes.log)，才发现建图进程在概率搜索时发生了致命异常。

这次实验揭示了一个贯穿项目的问题。传感器录制、建图计算和文件导出各自都有可能中断。要判断一次实验是否成功，需要分别检查这三个环节。本文从 ROS 1 的第一批地图写到 ROS 2 实车采集和后续回放，沿用[原始问题台账](../ISSUES_AND_FIXES.md)中的 **SLAM-001** 至 **SLAM-025** 编号，并在相应问题下补充后来的验证结果。

## 各版本保留了哪些证据？

| 发布日期（柏林时间） | 版本与提交 | 保留的内容 |
|---|---|---|
| 2026 年 6 月 29 日 | [v0.1.0-demo_test](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v0.1.0-demo_test) · `b24e46d` | ROS 1 GMapping 演示，使用命令速度补充里程计输入，导出地图和轨迹。 |
| 2026 年 7 月 3 日 | [v1.0.0-ros1-alpha](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v1.0.0-ros1-alpha) · `73b380c` | 迁移前的 ROS 1 硬件与启动问题排查。 |
| 2026 年 7 月 24 日 | [v2.0.0-ros2-mapping](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.0.0-ros2-mapping) · `31c2bb2` | ROS 2 四种激光建图后端、底盘检查、会话管理和位姿图导出。 |
| 2026 年 11 月 18 日 | [v2.1.0-research](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.1.0-research) · `bf7faed` | 5 组 ROS 1 地图、9 个 ROS 2 会话和校验文件。`patches/` 和 `systemd/` 的运行文件与 v2.0.0 相同。 |
| 2026 年 12 月 28 日 | [v2.2.0-research](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.2.0-research) | 中英双语实车报告、82 个会话目录、四份下载包和单独的 RGB-D 诊断。 |

实验、代码提交和版本发布可能发生在不同日期。例如 [`31c2bb2`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/31c2bb26f9339d903ebcff899ae55bd52a922d6d) 在 7 月 23 日提交，次日才发布。[早期发布记录](../../reports/historical_releases_20261118.json)还显示，ROS 1 版本虽然名称包含 alpha，GitHub 当时仍将其列为常规发布。

**[v2.2.0-research 实车档案清单](../../reports/field_manifest.json)共 82 个会话目录**，采集时间为 7 月 15 日至 9 月 15 日，**已包含** v2.1.0 的 9 个 ROS 2 会话。共找到 73 个 SQLite 格式的 bag，其中 70 个有消息，累计 62,098 帧激光。40 个目录标记为 `complete`，22 个标记为 `incomplete_no_map`，20 个没有记录状态。[统计汇总](../../reports/field_summary.json)中有 57 对地图文件，56 份可读，只有 54 份包含已知栅格。以 `20260715_151610` 为例，95,880 个栅格全部标为未知。地图文件可以正常打开，却没有提供可用的环境信息。

## 6 月至 7 月初 · 怎样判断第一批地图是否可信

**SLAM-001 · 车在动，里程计却一直为零。** 最初的地图出现放射状条纹，小车行驶时里程计没有反映运动。[演示版代码](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/tree/v0.1.0-demo_test)临时用命令速度估算运动，并加入轨迹记录。即使指令完全正确，车轮也可能打滑。要评估这种方法，应在同一时间段对照 `/cmd_vel`、实测轮速和外部参考轨迹。

**SLAM-002、SLAM-004 · 进程还在，地图已经停更。** ROS 1 中出现过节点仍可见、`/map` 却不再更新的情况。自动保存任务还会调用负责启停自身的启动脚本。[迁移记录](../../ROS_问题总结与迁移指南.md)描述了如何解除这层循环调用。7 月 4 日的 [`3904b75`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/3904b75) 将工程迁移到 ROS 2 Foxy。后续监督器分别检查建图进程退出和地图停更。

7 月的档案说明了为何要分开检查。7 月 23 日，`20260723_223553_slam_toolbox_gear1` 的停止原因为 `slam_process_exited`，退出码为 0，且已保存地图。7 月 24 日，四种后端中共 **6 次**会话以 `map_update_stalled` 结束，每个 bag 仍有 128 至 133 帧激光。仅凭地图停更无法确定雷达失效，仅凭进程退出也无法认定后端崩溃。

**SLAM-003 · 实际加载了哪种底盘模型？** 早期启动条件混用了 X3 与 R2 设置，记录中同时出现过 0.16 m 和 0.25 m 两种轴距。[R2 启动文件](../../patches/yahboomcar_bringup_R2_launch.py)和[里程计节点](../../patches/rosmaster_odom.py)明确了车型，节点默认轴距为 0.25 m。要完成标定，还要实测轴距、转向角和雷达安装位置。

## 7 月 15 至 23 日 · 将手柄、传感器和建图后端接入同一流程

[`c05efa0`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/c05efa0) 调整手柄与灯光提示。[`14f4a19`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/14f4a19) 增加建图监督器、雷达电机控制和实时显示。[`e7ebf86`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/e7ebf86) 接入 Cartographer 和离线回放时钟。7 月 20 日，[`1cfbb84`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/1cfbb84) 调整状态估计和启动流程，[`bfec5c5`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/bfec5c5) 加入 SLAM Toolbox 与 RTAB-Map。这些改动随后汇入 v2.0.0。

| 问题 | 当时的改动 | 下次验证重点 |
|---|---|---|
| SLAM-005 · 手柄接收器晚于系统启动 | [启动脚本](../../patches/ros2_bringup.sh)等待手柄设备出现并重试。 | 拔插后同时检查输入设备和实际按键事件。 |
| SLAM-006 · 未激活红灯被动画覆盖 | 驱动先关闭原来的灯效，再显示未激活状态。 | 观察手柄断开后是否恢复未激活灯态。 |
| SLAM-007 · 多个节点重复发布 | 启动时清理旧进程，明确手柄和坐标变换（TF）由哪些节点发布。 | 连续重启后，逐条检查 TF 的发布者以及底盘串口的占用者是否唯一。 |
| SLAM-008 · 屏幕上看不见墙 | 原来只显示占用值恰好为 `100` 的栅格，漏掉了很多 Cartographer 墙体。渲染器改为按阈值显示。 | 调整建图参数前，先对比原始栅格和屏幕图像。 |
| SLAM-009 · 低压事件后里程计和 TF 中断 | [健康检查](../../patches/robot_healthcheck.py)核对遥测与传感器消息。 | 同步记录电压、最后一条消息时间和停止原因。早期现象不足以标定低压阈值。 |
| SLAM-010 · 位姿大幅跳变 | [EKF 配置](../../patches/ekf_r2.yaml)采用实测前向速度和偏航角速度。R2 里程计跳过首帧积分，默认也跳过超过 0.25 秒的间隔。 | 对比暂停、重启和转弯过程中原始及融合后的运动估计。 |
| SLAM-011 · 读不到固件或电压 | 启动流程检查串口占用与数据接收。11 月检查读到了固件版本 3.5。 | 先核对设备占用和遥测新鲜度，再判断是否与固件有关。 |
| SLAM-012 · 会话名里的算法或档位不正确 | [监督器](../../patches/slam_supervisor.py)等待 0.5 秒收集状态话题，在启动时固定本次算法。 | 快速切换后，对照启动命令、目录、元数据和档位事件。 |

## 7 月 22 至 24 日 · 跨版本追踪故障

### SLAM-013 · SLAM Toolbox 的致命异常还会复现吗？

| 会话 | 观察结果 |
|---|---|
| `20260722_003226_slam_toolbox` | 录制 57.6 秒，420 帧激光，仅 3 个[轨迹点](../../scan_archives/20260722_latest/20260722_003226_slam_toolbox/trajectory.csv)。概率搜索出现致命异常。 |
| `20260723_231526_slam_toolbox_gear1` | 静止检查录得 561 帧激光并保存地图。[日志](../../scan_archives/20260723_validation/20260723_231526_slam_toolbox_gear1/nodes.log)没有出现相同的致命异常。 |
| `20260724_121821_slam_toolbox_gear1` | 录制 204.4 秒，1,550 帧激光。2,041 条实测前向速度中有 1,832 条非零。系统保存了 411 × 590 栅格地图和 340 个轨迹点，未再出现相同的致命异常。 |

[配置注释](../../patches/slam_toolbox_r2.yaml)提到 0.75 m 的搜索窗口曾引发问题。不过，`bfec5c5` 和 `31c2bb2` 两次提交的参数都已是 0.5 m。对比这两版代码可以确认队列设置和闭环阈值有变动，崩溃时实车使用的搜索窗口仍无法确定。后两次运行说明系统能完成这些场景。若要找出具体原因，需要对发生故障的同一段输入逐项修改参数并回放。

### SLAM-014、SLAM-018 · 一次零告警为什么不足以说明问题已经解决？

[7 月 22 日 RTAB-Map 日志](../../scan_archives/20260722_latest/20260722_003335_rtabmap/nodes.log)有 **629 条** `negative hessian index` 告警。[7 月 23 日的静止日志](../../scan_archives/20260723_validation/20260723_230953_rtabmap_gear1/nodes.log)中同类告警为 **0 条**。7 月 24 日的 `20260724_122225_rtabmap_gear1` 再次出现 **322 条**。该告警涉及末位姿协方差计算，后续实车记录表明问题仍需排查。

早期文本搜索曾把一条“视觉闭环检测将被禁用”的提示计为一次闭环。7 月 22 日的数据库只有类型 0 的连接。7 月 24 日的数据库有 238 条类型 2 的记录，按无向节点对去重后为 119 对。同一次物理回访也可能产生多对约束。要复核去重结果，可以只读打开 7 月 24 日该会话的 `rtabmap.db`，运行以下查询。

```sql
SELECT COUNT(*) AS distinct_pairs
FROM (
  SELECT DISTINCT MIN(from_id, to_id), MAX(from_id, to_id)
  FROM Link
  WHERE type = 2
);
```

### SLAM-015 至 SLAM-017 · 地图和轨迹能恢复到什么程度？

- **SLAM-015。** 7 月 22 日的 GMapping 会话留下了 1120 × 1024 地图，轨迹却为空。[显示程序](../../patches/map_kiosk.py)后来加入整图缩放，监督器增加了备用 TF 坐标系。7 月 24 日的 `20260724_123310_gmapping_gear1` 已保存 558 个轨迹点，但 bag 中没有 `/odom` 消息。挑选回放数据时应先检查实际录到的话题。
- **SLAM-016。** Cartographer 收到新约束后可以修订先前位姿。7 月 23 日静止验证的[在线轨迹](../../scan_archives/20260723_validation/20260723_231330_cartographer_gear2/trajectory.csv)有 2 点，[优化轨迹](../../scan_archives/20260723_validation/20260723_231330_cartographer_gear2/trajectory_optimized.csv)有 147 点。用两者首尾距离计算改善百分比，会把采样差异与优化效果混在一起。
- **SLAM-017。** 同一份 7 月 22 日 GMapping 导出中，会话元数据含 157 个 NUL 字节，bag 的 YAML 为空。[离线核查](../../reports/experiment_audit_20261117.json)仍从 SQLite 中读出 131,285 条消息。应保留原始文件，在副本上重建回放所需的元数据。

## 9 月与 11 月 · 扩充档案后，哪些判断有了变化？

**SLAM-019 · 怎样才算会话结束？** `requested` 只表示请求已发出。[结束流程模块](../../research/slam_finalization.py)分别检查响应、超时和必需文件。[11 月 24 日的记录](REPLAY.md)描述了更新后的监督器如何区分部分地图和完整导出。历史会话仍保留原始标签。

**SLAM-020 · 原有九次会话之外的相机试验。** 9 月 15 日第一次尝试 RGB-D 时，系统以 `sensor_health_lost` 结束。第二次 `20260915_220126_rtabmap_rgbd_gear1` 保存了 246 × 195 的地图。2,937 条实测前向速度均为零。原始 RTAB-Map 数据库有 547 行图像、深度、标定和激光数据，连接表为空。[归档清单](../../reports/field_manifest.json)将这份含相机图像的数据库与公开的 bag 分开列出。bag 中有 2,193 帧激光和相机参数，但缺少图像流及 `/rgbd_image` 消息，单凭该 bag 无法重现完整视觉输入。

[RGB-D 数据核查](../../reports/rgbd_audit.json)发现，**547 帧深度图解码后像素值全部为零**。已经生成的地图无法证明深度测量有效。日志中有 1,949 条 RGB 与深度时间差告警。**触发告警的配对**时间差中位数为 13.33 毫秒。下次行驶前，应先确认深度图中存在有效像素，记录同步帧，并统计全部配对的时间差。

**SLAM-021、SLAM-022 · 当前能做哪些比较？** [11 月回放对照](REPLAY.md)先为四种后端提供相同输入，再比较 RTAB-Map 参数组合。同输入有助于诊断告警，精度排名仍需要外部参考。每次新采集应在[实验记录](../templates/EXPERIMENT_RECORD.md)中保存实际部署版本、配置摘要和时间对齐方法。历史会话缺失的部署信息保留为未知。

**SLAM-023、SLAM-024 · 如何追溯证据？** [v2.1.0 归档清单](../../reports/raw_release_manifest_20261118.json)记录了早期样本的校验值。根据完整会话名可在[扩充后的总表](../../reports/field_sessions.csv)中查找对应记录。[Git 历史快照](../../reports/version_history_20261118.json)保留了早期开发过程。脚本内部版本、发布标签和会话目录名分别记录，不能相互代替。

**SLAM-025 · 小车已经开机，ROS 2 为什么没有运行？** 11 月 18 日，systemd 报告 `203/EXEC` 和权限不足。实车启动脚本的权限为 `0644`。备份后恢复文件所有者的执行权限（`0744`）并重启服务，ROS 2 恢复运行。脚本的 SHA-256 保持不变。[`fb3fc4c`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/fb3fc4c712a7e525b05a2fb5a849e682519ea76b) 还将可执行位写入 Git。实车脚本内容和仓库副本有所不同。[修复记录](../STARTUP_REPAIR_20261118.md)包含在目标设备上核对执行权限的方法。

[10 秒静态检查](../../reports/robot_startup_verification_20261118.json)中，IMU 和里程计约为 10 Hz，实测前向速度为零，三条 TF 均可查询。建图处于关闭状态，未检测到手柄。这次没有做驾驶、整机断电重启或现场建图试验。[11 月 24 日的现场笔记](REPLAY.md)另行记录了设备检查和隔离回放。

[返回项目报告](../../README.zh-CN.md) · [阅读回放对照](REPLAY.md) · [浏览所有会话](../../reports/field_sessions.csv)
