# 用同一段行驶记录回放四种 SLAM 后端

[English](../REPLAY.md) · **简体中文** · [项目报告](../../README.zh-CN.md) · [下载与校验](DOWNLOAD.md) · [版本历史](HISTORY.md)

在一次全程回放中，把 RTAB-Map 的优化器从 g2o 切换到 TORO，协方差告警从 **353 条降到了 0 条**，地图上的已知栅格却也**减少了 32,333 个**。下一步该依据哪个结果做决定？

我们保留了 g2o 继续测试。两种优化器处理协方差的方式不同，告警数本身无法说明位姿估计是否改善。固定路线和传感器输入后，我们可以把排查范围缩小到算法配置和运行过程。

> **证据范围。** 下文两张回放结果表和实车观察来自 **2026 年 11 月 24 日**的项目笔记。本次归档中没有当时的回放输出目录、回放日志和精确的配置哈希。我们直接读取了公开的 7 月 bag，重新核对了输入数量。文末命令使用现有代码和参数发起一组新的对照。

[实验笔记数据表](../../reports/replay_notes_20261124.csv)中的空白字段表示笔记未记录相应指标。

## 1 · 各后端收到了哪些输入？

[7 月 24 日会话总表](SESSIONS.md#2026-07-24)中有多次会话保存了可用地图。我们选择 `20260724_121038_cartographer_gear1`，因为它还录到了激光、里程计、惯性测量和两种坐标变换话题。当天 12:22:25 的 RTAB-Map 和 12:33:10 的 GMapping 录制均缺少 `/odom` 消息。

| 录制话题 | 前 35 秒 | 全程 |
|---|---:|---:|
| `/scan` | 261 | 1,510 |
| `/odom` | 350 | 2,009 |
| `/imu/data` | 350 | 2,007 |
| `/tf` | 2,208 | 12,607 |
| `/tf_static` | 700 | 3,909 |

计时从这五个话题中的第一条消息开始。[回放工具](../../research/optimization/replay_slam.py)通过 `/clock` 发布仿真时钟，预先准备静态坐标变换，并滤除涉及原始 `map` 坐标系的变换。这样每种后端都能独立估计自己的地图坐标系。表中统计的是过滤前保存的消息。工具不会转发行驶指令。

<details>
<summary>无需 ROS，独立核对五个话题的输入数量</summary>

在仓库根目录中使用 Python 3.10 或更新版本，[下载 7 月 24 日归档](DOWNLOAD.md)。

```bash
python tools/download_raw_data.py --dataset field_20260724 --extract
```

在同一目录下运行以下 Python 代码。它以只读方式打开该会话唯一的 SQLite 文件，依次输出话题名、前 35 秒消息数和全程消息数。

```python
from pathlib import Path
import sqlite3

bag = Path("field_sessions/20260724_121038_cartographer_gear1/bag")
db, = bag.glob("*.db3")
wal = db.with_name(db.name + "-wal")
if wal.exists() and wal.stat().st_size:
    raise ValueError("This example requires a closed bag with an empty or absent WAL")
conn = sqlite3.connect(db.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
query = """
WITH inputs AS (
  SELECT t.name, m.timestamp
  FROM messages AS m JOIN topics AS t ON m.topic_id = t.id
  WHERE t.name IN ('/scan', '/odom', '/imu/data', '/tf', '/tf_static')
)
SELECT name, SUM(timestamp <= (SELECT MIN(timestamp) FROM inputs) + 35000000000),
       COUNT(*)
FROM inputs
GROUP BY name ORDER BY name
"""
for topic, first_35s, total in conn.execute(query):
    print(topic, first_35s, total)
conn.close()
```

</details>

## 2 · 前 35 秒，四种后端能否出图？

笔记记录了各次回放使用独立的 ROS 域，同时隔离网络和 DDS 共享内存。四种后端在相同的输入时段内均生成了地图。

| 后端 | 地图尺寸（栅格数） | 地图消息 | 扫描过滤器丢弃日志条数 | g2o 协方差告警 |
|---|---:|---:|---:|---:|
| GMapping | 800 × 800 | 24 | 1 | 0 |
| Cartographer | 273 × 392 | 42 | 0 | 0 |
| SLAM Toolbox | 150 × 378 | 43 | 9 | 0 |
| RTAB-Map 2D LiDAR | 340 × 425 | 44 | 0 | 44 |

Cartographer 导出了 `map.pbstream`，SLAM Toolbox 序列化了位姿图。地图尺寸受各后端分配栅格空间的方式影响。过滤器日志只统计有记录的丢弃事件，可能遗漏未写入日志的情况。这两项都无法用于定位精度排名。

第二次 RTAB-Map 回放将 `RGBD/OptimizeFromGraphEnd` 设为 `false`，仍有 **45 条**协方差告警。两次短回放在启动时各出现一次 TF 时间外推告警，数据库里均只有相邻节点约束。短时间窗口很难观察空间回访，因此下一步使用了完整录制。

## 3 · 全程 202.2 秒，比较三组 RTAB-Map 配置

笔记记录的 RTAB-Map 版本是 0.21.1，当时可用的优化器包括 g2o 和 TORO。每组均输入 1,510 帧激光和 2,009 条里程计消息。

| 笔记记录的配置 | 协方差告警 | 空间邻近约束（记录数 / 无向节点对） | 已知栅格 | 子进程 CPU 时间 |
|---|---:|---:|---:|---:|
| 当时使用的 g2o | 353 | 148 / 74 | 47,005 | 75.0 秒 |
| 改用 TORO | 0 | 4 / 2 | 14,672 | 80.9 秒 |
| g2o，关闭多扫描合并匹配 | 354 | 148 / 74 | 26,641 | 75.3 秒 |

**怎样看待零告警？** 11 月笔记将 TORO 的零告警归因于它跳过了触发 g2o 告警的边缘协方差计算。可以参考 [g2o 实现](https://github.com/introlab/rtabmap/blob/master/corelib/src/optimizer/OptimizerG2O.cpp)和 [TORO 实现](https://github.com/introlab/rtabmap/blob/master/corelib/src/optimizer/OptimizerTORO.cpp)。这些源码链接会随上游更新，无法据此确定车载编译版本的精确实现。

两次 g2o 回放的去重节点对数相同，地图覆盖范围却不同。工具把占用值大于或等于零的栅格计为已知。[类型 2 的连接](https://github.com/introlab/rtabmap/blob/master/corelib/include/rtabmap/core/Link.h)表示空间邻近约束。[去重查询](HISTORY.md)将每对节点的正反方向合并计数，同一次物理回访仍可能产生多对约束。CPU 时间统计的是子进程消耗的处理器时间。若要比较定位精度，还需要独立测量的参考轨迹。

## 4 · 如何发起一组新的对照

1. **准备数据。** 在仓库根目录中使用 Python 3.10 或更新版本运行 `python tools/download_raw_data.py --dataset field_20260724 --extract`。按上文核对输入数量。
2. **准备隔离的 Linux 环境。** 在 ROS 2 Foxy 容器里加载工作空间，确认已安装所选后端。使用与实车分开的网络和 IPC 命名空间，并选择一个未被占用的非零 ROS 域。示例使用 73。脚本会检查域编号，容器隔离需另外配置。RTAB-Map 还需要 `rtabmap_slam`、`rtabmap_msgs`、ROS Python 接口、NumPy 和 pySerial。
3. **先做一次短回放。** 在该环境的仓库根目录开始操作，进入 `research/` 再运行模块，以便导入同目录下的监督器和结束流程模块。每次使用新的输出目录。

```bash
cd research
export ROS_DOMAIN_ID=73
bag=../field_sessions/20260724_121038_cartographer_gear1/bag
python3 -m optimization.replay_slam \
  --bag "$bag" --algorithm rtabmap --duration 35 --rate 1 \
  --config optimization/baseline/rtabmap_r2.yaml \
  --out ../audit_output/replay/rtabmap-15-35s
```

若要切换后端，需要同时修改 `--algorithm`、`--config` 和 `--out`。下表中的路径均相对于 `research/`。

| `--algorithm` | 可用的 `--config` |
|---|---|
| `gmapping` | [optimization/baseline/slam_gmapping.yaml](../../research/optimization/baseline/slam_gmapping.yaml) |
| `cartographer` | [rosmaster_carto.lua](../../research/rosmaster_carto.lua) |
| `slam_toolbox` | [slam_toolbox_r2.yaml](../../research/slam_toolbox_r2.yaml) |
| `rtabmap` | [optimization/baseline/rtabmap_r2.yaml](../../research/optimization/baseline/rtabmap_r2.yaml) 或 [rtabmap_r2.yaml](../../research/rtabmap_r2.yaml) |

**比较现存的两份 RTAB-Map 参数。** 基线中 `RGBD/ProximityPathMaxNeighbors` 为 `15`，研究目录中的版本为 `1`。两份文件选择了相同的优化器，适合比较邻域设置的影响，无法还原当时的全部三组配置。继续在同一终端中操作，省略 `--duration` 即可回放全程。

```bash
python3 -m optimization.replay_slam \
  --bag "$bag" --algorithm rtabmap --rate 1 \
  --config optimization/baseline/rtabmap_r2.yaml \
  --out ../audit_output/replay/rtabmap-15-full

python3 -m optimization.replay_slam \
  --bag "$bag" --algorithm rtabmap --rate 1 \
  --config rtabmap_r2.yaml \
  --out ../audit_output/replay/rtabmap-1-full
```

**检查结果。** 同时查看程序退出状态、`nodes.log` 和 `metrics.json`。先核对 `published`、`map_messages` 和 `known_cells`，再解释 `negative_hessian_index_warnings` 和 `scan_drops`。失败的运行也可能留下指标文件。原始占用值保存在 `map.npy`，渲染后的地图见 `map.pgm`。如果生成了 `finalization.json`，还可以核对服务响应与文件检查结果。每次实验应保留程序复制的配置文件、它的 SHA-256、Git 提交、后端编译版本和输出目录。

## 5 · 同一天实车上发生了什么？

笔记显示，ROS 2 Foxy 底盘、IMU 和 EKF 节点在运行，建图处于待机状态。USB 列表中有 Orbbec 相机和底盘串口，未识别 A1 转接器和手柄接收器。预检返回 `/dev/rplidar unavailable`。遥测电压约为 9.8–9.9 V，存储卡余量约 5.5 GiB。底盘串口遥测一度中断，驱动自动重启后通过了 4 秒健康检查。中断原因尚未确定。

记录还提到，当时已备份并更新[监督器](../../research/slam_supervisor.py)，加入输入检查、重试处理和部分地图状态。RTAB-Map 位姿图解析函数只接受具有有效位置的机器人位姿，并合并正反方向的重复边。在一次单独的隔离测试中，它收到 25 条图消息，最终得到 25 个优化位姿和 24 条约束。车上验证了订阅关系。由于当时 A1 未就绪，新一次实车行驶中导出 `trajectory_optimized.csv` 和 `pose_graph_edges.csv` 的流程仍待验证。

9 月的相机试验也不在这次激光回放范围内。它的 bag 缺少同步图像流，[深度核查](../../reports/rgbd_audit.json)还发现 547 帧深度图全零。下一次 RGB-D 试验应先确认有效深度像素并录制同步帧，再用可重复的路线测量表现。

[返回项目报告](../../README.zh-CN.md) · [下载其他会话](DOWNLOAD.md) · [追溯原始故障](HISTORY.md)
