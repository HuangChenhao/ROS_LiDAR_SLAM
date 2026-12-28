# Replaying the same drive through four SLAM backends

**English** · [简体中文](zh/REPLAY.md) · [Project report](../README.md) · [Download and verify](DOWNLOAD.md) · [Version history](HISTORY.md)

In a full replay of one drive, switching RTAB-Map from g2o to TORO took the covariance warning count from **353 to zero**. The resulting map also had **32,333 fewer known cells**. Which result should guide the next experiment?

We kept g2o for further tests. The optimizers handle covariance differently. The warning count alone cannot show whether the estimated poses improved. The replay makes it possible to investigate that question while holding the recorded route and inputs fixed.

> **Evidence boundary.** The two results tables and hardware observations below come from the project notebook dated **24 November 2026**. The original replay output folders, logs and exact configuration hashes are unavailable in this archive. We checked the input counts directly against the published July bag. The commands below start a new comparison with the available code and parameters.

The [notebook CSV](../reports/replay_notes_20261124.csv) leaves unreported measurements blank.

## 1 · What went into the replay?

The [24 July index](SESSIONS.md#2026-07-24) contains several runs with useful maps. We chose `20260724_121038_cartographer_gear1` because it also recorded laser scans, odometry, inertial measurements and both transform topics. The 12:22:25 RTAB-Map and 12:33:10 GMapping recordings lack `/odom` messages.

| Recorded topic | First 35 s | Full recording |
|---|---:|---:|
| `/scan` | 261 | 1,510 |
| `/odom` | 350 | 2,009 |
| `/imu/data` | 350 | 2,007 |
| `/tf` | 2,208 | 12,607 |
| `/tf_static` | 700 | 3,909 |

The window starts at the first timestamp among these five topics. The [replay tool](../research/optimization/replay_slam.py) publishes simulated time on `/clock`, prepares the static transforms and removes transforms involving the original `map` frame. Each mapper can then estimate its own map frame. The table counts stored messages before filtering. The tool excludes driving commands.

<details>
<summary>Verify the five input counts without ROS</summary>

From the repository root, use Python 3.10 or later to [download the July 24 archive](DOWNLOAD.md).

```bash
python tools/download_raw_data.py --dataset field_20260724 --extract
```

Run this Python snippet from the same directory. It opens the single SQLite file read-only and prints each topic followed by the two counts.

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

## 2 · First 35 seconds, four backends

The notebook records separate ROS domains with network and DDS shared memory isolation. All four backends produced a map from the same input window.

| Backend | Grid size in cells | Map messages | Scan filter drop log entries | g2o covariance warnings |
|---|---:|---:|---:|---:|
| GMapping | 800 × 800 | 24 | 1 | 0 |
| Cartographer | 273 × 392 | 42 | 0 | 0 |
| SLAM Toolbox | 150 × 378 | 43 | 9 | 0 |
| RTAB-Map 2D LiDAR | 340 × 425 | 44 | 0 | 44 |

Cartographer exported `map.pbstream` and SLAM Toolbox serialized its pose graph. Grid size depends on how each backend allocates space. A filter log count measures reported events and may miss unlogged drops. Neither measure ranks localization accuracy.

A second RTAB-Map run with `RGBD/OptimizeFromGraphEnd=false` logged **45** covariance warnings. Both short RTAB-Map runs recorded one startup TF extrapolation warning each, and their databases contained only neighboring-node constraints. The short window gave little evidence about spatial revisits, so the next test used the whole recording.

## 3 · Full 202.2 seconds, three RTAB-Map configurations

The notebook identifies RTAB-Map 0.21.1 with both g2o and TORO available. Each run used 1,510 scans and 2,009 odometry messages.

| Configuration in the notebook | Covariance warnings | Spatial links, rows / unique pairs | Known cells | Child process CPU time |
|---|---:|---:|---:|---:|
| g2o as configured that day | 353 | 148 / 74 | 47,005 | 75.0 s |
| TORO | 0 | 4 / 2 | 14,672 | 80.9 s |
| g2o with multi-scan matching disabled | 354 | 148 / 74 | 26,641 | 75.3 s |

**How to read the trade-off.** The November notes attribute TORO’s silence to its omission of the marginal covariance calculation that triggered the g2o warning. The [g2o implementation](https://github.com/introlab/rtabmap/blob/master/corelib/src/optimizer/OptimizerG2O.cpp) and [TORO implementation](https://github.com/introlab/rtabmap/blob/master/corelib/src/optimizer/OptimizerTORO.cpp) are useful references. These moving source links do not identify the exact build on the robot.

The two g2o runs produced the same number of distinct node pairs and different map coverage. The tool counts a grid cell as known when its occupancy value is at least zero. [Type 2 links](https://github.com/introlab/rtabmap/blob/master/corelib/include/rtabmap/core/Link.h) represent spatial proximity constraints. The [deduplication query](HISTORY.md) counts each unordered node pair once. One physical revisit can generate many pairs. CPU time measures processor work in child processes. Accuracy would require a separately measured trajectory.

## 4 · Run a new comparison

1. **Prepare the data.** From the repository root, run `python tools/download_raw_data.py --dataset field_20260724 --extract` using Python 3.10 or later. Verify the input counts above.
2. **Prepare an isolated Linux environment.** Use a ROS 2 Foxy container with the workspace sourced and the chosen backend installed. Give it a private network and IPC namespace, separate from the robot. Use a dedicated, unused nonzero ROS domain. The example uses 73. The script checks the domain but does not create container isolation. RTAB-Map needs `rtabmap_slam`, `rtabmap_msgs`, the ROS Python interfaces, NumPy and pySerial.
3. **Run one short test.** Begin at the repository root inside that environment. Running the module from `research/` makes the local supervisor and finalization helpers importable. Use a fresh output directory for each run.

```bash
cd research
export ROS_DOMAIN_ID=73
bag=../field_sessions/20260724_121038_cartographer_gear1/bag
python3 -m optimization.replay_slam \
  --bag "$bag" --algorithm rtabmap --duration 35 --rate 1 \
  --config optimization/baseline/rtabmap_r2.yaml \
  --out ../audit_output/replay/rtabmap-15-35s
```

For another backend, change `--algorithm`, `--config` and `--out`. These paths are relative to `research/`.

| `--algorithm` | Available `--config` |
|---|---|
| `gmapping` | [optimization/baseline/slam_gmapping.yaml](../research/optimization/baseline/slam_gmapping.yaml) |
| `cartographer` | [rosmaster_carto.lua](../research/rosmaster_carto.lua) |
| `slam_toolbox` | [slam_toolbox_r2.yaml](../research/slam_toolbox_r2.yaml) |
| `rtabmap` | [optimization/baseline/rtabmap_r2.yaml](../research/optimization/baseline/rtabmap_r2.yaml) or [rtabmap_r2.yaml](../research/rtabmap_r2.yaml) |

**Compare the available RTAB-Map settings.** The baseline sets `RGBD/ProximityPathMaxNeighbors` to `15`. The research file sets it to `1`. Both select the same optimizer. This pair tests the neighborhood setting and cannot reconstruct all three historical configurations. In the same shell, omit `--duration` for full playback.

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

**Read the result.** Check the exit status, `nodes.log` and `metrics.json` together. Verify `published`, `map_messages` and `known_cells` before interpreting `negative_hessian_index_warnings` or `scan_drops`. A failed run can still leave metrics. Inspect `map.npy` for the raw occupancy values and `map.pgm` for the rendered grid. Where available, `finalization.json` records service responses and file checks. Keep the copied configuration, its SHA-256, the Git commit, backend build and output folder with each new result.

## 5 · What happened on the robot that day?

The notebook reports that ROS 2 Foxy chassis, IMU and EKF nodes were running with mapping idle. The Orbbec camera and chassis serial device appeared in the USB list. The A1 adapter and gamepad receiver were absent. The readiness check returned `/dev/rplidar unavailable`. Telemetry read about 9.8–9.9 V with about 5.5 GiB free on the card. A serial interruption cleared after an automatic driver restart and a four-second health check passed. The cause remained unknown.

The notes describe a backup and deployment of the [supervisor](../research/slam_supervisor.py) with input checks, retry handling and partial-map status. Its RTAB-Map graph parser accepts robot poses with valid coordinates and merges reversed edges. In a separate isolated test, it received 25 graph messages and ended with 25 optimized poses and 24 edges. The on-robot subscriptions were checked. Exporting `trajectory_optimized.csv` and `pose_graph_edges.csv` during a new drive remained unverified while the A1 was unavailable.

The September camera session also falls outside this LiDAR comparison. Its bag contains no synchronized image stream, and the [depth audit](../reports/rgbd_audit.json) found 547 all-zero frames. A future RGB-D test should first confirm valid depth pixels and record synchronized frames before measuring performance on a repeatable route.

[Back to the report](../README.md) · [Download other sessions](DOWNLOAD.md) · [Trace the original faults](HISTORY.md)
