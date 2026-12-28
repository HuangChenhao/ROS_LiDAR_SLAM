**English** · [简体中文](README.zh-CN.md)　|　[Session index](docs/SESSIONS.md) · [Data & checksums](docs/DOWNLOAD.md) · [Replay guide](docs/REPLAY.md) · [Version history](docs/HISTORY.md)

# ROSMASTER R2 · What a saved SLAM map can tell us

*Field report · Raspberry Pi 5 · ROS 2 Foxy · RPLIDAR A1 · [v2.2.0-research](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.2.0-research)*

On 22 July, our robot saved a map, recorded 420 laser scans and marked a run `complete`. Its entire trajectory had **three points**. The [mapper log](scan_archives/20260722_latest/20260722_003226_slam_toolbox/nodes.log) showed a fatal probability-search error. The recording lasted 57.6 seconds despite the mapper failure.

That incident changed how we evaluate a run. We now check three things independently. **What did the sensors record? Did the mapper keep updating? Can someone else reconstruct the result?** This report follows those questions through four LiDAR backends, two camera trials and a replay using the same input.

![Four occupancy grids and recorded tracks from 24 July, with a five-metre scale in each panel](docs/figures/july24.png)

*Four separate runs on 24 July 2026.* Navy marks occupied cells, white marks free space and grey marks unknown space. The orange line connects recorded positions from the green circle to the orange square. Cartographer uses its optimized trajectory. The other three use live estimates, which can disagree with the final grid. Each panel has its own origin and scale. [Rebuild the figure](docs/DOWNLOAD.md#figure) · [Download these runs](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260724.tar.gz)

<details>
<summary>View the ROSMASTER R2 platform</summary>

![ROSMASTER R2](https://github.com/user-attachments/assets/3168bf38-5a0a-41bb-ac9f-d82c93a987c3)

</details>

## 1 · What survived the field trials?

| Session directories | SQLite bags | Laser scans | Recorded span | Maps with known cells |
|---:|---:|---:|---:|---:|
| **82** | **73** | **62,098** | **139.2 min** | **54** |

We inventoried the robot backup taken on **18 November 2026**. Its sessions run from 15 July to 15 September. The [earlier release](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.1.0-research) covers nine of these same sessions and five separate ROS 1 map exports. The [24 November notebook](docs/REPLAY.md) adds replay results. No later on-robot inventory was available for this edition.

| Mode recorded in metadata | Sessions | Bags with scans | Scans | Maps with known cells | Labelled `complete` |
|---|---:|---:|---:|---:|---:|
| GMapping | 35 | 29 | 23,937 | 22 | 13 |
| Cartographer | 23 | 21 | 18,312 | 14 | 12 |
| SLAM Toolbox | 10 | 10 | 11,980 | 9 | 9 |
| RTAB-Map · 2D LiDAR | 7 | 6 | 4,849 | 5 | 5 |
| RTAB-Map · RGB-D + LiDAR | 2 | 1 | 2,193 | 1 | 1 |
| Algorithm unrecorded | 5 | 2 | 827 | 3 | 0 |
| **Total** | **82** | **69** | **62,098** | **54** | **40** |

Two details explain why these columns differ.

- **Recordings.** Seventy bags contain messages. One of those has no laser scans. All 73 SQLite files passed `quick_check`. We summed each recording’s first-to-last message span, including stationary checks, restarts and failures. Only 24 sessions captured wheel feedback. Twelve of those contain nonzero forward speed.
- **Maps.** We found 57 pairs of grid and configuration files. One pair was empty and two grids contained only unknown cells. Of the 54 remaining grids, 52 contain both free and occupied cells. The supervisor recorded 40 completions and 22 attempts without a map. Another 20 directories lack a status.

[Browse all 82 sessions](docs/SESSIONS.md) · [Filter the CSV](reports/field_sessions.csv) · [Inspect the counting rules](reports/field_summary.json)

## 2 · How the robot builds a map

The R2 has Ackermann steering. The [odometry node](patches/rosmaster_odom.py) estimates motion from chassis feedback. An [extended Kalman filter](patches/ekf_r2.yaml) combines motion and inertial measurements. The mapper uses the laser scans and the robot’s changing pose to place obstacles on a grid.

```mermaid
flowchart LR
    W[Chassis feedback] --> O[Odometry]
    O --> E[State estimate]
    I[IMU] --> E
    E --> S[Selected SLAM backend]
    L[RPLIDAR A1] --> S
    C[RGB-D camera] -. fusion mode .-> S
    S --> M[Grid and poses]
    M --> D[Live display]
    M --> A[Session directory]
    R[Recorder and logs] --> A
    L --> R
    E --> R
```

A [supervisor](research/slam_supervisor.py) coordinates the mapper, recorder and [display](patches/map_kiosk.py). It watches for missing sensor streams, process exits and a map that stops changing while the robot moves. The distinction matters. On 24 July, six sessions ended with `map_update_stalled` even though each bag held 128–133 laser scans.

The [version history](docs/HISTORY.md) traces the move from ROS 1 to ROS 2 and follows 25 engineering issues. The [research code](research/README.md) contains later checks and graph export work. Historical sessions do not all have configuration hashes, so we cannot assign today’s parameters to every archived run.

## 3 · Reading the four maps

| Run on 24 July | What we can verify | What to investigate |
|---|---|---|
| **12:10:38 · Cartographer** | 1,510 scans, 338 live samples and 786 optimized poses. The optimized path wraps around a central obstacle. | Use this bag for replay. It contains scans, odometry and both transform topics. |
| **12:18:21 · SLAM Toolbox** | 1,550 scans over 204.4 s and 340 positions. The July 22 fatal message did not recur here. | Repeat the original failing input to separate a parameter change from a different route. |
| **12:22:25 · RTAB-Map** | The live path crosses unknown cells. The database has 238 spatial proximity records for 119 distinct node pairs. The log contains 322 covariance warnings. | Compare graph poses with the final map. A node pair alone cannot establish a physical loop closure. |
| **12:33:10 · GMapping** | 2,289 scans and 558 positions. Metadata records four pose jumps. | Check the recording first. This bag and the preceding RTAB-Map example both lack `/odom` messages. |

The robot took different routes. Grid width, apparent smoothness and the gap between the first and last estimates cannot tell us which method located the vehicle most accurately. We would need repeatable routes and independently measured positions.

## 4 · What changed when we held the input fixed?

The November study replayed the **first 35 seconds** of the Cartographer recording through all four backends. Each input contained **261 scans and 350 odometry messages**. All four produced maps. On the full 202.2-second input, switching RTAB-Map from g2o to TORO reduced the logged covariance warnings from 353 to zero. At the same time, known cells fell from 47,005 to 14,672 and distinct spatial proximity pairs fell from 74 to two.

The [notebook table](reports/replay_notes_20261124.csv) records the figures for each configuration. We kept g2o for further tests. The optimizers handle covariance differently, so silence in one log cannot establish a fix. The [replay guide](docs/REPLAY.md) separates the recorded results from the input counts we can recalculate and shows how to run a new comparison.

## 5 · A depth camera that saved only zeros

The first September attempt stopped on a sensor-health check. The second saved a 246 × 195 map and 2,193 laser scans. All 2,937 forward-speed samples were zero. The RTAB-Map database contained 547 color images and 547 depth images. **Every pixel in every decoded depth frame was zero.** The database contained no graph links.

That observation narrows the next test. Inspect raw depth values first, then compare the synchronized messages with what the database stores. The bag has camera calibration messages but no image stream. We cannot tell at which stage depth was lost or attribute the map to successful fusion. The [diagnostic report](reports/rgbd_audit.json) contains aggregate measurements. The indoor camera database is excluded from the public downloads.

## 6 · Reproduce the inventory

From a clone of this repository, use Python 3.10 or later. These steps run offline after download and need no robot or ROS installation.

```bash
python tools/download_raw_data.py --dataset field --extract
python tools/audit_field_sessions.py --root field_sessions --out audit_output/field
```

Compare the generated files with [field_summary.json](reports/field_summary.json) and [field_sessions.csv](reports/field_sessions.csv). For the next experiment, retain the exact configuration, measure reference positions along a repeatable route and record each sensor stream before testing loop closure.

**Continue reading**　[Download one date](docs/DOWNLOAD.md) · [Replay a bag](docs/REPLAY.md) · [Trace a fault across versions](docs/HISTORY.md) · [中文报告](README.zh-CN.md)
