# Field session index

**English** · [简体中文](zh/SESSIONS.md) · [Project report](../README.md) · [Download and verify](DOWNLOAD.md)

The [v2.2.0-research release](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.2.0-research) covers **82 session directories** across eight dates. These include the nine ROS 2 sessions in v2.1.0. Select a date and download the archive listed there. Some dates share an archive.

Use the [session CSV](../reports/field_sessions.csv) for the full folder names and exact durations. The [summary](../reports/field_summary.json) groups results by date and algorithm.

[07-15](#2026-07-15) · [07-17](#2026-07-17) · [07-19](#2026-07-19) · [07-20](#2026-07-20) · [07-22](#2026-07-22) · [07-23](#2026-07-23) · [07-24](#2026-07-24) · [09-15](#2026-09-15)

### Reading the tables

- **Time and method** come from the folder timestamp and recorded algorithm. GMap, Carto, Toolbox, RTAB and RGB-D denote GMapping, Cartographer, SLAM Toolbox, RTAB-Map and RTAB-Map RGB-D. A trailing 1 or 2 is the gear in the folder name.
- **Status and stop** are separate metadata fields. Complete and No map correspond to `complete` and `incomplete_no_map`. Request means a stop was requested. Stall, Sensor, Exit and Shutdown indicate stalled map updates, a failed sensor health check, SLAM process exit and supervisor shutdown. A dash means unrecorded.
- **Scans and time** show the `/scan` count and span of all bag messages in seconds. No bag means no SQLite file. Empty means the bag contains zero messages.
- **Map** shows the grid dimensions in cells. Both means occupied and free cells are present. Free only means no occupied cells. Unknown means every cell is unknown. Empty means zero-byte files. Absent means no map pair. These checks do not measure accuracy.

## 2026-07-15

**12 sessions · 8,497 scans** · [Download field_20260715-20.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260715-20.tar.gz) (65.6 MB)

The 15:06:10 bag contains 24 scans, but both map files are empty. The grids at 15:16:10 and 15:25:53 contain only unknown cells.

| Time<br>Method | Status<br>Stop | Scans<br>Span | Map<br>Cells |
|---|---|---:|---|
| 13:59:30<br>— | —<br>— | No bag | Both<br>384×384 |
| 14:04:16<br>— | —<br>— | No bag | Both<br>960×608 |
| 14:36:59<br>— | —<br>— | 803<br>105.5 s | Both<br>608×608 |
| 15:06:10<br>— | —<br>— | 24<br>4.9 s | Empty |
| 15:06:22<br>— | —<br>— | No bag | Absent |
| 15:06:49<br>GMap | —<br>— | 1,822<br>246.0 s | Both<br>608×608 |
| 15:11:07<br>Carto | —<br>— | 1,799<br>241.7 s | Free only<br>523×529 |
| 15:16:10<br>Carto | —<br>— | 76<br>11.8 s | Unknown<br>282×340 |
| 15:17:12<br>GMap | —<br>— | 6<br>2.6 s | Both<br>384×384 |
| 15:20:09<br>GMap | —<br>— | 2,217<br>299.3 s | Both<br>896×832 |
| 15:25:53<br>Carto | —<br>— | 11<br>3.4 s | Unknown<br>73×62 |
| 15:26:03<br>Carto | —<br>— | 1,739<br>232.1 s | Free only<br>506×561 |

## 2026-07-17

**5 sessions · 6,073 scans** · [Download field_20260715-20.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260715-20.tar.gz) (65.6 MB)

All five GMapping directories contain maps with both occupied and free cells. None records a final status.

| Time<br>Method | Status<br>Stop | Scans<br>Span | Map<br>Cells |
|---|---|---:|---|
| 13:13:45<br>GMap | —<br>— | 2,411<br>315.4 s | Both<br>768×640 |
| 13:25:31<br>GMap | —<br>— | 335<br>37.0 s | Both<br>137×118 |
| 13:30:38<br>GMap | —<br>— | 1,133<br>155.6 s | Both<br>384×384 |
| 13:33:22<br>GMap | —<br>— | 1,061<br>145.1 s | Both<br>384×384 |
| 13:35:55<br>GMap | —<br>— | 1,133<br>154.5 s | Both<br>384×384 |

## 2026-07-19

**5 sessions · 2,380 scans** · [Download field_20260715-20.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260715-20.tar.gz) (65.6 MB)

At 18:26:05 the recorder captured 1,545 messages over 25.7 seconds. None came from `/scan`.

| Time<br>Method | Status<br>Stop | Scans<br>Span | Map<br>Cells |
|---|---|---:|---|
| 16:22:48<br>GMap | Complete<br>— | 179<br>25.5 s | Both<br>384×384 |
| 18:26:05<br>Carto | No map<br>— | 0<br>25.7 s | Absent |
| 18:30:07<br>GMap | Complete<br>— | 180<br>25.5 s | Both<br>384×384 |
| 18:31:30<br>Carto | Complete<br>— | 1,837<br>243.2 s | Both<br>43×56 |
| 18:38:29<br>GMap | Complete<br>— | 184<br>25.7 s | Both<br>384×384 |

## 2026-07-20

**20 sessions · 10,970 scans** · [Download field_20260715-20.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260715-20.tar.gz) (65.6 MB)

Compare the first three attempts. The first bag is empty, the second has 83 scans and the third directory has no bag. All three report the same status.

| Time<br>Method | Status<br>Stop | Scans<br>Span | Map<br>Cells |
|---|---|---:|---|
| 11:10:54<br>GMap | No map<br>— | Empty | Absent |
| 11:13:14<br>GMap | No map<br>— | 83<br>13.0 s | Absent |
| 11:13:34<br>GMap | No map<br>— | No bag | Absent |
| 11:32:00<br>GMap | Complete<br>— | 174<br>23.0 s | Both<br>384×384 |
| 11:38:35<br>Carto | Complete<br>— | 220<br>28.9 s | Both<br>54×68 |
| 12:35:19<br>Toolbox | Complete<br>— | 173<br>22.5 s | Both<br>41×55 |
| 12:36:51<br>RTAB | Complete<br>— | 196<br>25.5 s | Both<br>148×157 |
| 12:38:26<br>GMap | Complete<br>— | 120<br>15.6 s | Both<br>384×384 |
| 12:39:26<br>Carto | Complete<br>— | 119<br>15.5 s | Both<br>53×91 |
| 13:16:52<br>GMap | Complete<br>— | 531<br>69.1 s | Both<br>384×384 |
| 13:18:14<br>Toolbox | Complete<br>— | 157<br>20.7 s | Both<br>41×61 |
| 13:18:46<br>Carto | Complete<br>— | 423<br>55.1 s | Both<br>168×63 |
| 14:11:48<br>GMap | Complete<br>— | 3,205<br>437.2 s | Both<br>608×832 |
| 14:19:19<br>GMap | No map<br>— | 12<br>1.6 s | Absent |
| 14:19:31<br>Toolbox | Complete<br>— | 499<br>67.9 s | Both<br>223×112 |
| 14:20:50<br>Toolbox | Complete<br>— | 1,620<br>219.2 s | Both<br>95×203 |
| 14:24:40<br>RTAB | Complete<br>— | 506<br>69.9 s | Both<br>218×229 |
| 14:26:00<br>GMap | Complete<br>— | 941<br>127.2 s | Both<br>608×608 |
| 14:28:21<br>Carto | Complete<br>— | 1,991<br>268.9 s | Both<br>590×592 |
| 14:34:43<br>Carto | —<br>— | No bag | Absent |

## 2026-07-22

**6 sessions · 13,190 scans** · [Download field_20260722-23.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260722-23.tar.gz) (117.6 MB)

At 00:43:56 GMapping recorded 4,607 scans. Its bag metadata and trajectory CSV are empty. The scan count comes directly from SQLite.

| Time<br>Method | Status<br>Stop | Scans<br>Span | Map<br>Cells |
|---|---|---:|---|
| 00:20:22<br>RTAB | No map<br>Sensor | Empty | Absent |
| 00:22:39<br>Carto | Complete<br>Request | 4,071<br>559.1 s | Both<br>679×626 |
| 00:32:26<br>Toolbox | Complete<br>Request | 420<br>57.6 s | Both<br>171×127 |
| 00:33:35<br>RTAB | Complete<br>Request | 1,942<br>264.0 s | Both<br>579×574 |
| 00:38:28<br>Carto | Complete<br>Request | 2,150<br>291.6 s | Both<br>548×692 |
| 00:43:56<br>GMap | —<br>— | 4,607<br>624.4 s | Both<br>1120×1024 |

## 2026-07-23

**5 sessions · 9,204 scans** · [Download field_20260722-23.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260722-23.tar.gz) (117.6 MB)

The session that started at 22:35:53 was marked complete even though the SLAM process exited. Across all five sessions every recorded `linear.x` sample on `/vel_raw` was zero.

| Time<br>Method | Status<br>Stop | Scans<br>Span | Map<br>Cells |
|---|---|---:|---|
| 22:35:53<br>Toolbox 1 | Complete<br>Exit | 6,845<br>898.0 s | Both<br>43×69 |
| 23:04:04<br>GMap 1 | Complete<br>Request | 667<br>87.2 s | Both<br>800×800 |
| 23:09:53<br>RTAB 1 | Complete<br>Request | 705<br>94.3 s | Both<br>185×256 |
| 23:13:30<br>Carto 2 | Complete<br>Request | 426<br>55.5 s | Both<br>94×76 |
| 23:15:26<br>Toolbox 1 | Complete<br>Request | 561<br>73.4 s | Both<br>39×68 |

## 2026-07-24

**27 sessions · 9,591 scans** · [Download field_20260724.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260724.tar.gz) (53.0 MB)

Six sessions stopped after map updates stalled. For 12:16:46, keep the nonempty SQLite write-ahead log (`-wal`) beside the database. The bag has no `metadata.yaml`.

| Time<br>Method | Status<br>Stop | Scans<br>Span | Map<br>Cells |
|---|---|---:|---|
| 12:10:23<br>GMap 1 | Complete<br>Request | 10<br>1.3 s | Both<br>800×800 |
| 12:10:38<br>Carto 1 | Complete<br>Request | 1,510<br>202.2 s | Both<br>420×599 |
| 12:14:22<br>Toolbox 1 | No map<br>Stall | 131<br>17.4 s | Absent |
| 12:15:01<br>RTAB 1 | No map<br>Stall | 131<br>17.4 s | Absent |
| 12:15:26<br>GMap 1 | No map<br>Stall | 132<br>17.4 s | Absent |
| 12:16:46<br>Carto 1 | —<br>— | 108<br>14.2 s | Absent |
| 12:18:15<br>GMap 1 | No map<br>Request | No bag | Absent |
| 12:18:21<br>Toolbox 1 | Complete<br>Request | 1,550<br>204.4 s | Both<br>411×590 |
| 12:21:53<br>Toolbox 1 | Complete<br>Request | 24<br>3.3 s | Both<br>211×205 |
| 12:22:25<br>RTAB 1 | Complete<br>Request | 1,369<br>179.7 s | Both<br>426×541 |
| 12:25:39<br>Carto 2 | Complete<br>Request | 99<br>12.8 s | Both<br>283×288 |
| 12:26:13<br>Carto 1 | Complete<br>Request | 83<br>10.7 s | Both<br>268×231 |
| 12:26:32<br>Carto 2 | Complete<br>Request | 1,266<br>165.7 s | Both<br>426×627 |
| 12:29:33<br>GMap 2 | No map<br>Request | 5<br>0.7 s | Absent |
| 12:29:40<br>GMap 1 | No map<br>Request | 48<br>6.3 s | Absent |
| 12:29:57<br>GMap 1 | No map<br>Stall | 133<br>17.3 s | Absent |
| 12:31:09<br>GMap 2 | No map<br>Request | 102<br>13.3 s | Absent |
| 12:32:43<br>GMap 1 | No map<br>Request | No bag | Absent |
| 12:32:55<br>GMap 1 | No map<br>Request | Empty | Absent |
| 12:33:03<br>GMap 1 | No map<br>Request | No bag | Absent |
| 12:33:10<br>GMap 1 | Complete<br>Request | 2,289<br>311.0 s | Both<br>1024×800 |
| 12:38:29<br>GMap 1 | Complete<br>Request | 144<br>19.3 s | Both<br>1408×800 |
| 12:38:56<br>GMap 1 | Complete<br>Request | 73<br>9.7 s | Both<br>1440×800 |
| 12:39:16<br>Carto 1 | No map<br>Stall | 128<br>17.1 s | Absent |
| 12:39:58<br>Carto 1 | No map<br>Stall | 128<br>17.0 s | Absent |
| 12:40:33<br>Carto 2 | No map<br>Request | 21<br>2.7 s | Absent |
| 12:41:13<br>Carto 1 | No map<br>Request | 107<br>14.2 s | Absent |

## 2026-09-15

**2 sessions · 2,193 scans** · [Download field_20260915.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260915.tar.gz) (6.0 MB)

The second bag contains 13,536 CameraInfo messages and no recorded image or RGBDImage messages. The public archive excludes the camera database. See the [RGB-D checks](../reports/rgbd_audit.json).

| Time<br>Method | Status<br>Stop | Scans<br>Span | Map<br>Cells |
|---|---|---:|---|
| 22:00:12<br>RGB-D 1 | No map<br>Sensor | No bag | Absent |
| 22:01:26<br>RGB-D 1 | Complete<br>Shutdown | 2,193<br>293.7 s | Both<br>246×195 |

[07-15](#2026-07-15) · [07-17](#2026-07-17) · [07-19](#2026-07-19) · [07-20](#2026-07-20) · [07-22](#2026-07-22) · [07-23](#2026-07-23) · [07-24](#2026-07-24) · [09-15](#2026-09-15)

[Back to the report](../README.md) · [Download and verify](DOWNLOAD.md)
