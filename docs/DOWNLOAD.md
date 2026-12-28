# Download and verify the field archive

**English** · [简体中文](zh/DOWNLOAD.md) · [Report](../README.md) · [Session index](SESSIONS.md) · [Replay](REPLAY.md)

For a quick first look, start with **24 July**. The 53 MB download includes all four runs shown on the homepage and the input to the four-backend replay. For the full inventory, use all four archives below. GitHub’s source ZIP contains the code and reports. The recording files are separate [release assets](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.2.0-research).

| Package | Sessions | SQLite bags | Files | Bytes |
|---|---:|---:|---:|---:|
| [field_20260715-20.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260715-20.tar.gz) | 42 | 37 | 338 | 65,609,405 |
| [field_20260722-23.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260722-23.tar.gz) | 11 | 11 | 105 | 117,626,295 |
| [field_20260724.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260724.tar.gz) | 27 | 24 | 223 | 52,981,667 |
| [field_20260915.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260915.tar.gz) | 2 | 1 | 11 | 6,026,203 |
| **Total** | **82** | **73** | **677** | **242,243,570** |

## Recalculate all 82 rows

Use Python 3.10+ and allow about 2 GB of free space for the downloads, extracted files and temporary SQLite copies. No ROS environment is required. If you already have this release checked out, start at the third command.

```bash
git clone --branch v2.2.0-research --depth 1 https://github.com/HuangChenhao/ROS_LiDAR_SLAM.git
cd ROS_LiDAR_SLAM
python tools/download_raw_data.py --dataset field --extract
python tools/audit_field_sessions.py --root field_sessions --out audit_output/field
```

1. The [downloader](../tools/download_raw_data.py) stores archives under `field_archives/`, checks size and SHA-256, then checks each file against the [manifest](../reports/field_manifest.json) during extraction. The uncompressed files occupy 1,162,117,936 bytes. Existing identical files are skipped. A conflicting file stops restoration.
2. The [audit](../tools/audit_field_sessions.py) reads `field_sessions/<session ID>/` and writes a CSV and JSON outside the source tree. It includes a nonempty SQLite write-ahead log when making scratch copies. Keep `bag_0.db3-wal` with its database, especially for `20260724_121646_cartographer_gear1`.
3. Compare the output with the [reference CSV](../reports/field_sessions.csv) and [summary](../reports/field_summary.json). Expected totals are **1,320,359 messages**, **62,098 scans** and **8,354.61918172 seconds**. For a second run, choose a new output directory.

To download one package, use its filename without `.tar.gz`. Auditing a partial extraction counts only the sessions present.

```bash
python tools/download_raw_data.py --dataset field_20260724 --extract
```

To recheck downloaded archives without network access, use `python tools/download_raw_data.py --dataset field --verify-only`. Add `--extract` to check existing extracted files and restore missing ones. The [SHA-256 list](../reports/SHA256SUMS-v2.2.0-research.txt) also works with `sha256sum -c` from the directory containing the four files.

<a id="figure"></a>
## Plot the four field runs

After extracting 24 July, run the following from the repository root with a new output filename.

```bash
python -m pip install matplotlib numpy PyYAML
python tools/plot_field_maps.py --root field_sessions --out july24.png
```

The [plotter](../tools/plot_field_maps.py) uses the recorded grid resolution, origin and XY coordinates. It crops unknown margins and fits each plot independently, retaining a five-metre scale. The displayed route joins recorded points. Straight segments between sparse or discontinuous samples can cross unknown space.

## What is in the public copy?

The 18 November backup contained 678 files. These packages preserve all 73 bag databases, original bag sidecars, logs, metadata, recorded paths, available grids and six LiDAR RTAB-Map databases. We grouped the files by date, normalized tar headers and masked device serial numbers in 76 logs. Empty files and faulty runs remain visible.

One RTAB-Map database containing indoor color images stays private. Its [frame statistics](../reports/rgbd_audit.json) come from the original database. The [frame audit](../tools/audit_rgbd.py) requires that file and Pillow. The September public bag contains camera information and laser data but no images. The public download can reproduce the field inventory and timing warnings. It cannot independently reproduce the image decoding.

## Earlier material

The [v2.1.0 release](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.1.0-research) preserves the original two ROS 2 transfers and [five ROS 1 map sets](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.1.0-research/rosmaster_export_current_full.tar.gz). Before redaction, all 67 files from those two ROS 2 transfers matched the corresponding files in this backup. The expanded 22–23 July package adds two sessions on 23 July. Do not add the original nine sessions to 82.

Run `python tools/download_raw_data.py --dataset ros1_export --extract` for the ROS 1 material. Omitting `--dataset` retains the older behavior and selects all three v2.1 archives. The [original manifest](../reports/raw_release_manifest_20261118.json) lists their paths and hashes.

[Back to the report](../README.md) · [Try the replay](REPLAY.md)
