# 下载实车数据并核对实验结果

[English](../DOWNLOAD.md) · **简体中文** · [项目报告](../../README.zh-CN.md) · [会话索引](SESSIONS.md) · [回放指南](REPLAY.md)

初次阅读建议先下载 **7 月 24 日**的 53 MB 数据包。首页展示的四次建图和同输入回放使用的录制文件都在里面。若要重算全部统计，请下载下表四个压缩包。GitHub 的源码 ZIP 包含代码和报告，录制文件单独放在 [Release 附件](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.2.0-research)。

| 数据包 | 会话数 | SQLite bag 数 | 文件数 | 字节数 |
|---|---:|---:|---:|---:|
| [field_20260715-20.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260715-20.tar.gz) | 42 | 37 | 338 | 65,609,405 |
| [field_20260722-23.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260722-23.tar.gz) | 11 | 11 | 105 | 117,626,295 |
| [field_20260724.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260724.tar.gz) | 27 | 24 | 223 | 52,981,667 |
| [field_20260915.tar.gz](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.2.0-research/field_20260915.tar.gz) | 2 | 1 | 11 | 6,026,203 |
| **合计** | **82** | **73** | **677** | **242,243,570** |

## 重算 82 个会话的统计

使用 Python 3.10 或更新版本，建议为下载、解压和 SQLite 临时副本预留约 2 GB 空间。无需安装 ROS。已有这个版本的仓库时，从第三行开始执行。

```bash
git clone --branch v2.2.0-research --depth 1 https://github.com/HuangChenhao/ROS_LiDAR_SLAM.git
cd ROS_LiDAR_SLAM
python tools/download_raw_data.py --dataset field --extract
python tools/audit_field_sessions.py --root field_sessions --out audit_output/field
```

1. [下载工具](../../tools/download_raw_data.py)把压缩包保存在 `field_archives/`，先检查字节数和 SHA-256，再按[清单](../../reports/field_manifest.json)逐文件核对。解压后的文件共 1,162,117,936 字节。内容相同的已有文件会跳过，遇到同名但内容不同的文件会停止恢复。
2. [审计工具](../../tools/audit_field_sessions.py)读取 `field_sessions/<会话编号>/`，在数据目录外生成 CSV 和 JSON。复查 SQLite 时会将非空的预写日志复制到临时目录。请把 `bag_0.db3-wal` 和数据库保存在一起，尤其是 `20260724_121646_cartographer_gear1`。
3. 对照[会话表](../../reports/field_sessions.csv)和[汇总](../../reports/field_summary.json)。预期结果为 **1,320,359 条消息**、**62,098 帧激光**、**8,354.61918172 秒**。再次运行请指定新的输出目录。

只取一个数据包时，使用去掉 `.tar.gz` 的文件名。只解压部分日期时，审计结果只统计已经恢复的会话。

```bash
python tools/download_raw_data.py --dataset field_20260724 --extract
```

离线复核压缩包可执行 `python tools/download_raw_data.py --dataset field --verify-only`。再加 `--extract` 可检查已解压的文件并补齐缺失项。也可在四个数据包所在目录使用 `sha256sum -c` 和 [SHA-256 清单](../../reports/SHA256SUMS-v2.2.0-research.txt)手工校验。

<a id="figure"></a>
## 重绘首页四张地图

解压 7 月 24 日的数据后，在仓库根目录执行以下命令，输出文件名需未被占用。

```bash
python -m pip install matplotlib numpy PyYAML
python tools/plot_field_maps.py --root field_sessions --out july24.png
```

[绘图工具](../../tools/plot_field_maps.py)读取原始栅格分辨率、地图原点和轨迹坐标，去掉外围未知区域后分别缩放，并保留 5 米比例尺。轨迹线连接相邻采样点。采样稀疏或位姿跳变都可能使线段穿过未知区域。

## 公开副本的范围

11 月 18 日的原始备份有 678 个文件。公开包保留全部 73 个 bag 数据库、原始 SQLite 附属文件、日志、元数据、轨迹、能找到的地图和 6 个二维激光 RTAB-Map 数据库。重新按日期打包时统一了归档头信息，并在 76 份日志中隐藏了设备序列号。空文件和故障现场仍然保留。

有一个 RTAB-Map 数据库含室内彩色画面，留在本地。[图像统计](../../reports/rgbd_audit.json)来自这份原始库。[图像审计工具](../../tools/audit_rgbd.py)需要该文件和 Pillow。9 月公开的 bag 有相机参数和激光数据，没有图像帧。读者可以复算会话统计、复查同步告警，但无法单凭公开包重新解码相机图像。

## 早期数据

[v2.1.0](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.1.0-research) 保留了原始的两个 ROS 2 传输包和 [5 份 ROS 1 地图导出](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/download/v2.1.0-research/rosmaster_export_current_full.tar.gz)。对日志脱敏前，原有两份 ROS 2 归档的 67 个文件均和备份中的对应文件逐字节一致。新版本在 7 月 23 日补了两个会话，旧版 9 个会话已算入总数。

单独下载 ROS 1 数据请执行 `python tools/download_raw_data.py --dataset ros1_export --extract`。为兼容旧版，省略 `--dataset` 仍会下载 v2.1 的三份归档，路径和摘要见[旧版清单](../../reports/raw_release_manifest_20261118.json)。

[回到报告](../../README.zh-CN.md) · [开始回放](REPLAY.md)
