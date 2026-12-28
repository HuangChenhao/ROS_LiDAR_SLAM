# R2 研究代码与验证方法

[English](README.md) · **简体中文** · [项目报告](../README.zh-CN.md) · [回放步骤](../docs/zh/REPLAY.md)

这里保留后续研究工作区，与[原 ROS 2 运行补丁](../patches/)分开。下载本版不会改变小车。11 月的现场笔记记录了一台车上的监督器升级。早期配置摘要有缺失，无法将每次历史采集都对应到具体代码。

| 任务 | 代码位置 | 验证要点 |
|---|---|---|
| 启动前检查 | [监督器](slam_supervisor.py) | `check_readiness` 检查底盘遥测、雷达字符设备及至少 2 GiB 可用空间。能看到设备后还需检查扫描是否到达。 |
| 应对断流 | [输入测试](optimization/test_supervisor_inputs.py) | 启动完成后，必需输入超过 2.5 秒没有更新时触发处理。核对停止原因及是否保存了部分地图。 |
| 保存位姿图 | [结束流程](slam_finalization.py) · [测试](optimization/test_finalization.py) | 分别检查服务应答和输出文件。RTAB-Map 可通过位姿图消息获得优化位置和去重的图边。 |
| 录制 RGB-D | [录制配置](slam_record_qos.yaml) · [相机设置](rtabmap_rgbd_r2.yaml) | 默认关闭 `/rgbd_image` 录制。融合模式下开启后按 256 MiB 分段，分段不会限制总存储量。 |
| 对照参数 | [回放工具](optimization/replay_slam.py) · [基线配置](optimization/baseline/) | 在隔离的 Foxy 环境中重放。每次单独保留参数副本、`metrics.json`、地图、日志和图文件。 |

## 离线测试

从仓库根目录执行，无需小车和 ROS。

```bash
python -B -m unittest discover -s research/optimization -p "test_*.py"
python -B -m unittest discover -s tools/tests -p "test_*.py"
```

测试使用模拟服务和消息。真实设备时序、串口和驾驶需要单独验证。

## 已配置的小车

历史环境为 Raspberry Pi 5，在 `rosmaster_ros2` 容器里运行 ROS 2 Foxy 和 Yahboom 工作空间。小车静止且已运行新版监督器时，在加载过 ROS 环境的容器内检查就绪状态。

```bash
ros2 service call /slam_supervisor/check_readiness std_srvs/srv/Trigger '{}'
```

若传感器缺失，请先核对设备和实时消息。[融合控制工具](fusion_mode_control.py)会启动或停止真实会话，可能触发相机录制，离线回放无需运行它。

[版本与排障记录](../docs/zh/HISTORY.md) · [历史操作说明](../docs/ROBOT_SETUP.md)
