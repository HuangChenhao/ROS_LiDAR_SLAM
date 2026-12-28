# Research code for the R2

**English** · [简体中文](README.zh-CN.md) · [Report](../README.md) · [Replay instructions](../docs/REPLAY.md)

This directory preserves the later research workspace alongside the [original ROS 2 patches](../patches/). The release does not install anything on a robot. The November field notes describe an updated supervisor on one vehicle. Missing historical configuration hashes limit our ability to match earlier runs to individual files.

| Task | Where to look | Behavior to verify |
|---|---|---|
| Check readiness | [Supervisor](slam_supervisor.py) | The `check_readiness` service checks chassis telemetry, the LiDAR character device and at least 2 GiB of free space. A visible device alone cannot confirm scan reception. |
| Handle a lost stream | [Input tests](optimization/test_supervisor_inputs.py) | After startup, the watchdog reacts to a required stream missing for more than 2.5 seconds. Check the stop reason and whether a partial map was saved. |
| Save a graph | [Finalization](slam_finalization.py) · [tests](optimization/test_finalization.py) | Check service acknowledgement and output files separately. For RTAB-Map, graph messages provide optimized positions and unique edges. |
| Record RGB-D | [QoS](slam_record_qos.yaml) · [camera settings](rtabmap_rgbd_r2.yaml) | Synchronized `/rgbd_image` recording is off by default. When enabled in fusion mode, the recorder splits at 256 MiB per file. Total storage use continues to grow. |
| Compare configurations | [Replay](optimization/replay_slam.py) · [baseline](optimization/baseline/) | Use an isolated Foxy environment. Preserve the copied config, `metrics.json`, map, log and graph files in a new directory for every run. |

## Offline tests

From the repository root, no robot or ROS environment is needed for these tests.

```bash
python -B -m unittest discover -s research/optimization -p "test_*.py"
python -B -m unittest discover -s tools/tests -p "test_*.py"
```

The tests use substitutes for ROS services and messages. Real device timing, serial access and driving require separate checks.

## On a configured robot

The historical platform used a Raspberry Pi 5 with ROS 2 Foxy and the Yahboom workspace in `rosmaster_ros2`. On a stationary system already running the newer supervisor, check readiness inside the sourced container.

```bash
ros2 service call /slam_supervisor/check_readiness std_srvs/srv/Trigger '{}'
```

If a sensor is missing, inspect the device and fresh messages before starting a session. The [fusion control utility](fusion_mode_control.py) starts or stops a real session and can activate camera recording. Keep it separate from offline replay.

[History and troubleshooting](../docs/HISTORY.md) · [Original setup notes in Chinese](../docs/ROBOT_SETUP.md)
