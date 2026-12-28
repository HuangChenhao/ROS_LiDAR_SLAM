# How the ROSMASTER R2 mapping system evolved

**English** · [简体中文](zh/HISTORY.md) · [Project report](../README.md) · [Replay study](REPLAY.md) · [Session index](../reports/field_sessions.csv)

On 22 July, the supervisor saved a SLAM Toolbox map and marked the session `complete`. The recorder captured 420 laser scans. Yet the trajectory contained just three points. The [node log](../scan_archives/20260722_latest/20260722_003226_slam_toolbox/nodes.log) reveals why the result deserves a closer look. The mapper reported a fatal probability-search error.

That run illustrates a recurring problem in this project. The recorder, the mapping process and the export routine can each succeed or fail independently. This history follows all three, from the first ROS 1 maps through the ROS 2 field trials and the later replay work. The **SLAM-001** to **SLAM-025** identifiers match the [original engineering notes in Chinese](ISSUES_AND_FIXES.md). Later observations appear alongside the original findings.

## Which version produced which evidence?

| Release date in Berlin | Release and source | What it preserves |
|---|---|---|
| 29 Jun 2026 | [v0.1.0-demo_test](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v0.1.0-demo_test) · `b24e46d` | ROS 1 GMapping demo, command-based odometry fallback, map export and trajectory logging. |
| 3 Jul 2026 | [v1.0.0-ros1-alpha](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v1.0.0-ros1-alpha) · `73b380c` | ROS 1 hardware and startup diagnostics before the migration. |
| 24 Jul 2026 | [v2.0.0-ros2-mapping](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.0.0-ros2-mapping) · `31c2bb2` | Four ROS 2 LiDAR backends, chassis checks, session supervision and graph export. |
| 18 Nov 2026 | [v2.1.0-research](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.1.0-research) · `bf7faed` | Five ROS 1 map sets and nine ROS 2 sessions with checksums. The runtime files in `patches/` and `systemd/` match v2.0.0. |
| 28 Dec 2026 | [v2.2.0-research](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/releases/tag/v2.2.0-research) | Bilingual field report, 82 session directories, four download packages and a separate RGB-D audit. |

A release date can fall after both the experiment and the commit. For example, [`31c2bb2`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/31c2bb26f9339d903ebcff899ae55bd52a922d6d) was committed on 23 July. Its release followed on 24 July. The [historical release metadata](../reports/historical_releases_20261118.json) also shows that GitHub listed the ROS 1 alpha as a regular release despite its name.

The **[v2.2.0-research archive manifest](../reports/field_manifest.json)** covers 82 session directories from 15 July to 15 September. It **includes** the nine ROS 2 sessions from v2.1.0. The archive has 73 SQLite bags, 70 with messages, and 62,098 laser scans. Forty directories have a `complete` status, 22 have `incomplete_no_map` and 20 lack a recorded status. The [field summary](../reports/field_summary.json) records 57 map file pairs, 56 readable maps and only 54 with any known cells. In `20260715_151610`, all 95,880 cells were unknown. A readable grid can still tell us nothing about the room.

## June to early July · Making the first maps interpretable

**SLAM-001 · A vehicle in motion with zero odometry.** The first maps had radial streaks and the reported motion stayed at zero. The [demo code](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/tree/v0.1.0-demo_test) used commanded velocity as a fallback and added trajectory logging. A wheel can slip even when its command is correct. To evaluate the fallback, compare `/cmd_vel`, measured wheel speed and a reference trajectory over the same time window.

**SLAM-002 and SLAM-004 · A live process with a stale map.** Under ROS 1, nodes could remain visible while `/map` stopped updating. The autosave job also called the startup routine that managed autosave itself. The [migration log](../ROS_问题总结与迁移指南.md) describes breaking that cycle. [`3904b75`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/3904b75) moved the project to ROS 2 Foxy on 4 July. The later supervisor checks for a process exit and stale maps separately.

The July archive shows why both checks matter. On 23 July, `20260723_223553_slam_toolbox_gear1` recorded `slam_process_exited` with exit code 0 and a saved map. On 24 July, **six** runs across four backends ended with `map_update_stalled`. Each bag contained 128–133 laser scans. A stalled map alone cannot identify a failed laser, and a process exit alone cannot establish a crash.

**SLAM-003 · Which chassis model was running?** Early launch conditions mixed X3 and R2 settings. The notes mention both 0.16 m and 0.25 m wheelbases. The [R2 launch file](../patches/yahboomcar_bringup_R2_launch.py) and [odometry node](../patches/rosmaster_odom.py) make the model explicit. The node defaults to 0.25 m. A physical measurement of wheelbase, steering angle and laser mounting would still be needed for calibration.

## 15–23 July · Connecting the controller, sensors and mapper

[`c05efa0`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/c05efa0) changed the controller and LED behavior. [`14f4a19`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/14f4a19) added the mapping supervisor, laser motor control and live display. [`e7ebf86`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/e7ebf86) added Cartographer and a bag replay clock. On 20 July, [`1cfbb84`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/1cfbb84) revised state estimation and startup, then [`bfec5c5`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/bfec5c5) added SLAM Toolbox and RTAB-Map. The v2.0.0 commit brought these changes together.

| Issue | What changed | What to check on the next run |
|---|---|---|
| SLAM-005 · Late USB receiver | The [startup script](../patches/ros2_bringup.sh) waits for the joystick device and retries. | Check for an input device and incoming events after unplugging and reconnecting. |
| SLAM-006 · Red LED overwritten | The driver stops the existing light effect before displaying the inactive state. | Observe the transition back to inactive after a disconnect. |
| SLAM-007 · Duplicate publishers | Startup cleanup and launch ownership reduce duplicate joystick and frame transform (TF) publishers. | Check for a single owner of each TF edge and the chassis serial port after repeated starts. |
| SLAM-008 · Walls missing on screen | The renderer now uses occupancy thresholds. The old exact match on `100` discarded many Cartographer cells. | Compare the raw occupancy grid against the displayed image before changing SLAM parameters. |
| SLAM-009 · Odometry and TF lost after a low-voltage event | The [health check](../patches/robot_healthcheck.py) inspects telemetry and sensor streams. | Log voltage, the last message times and the stop reason together. The original observation gives no calibrated cutoff. |
| SLAM-010 · Large pose jumps | The [EKF configuration](../patches/ekf_r2.yaml) uses measured speed and yaw rates. The R2 odometry node skips integration on its first sample and across gaps longer than 0.25 s by default. | Compare raw and filtered motion through a pause, restart and turn. |
| SLAM-011 · Missing firmware or voltage readings | The startup routine checks serial ownership and data reception. The November check returned firmware 3.5. | Inspect device ownership and fresh telemetry before assigning a firmware cause. |
| SLAM-012 · Wrong algorithm or gear in a session name | The [supervisor](../patches/slam_supervisor.py) waits 0.5 s for the state topics and fixes the active algorithm at startup. | Compare the launch command, directory, metadata and gear events after rapid changes. |

## 22–24 July · Following a failure across releases

### SLAM-013 · Did the SLAM Toolbox failure recur?

| Session | Observation |
|---|---|
| `20260722_003226_slam_toolbox` | 57.6 s, 420 scans, three [trajectory points](../scan_archives/20260722_latest/20260722_003226_slam_toolbox/trajectory.csv) and a fatal probability-search error. |
| `20260723_231526_slam_toolbox_gear1` | A stationary check saved a map with 561 scans. The [log](../scan_archives/20260723_validation/20260723_231526_slam_toolbox_gear1/nodes.log) contains no repeat of the fatal message. |
| `20260724_121821_slam_toolbox_gear1` | A 204.4 s bag contains 1,550 scans. Forward speed was nonzero in 1,832 of 2,041 samples. The system saved a 411 × 590 grid and 340 trajectory points without a repeat of the fatal message. |

The [configuration notes](../patches/slam_toolbox_r2.yaml) describe trouble with a 0.75 m search window. Both `bfec5c5` and `31c2bb2` already specify 0.5 m. The recorded diff changes queue settings and loop thresholds. The exact window used during the crash remains uncertain. The later runs show that the system could finish those cases. Isolating the cause would require replaying the failing input with one change at a time.

### SLAM-014 and SLAM-018 · Why one warning-free run was misleading

The [22 July RTAB-Map log](../scan_archives/20260722_latest/20260722_003335_rtabmap/nodes.log) contains **629** `negative hessian index` warnings. The stationary [23 July log](../scan_archives/20260723_validation/20260723_230953_rtabmap_gear1/nodes.log) contains **zero**. On 24 July, `20260724_122225_rtabmap_gear1` produced **322**. The warning concerns the computation of the last pose covariance. The later field evidence keeps the issue open.

An older text search counted a warning about *disabled* visual loop detection as one event. The 22 July database held only type 0 links. The 24 July database held 238 type 2 records corresponding to 119 distinct unordered node pairs. A single physical revisit can produce several such pairs. To check the second count, open the 24 July session's `rtabmap.db` read-only and run the following query.

```sql
SELECT COUNT(*) AS distinct_pairs
FROM (
  SELECT DISTINCT MIN(from_id, to_id), MAX(from_id, to_id)
  FROM Link
  WHERE type = 2
);
```

### SLAM-015 to SLAM-017 · Recovering a map and its trajectory

- **SLAM-015.** GMapping saved a 1120 × 1024 grid on 22 July but left the trajectory empty. The [display](../patches/map_kiosk.py) gained whole-map scaling and the supervisor added fallback frames. The 24 July session `20260724_123310_gmapping_gear1` saved 558 points, but the bag lacks `/odom` messages. Inspect the available topics before selecting this bag for replay.
- **SLAM-016.** Cartographer can revise earlier poses after new constraints arrive. In the 23 July stationary check, the [live trajectory](../scan_archives/20260723_validation/20260723_231330_cartographer_gear2/trajectory.csv) has two samples and the [optimized trajectory](../scan_archives/20260723_validation/20260723_231330_cartographer_gear2/trajectory_optimized.csv) has 147. Comparing their endpoint gaps as a percentage would conflate sampling and optimization.
- **SLAM-017.** The same 22 July GMapping export contained 157 NUL bytes in its session metadata and an empty bag YAML. The [audit](../reports/experiment_audit_20261117.json) still found 131,285 messages in SQLite. Keep the original and rebuild missing replay metadata on a working copy.

## September and November · What the expanded archive changed

**SLAM-019 · When is a session finished?** A `requested` value only records that a request went out. The [finalization helper](../research/slam_finalization.py) separates the response, timeout and required files. The [24 November notes](REPLAY.md) describe a later supervisor that distinguishes a partial map from a complete export. Older records retain their original labels.

**SLAM-020 · A camera trial beyond the nine-session sample.** On 15 September the first RGB-D attempt ended with `sensor_health_lost`. The second, `20260915_220126_rtabmap_rgbd_gear1`, saved a 246 × 195 grid. All 2,937 measured forward-speed samples were zero. The original RTAB-Map database held 547 rows with image, depth, calibration and scan data, with no links. The [archive manifest](../reports/field_manifest.json) lists this camera database separately from the public bags. The bag held 2,193 scans and camera information but no image stream or `/rgbd_image` messages. It cannot reproduce the full visual input by itself.

The [RGB-D audit](../reports/rgbd_audit.json) found that **all 547 decoded depth frames contained only zeros**. The map provides no evidence of useful depth measurements. The log recorded 1,949 RGB/depth timing warnings. The median difference among **flagged pairs** was 13.33 ms. Before the next drive, check for valid depth pixels, record synchronized frames and measure timing offsets across *all* pairs.

**SLAM-021 and SLAM-022 · What can we compare?** The [November replay study](REPLAY.md) used the same input for four backends, then compared RTAB-Map configurations. Shared input helps diagnose warnings. An accuracy ranking still requires an external reference. Save the actual deployed revision, configuration hashes and time alignment in each new [experiment record](templates/EXPERIMENT_RECORD.md). Historical deployments with missing provenance remain unknown.

**SLAM-023 and SLAM-024 · Preserving the evidence.** The [v2.1.0 archive manifest](../reports/raw_release_manifest_20261118.json) records checksums for the earlier sample. Use the [expanded index](../reports/field_sessions.csv) to locate a session by its full name. The [Git history snapshot](../reports/version_history_20261118.json) covers the earlier development period. Internal script revisions, release tags and session names have independent timelines.

**SLAM-025 · Why the robot booted without ROS 2.** On 18 November, systemd reported `203/EXEC` and permission denied. The installed startup script had mode `0644`. After backup, restoring owner execution (`0744`) and restarting the service brought ROS 2 back. The script's SHA-256 stayed unchanged. [`fb3fc4c`](https://github.com/HuangChenhao/ROS_LiDAR_SLAM/commit/fb3fc4c712a7e525b05a2fb5a849e682519ea76b) also records the executable bit in Git. The robot's installed script differed from the repository copy. The [repair record in Chinese](STARTUP_REPAIR_20261118.md) includes the on-device permission checks.

The [10-second check](../reports/robot_startup_verification_20261118.json) measured about 10 Hz for IMU and odometry, zero forward speed and three valid TF lookups. Mapping was off and the gamepad was absent. Driving, a full power cycle and live mapping remained untested. The later [24 November field notes](REPLAY.md) describe a separate device check and isolated replay work.

[Back to the report](../README.md) · [Read the replay study](REPLAY.md) · [Browse all sessions](../reports/field_sessions.csv)
