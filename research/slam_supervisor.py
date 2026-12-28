#!/usr/bin/env python3
# encoding: utf-8
# SLAM session supervisor for ROSMaster R2
#
# Listens to /MappingState (from patched joy_ctrl):
#   True  (active + gear 1/2) -> start lidar + selected SLAM, create session folder
#                                named by SCAN START time, autosave map every 30s
#   False (red/inactive or gear 3) -> save final map, stop lidar and SLAM
#
# Sessions: /root/rosmaster_maps/<YYYYmmdd_HHMMSS_algorithm_gear>/
# Autosave updates the session map about every 30 seconds.

import os
import time
import signal
import subprocess
import shutil
import json
import math
import stat
from slam_finalization import SessionFinalizer, snapshot_configuration

import numpy as np
import serial
import rclpy
from rclpy.node import Node
from rclpy.time import Time as RclTime
from tf2_ros import Buffer, TransformListener
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Int32, String
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rtabmap_msgs.msg import MapGraph
from sensor_msgs.msg import Image, Imu, LaserScan
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

ENV = ("source /opt/ros/foxy/setup.bash && "
       "source /root/yahboomcar_ros2_ws/yahboomcar_ws/install/setup.bash && "
       "export ROBOT_TYPE=r2 RPLIDAR_TYPE=a1 TZ=Europe/Berlin")
MAPS_DIR = '/root/rosmaster_maps'
PREVIEW_SEC = 0.5      # kiosk refresh poll — follows gmapping /map rate
AUTOSAVE_TICKS = 60    # full session autosave every ~30s
LIDAR_PORT = '/dev/rplidar'
MIN_START_FREE_BYTES = 2 * 1024 ** 3
MIN_RUNTIME_FREE_BYTES = 1 * 1024 ** 3
RGBD_BAG_SPLIT_BYTES = 256 * 1024 ** 2
SENSOR_START_TIMEOUT_SEC = 15.0
SENSOR_TIMEOUT_SEC = 2.5
MAP_STALL_TIMEOUT_SEC = 10.0
MAX_POSE_STEP_M = 1.0
FINAL_OPTIMIZE_SEC = 30.0  # hard bound; normally ends after service acknowledgement
START_SETTLE_SEC = 0.5  # collect algo + gear before honoring MappingState=true
ALGORITHMS = ('gmapping', 'cartographer', 'slam_toolbox', 'rtabmap',
              'rtabmap_rgbd')
RTABMAP_ALGORITHMS = ('rtabmap', 'rtabmap_rgbd')
ALGO_DISPLAY = {
    'gmapping': 'GMapping',
    'cartographer': 'Cartographer',
    'slam_toolbox': 'SLAM Toolbox',
    'rtabmap': 'RTAB-Map 2D LiDAR',
    'rtabmap_rgbd': 'RTAB-Map RGB-D + LiDAR fusion',
}
LOOP_CLOSURE_MODE = {
    'gmapping': 'implicit_particle_scan_to_map',
    'cartographer': 'explicit_pose_graph',
    'slam_toolbox': 'explicit_pose_graph',
    'rtabmap': 'explicit_pose_graph_icp',
    'rtabmap_rgbd': 'visual_loop_closure_plus_rgbd_lidar_icp',
}
LIVE_STATUS = os.path.join(MAPS_DIR, 'live_status.json')


def rtabmap_graph_geometry(msg):
    if msg.header.frame_id.lstrip('/') != 'map' or len(msg.poses_id) != len(msg.poses):
        return None
    poses = {node_id: (pose.position.x, pose.position.y)
             for node_id, pose in zip(msg.poses_id, msg.poses) if node_id > 0}
    if len(poses) < 2 or not all(math.isfinite(v) for point in poses.values() for v in point):
        return None
    edges = {tuple(sorted((edge.from_id, edge.to_id))) for edge in msg.links
             if edge.from_id in poses and edge.to_id in poses and edge.from_id != edge.to_id}
    return ([poses[node_id] for node_id in sorted(poses)],
            [(poses[first], poses[second]) for first, second in sorted(edges)])


class SlamSupervisor(Node):
    def __init__(self):
        super().__init__('slam_supervisor')
        self.declare_parameter('record_rgbd_frames', False)
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(Bool, '/MappingState', self.state_cb, qos)
        qos2 = QoSProfile(depth=1)
        qos2.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(String, '/SlamAlgo', self.algo_cb, qos2)
        qos3 = QoSProfile(depth=1)
        qos3.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(Int32, '/SpeedGear', self.gear_cb, qos3)
        self.algo = 'gmapping'
        self.gear = 0
        self.session_gear = 0
        self.gear_events = []
        self.active_algo = None
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 1)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, 10)
        self.create_subscription(
            Image, '/camera/color/image_raw', self.rgb_cb, qos_profile_sensor_data)
        self.create_subscription(
            Image, '/camera/depth/image_raw', self.depth_cb, qos_profile_sensor_data)
        self.create_subscription(Float32, '/voltage', self.voltage_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.create_subscription(Path, '/rtabmap/mapPath', self.rtab_path_cb, 1)
        self.create_subscription(Path, '/mapPath', self.rtab_path_cb, 1)
        self.create_subscription(MapGraph, '/mapGraph', self.rtab_graph_cb, 1)
        self.create_subscription(MapGraph, '/rtabmap/mapGraph', self.rtab_graph_cb, 1)
        self.create_subscription(
            MarkerArray, '/trajectory_node_list', self.carto_markers_cb, 1)
        self.create_subscription(
            MarkerArray, '/slam_toolbox/graph_visualization',
            self.toolbox_markers_cb, 1)
        self.create_service(
            Trigger, '/slam_supervisor/start_rgbd_fusion',
            self.start_rgbd_fusion_service)
        self.create_service(
            Trigger, '/slam_supervisor/stop_mapping',
            self.stop_mapping_service)
        self.create_service(
            Trigger, '/slam_supervisor/check_readiness',
            self.check_readiness_service)
        self.mapping = False
        self.session = None
        self.start_ts = None
        self.procs = []
        self.slam_proc = None
        self.required_procs = {}
        self.nodes_log = None
        self.last_map = None
        self.traj = []
        self.optimized_traj = []
        self.graph_segments = []
        self.trajectory_source = 'live_tf'
        self.pose_frame = ''
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self._tick = 0
        self._map_dirty = False
        self.scan_count = 0
        self.last_scan_rx = None
        self.rgb_count = 0
        self.depth_count = 0
        self.last_rgb_rx = None
        self.last_depth_rx = None
        self.inputs_ready = False
        self.last_odom_rx = 0.0
        self.last_imu_rx = 0.0
        self.last_voltage_rx = 0.0
        self.last_map_rx = 0.0
        self.last_motion_rx = 0.0
        self.command_speed = 0.0
        self.start_mono = 0.0
        self.voltage = 0.0
        self.pose_jump_count = 0
        self.stopping = False
        self.stop_deadline = 0.0
        self.stop_reason = 'requested'
        self.finalizer = None
        self.start_pending_since = None
        self.startup_retries = 0
        self.create_timer(PREVIEW_SEC, self.tick)
        os.makedirs(MAPS_DIR, exist_ok=True)
        self.lidar_ser = None
        self.lidar_motor_off()
        self.get_logger().info('slam_supervisor ready — mapping OFF (lidar motor off)')

    def lidar_motor_off(self):
        """A1 motor is controlled by serial DTR: DTR high = motor OFF.
        Keep the port open to hold DTR, otherwise the motor restarts."""
        if self.lidar_ser is not None:
            return
        try:
            self.lidar_ser = serial.Serial(LIDAR_PORT, 115200)
            self.lidar_ser.dtr = True
            self.get_logger().info('lidar motor OFF (DTR held)')
        except Exception as e:
            self.lidar_ser = None
            self.get_logger().warn('cannot stop lidar motor: {}'.format(e))

    def lidar_release(self):
        """Explicitly enable the A1 motor, then release the serial port."""
        if self.lidar_ser is not None:
            try:
                self.lidar_ser.dtr = False
                time.sleep(0.25)
                self.lidar_ser.close()
            except Exception:
                pass
            self.lidar_ser = None
            time.sleep(0.75)

    def algo_cb(self, msg):
        if msg.data in ALGORITHMS and msg.data != self.algo:
            self.algo = msg.data
            if self.mapping:
                self.get_logger().info('SLAM algo -> {} (applies to NEXT session)'.format(self.algo))
                self.write_live_status()
            else:
                self.get_logger().info('SLAM algo -> {}'.format(self.algo))

    def gear_cb(self, msg):
        new_gear = int(msg.data)
        if new_gear not in (1, 2, 3, 4):
            return
        changed = new_gear != self.gear
        self.gear = new_gear
        if changed and self.mapping:
            elapsed = max(0.0, time.monotonic() - self.start_mono)
            self.gear_events.append((elapsed, new_gear))
            self.append_metadata(
                'gear_event: {:.3f}s,{}\n'.format(elapsed, self.gear_display(new_gear)))
            self.write_live_status()

    @staticmethod
    def gear_display(gear):
        return 'racing' if gear == 4 else ('gear{}'.format(gear) if gear else 'unknown')

    def state_cb(self, msg):
        self.get_logger().info('MappingState received: {} (mapping={})'.format(msg.data, self.mapping))
        if msg.data and not self.mapping:
            # Algorithm, gear, and mapping state are independent DDS topics;
            # their cross-topic delivery order is not defined.  Debounce the
            # start so the latest algorithm and gear label the real process.
            if self.start_pending_since is None:
                self.start_pending_since = time.monotonic()
        elif not msg.data:
            self.start_pending_since = None
            if self.mapping:
                self.stop_mapping(reason='requested')

    def start_rgbd_fusion_service(self, _request, response):
        if self.mapping or self.stopping or self.start_pending_since is not None:
            response.success = False
            response.message = 'mapping is already active or starting'
            return response
        faults = self.start_faults()
        if faults:
            response.success = False
            response.message = '; '.join(faults)
            return response
        self.algo = 'rtabmap_rgbd'
        self.gear = 1
        self.start_pending_since = time.monotonic()
        response.success = True
        response.message = 'RGB-D fusion mapping start scheduled'
        return response

    def stop_mapping_service(self, _request, response):
        self.start_pending_since = None
        if not self.mapping and not self.stopping:
            response.success = True
            response.message = 'mapping is already stopped'
            return response
        if self.mapping:
            self.stop_mapping(reason='service_requested')
        response.success = True
        response.message = 'mapping stop/final optimization requested'
        return response

    def check_readiness_service(self, _request, response):
        faults = self.start_faults()
        response.success = not faults
        response.message = '; '.join(faults) if faults else 'SLAM preflight passed'
        return response

    def map_cb(self, msg):
        if self.mapping:
            self.last_map = msg
            self.last_map_rx = time.monotonic()
            self._map_dirty = True

    def scan_cb(self, _msg):
        if self.mapping:
            self.scan_count += 1
            self.last_scan_rx = time.monotonic()

    def odom_cb(self, _msg):
        self.last_odom_rx = time.monotonic()

    def imu_cb(self, _msg):
        self.last_imu_rx = time.monotonic()

    def rgb_cb(self, _msg):
        if self.mapping:
            self.rgb_count += 1
        self.last_rgb_rx = time.monotonic()

    def depth_cb(self, _msg):
        if self.mapping:
            self.depth_count += 1
        self.last_depth_rx = time.monotonic()

    def voltage_cb(self, msg):
        self.last_voltage_rx = time.monotonic()
        self.voltage = float(msg.data)

    def cmd_vel_cb(self, msg):
        self.command_speed = abs(float(msg.linear.x))
        if self.command_speed > 0.04:
            self.last_motion_rx = time.monotonic()

    def rtab_path_cb(self, msg):
        if not self.mapping or self.active_algo not in RTABMAP_ALGORITHMS:
            return
        if self.trajectory_source == 'rtabmap_pose_graph':
            return
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]
        if len(points) >= 2:
            self.optimized_traj = points
            self.graph_segments = list(zip(points, points[1:]))
            self.trajectory_source = 'rtabmap_optimized_path'

    def rtab_graph_cb(self, msg):
        if not self.mapping or self.active_algo not in RTABMAP_ALGORITHMS:
            return
        geometry = rtabmap_graph_geometry(msg)
        if geometry is None:
            return
        self.optimized_traj, self.graph_segments = geometry
        self.trajectory_source = 'rtabmap_pose_graph'

    @staticmethod
    def marker_points(marker):
        q = marker.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cy, sy = math.cos(yaw), math.sin(yaw)
        tx, ty = marker.pose.position.x, marker.pose.position.y
        return [
            (tx + cy * point.x - sy * point.y,
             ty + sy * point.x + cy * point.y)
            for point in marker.points
        ]

    def update_marker_graph(self, msg, source):
        segments = []
        longest_path = []
        for marker in msg.markers:
            if marker.action in (2, 3):  # DELETE / DELETEALL
                continue
            points = self.marker_points(marker)
            if marker.type == 4 and len(points) >= 2:  # LINE_STRIP
                segments.extend(zip(points, points[1:]))
                if len(points) > len(longest_path):
                    longest_path = points
            elif marker.type == 5 and len(points) >= 2:  # LINE_LIST
                segments.extend(
                    (points[index], points[index + 1])
                    for index in range(0, len(points) - 1, 2))
        if segments:
            self.graph_segments = list(segments)
            self.optimized_traj = longest_path
            self.trajectory_source = source

    def carto_markers_cb(self, msg):
        if self.mapping and self.active_algo == 'cartographer':
            self.update_marker_graph(msg, 'cartographer_pose_graph')

    def toolbox_markers_cb(self, msg):
        if self.mapping and self.active_algo == 'slam_toolbox':
            self.update_marker_graph(msg, 'slam_toolbox_pose_graph')

    def sensors_healthy(self):
        now = time.monotonic()
        return (
            8.0 <= self.voltage <= 15.0
            and now - self.last_voltage_rx <= SENSOR_TIMEOUT_SEC
            and now - self.last_odom_rx <= SENSOR_TIMEOUT_SEC
            and now - self.last_imu_rx <= SENSOR_TIMEOUT_SEC
        )

    def start_faults(self):
        faults = []
        if not self.sensors_healthy():
            faults.append('odometry/IMU/voltage health check failed')
        try:
            if not stat.S_ISCHR(os.stat(LIDAR_PORT).st_mode):
                faults.append('{} is not a serial device'.format(LIDAR_PORT))
        except OSError as error:
            faults.append('{} unavailable: {}'.format(LIDAR_PORT, error.strerror))
        try:
            free = shutil.disk_usage(MAPS_DIR).free
            if free < MIN_START_FREE_BYTES:
                faults.append('only {:.2f} GiB free (need 2 GiB)'.format(free / 1024 ** 3))
        except OSError as error:
            faults.append('map storage unavailable: {}'.format(error))
        return faults

    def unavailable_inputs(self, now):
        inputs = {'scan': self.last_scan_rx}
        if self.active_algo == 'rtabmap_rgbd':
            inputs.update(rgb=self.last_rgb_rx, depth=self.last_depth_rx)
        return [name for name, seen in inputs.items()
                if seen is None or now - seen > SENSOR_TIMEOUT_SEC]

    def check_session_inputs(self, now):
        missing = self.unavailable_inputs(now)
        if not missing:
            self.inputs_ready = True
            return True
        details = ','.join(missing)
        if self.inputs_ready:
            self.get_logger().error('sensor stream lost: ' + details)
            self.append_metadata('missing_streams: ' + details + '\n')
            self.stop_mapping(reason='sensor_stream_lost', finalize=False)
        elif now - self.start_mono < SENSOR_START_TIMEOUT_SEC:
            return True
        elif self.startup_retries < 1:
            retry_algo = self.active_algo
            self.startup_retries += 1
            self.get_logger().warn('sensor startup timed out, retrying: ' + details)
            self.append_metadata('missing_streams: ' + details + '\n')
            self.stop_mapping(reason='sensor_start_timeout_retry', finalize=False)
            self.start_mapping(retry_algo=retry_algo)
        else:
            self.get_logger().error('sensor startup failed after retry: ' + details)
            self.append_metadata('missing_streams: ' + details + '\n')
            self.stop_mapping(reason='sensor_start_failed', finalize=False)
        return False

    def append_metadata(self, text):
        """Durably append session metadata so power loss cannot leave NUL holes."""
        if not self.session:
            return
        path = os.path.join(self.session, 'metadata.txt')
        try:
            with open(path, 'a') as stream:
                stream.write(text)
                stream.flush()
                os.fsync(stream.fileno())
        except Exception as error:
            self.get_logger().warn('metadata append failed: {}'.format(error))

    def write_live_status(self):
        if not self.mapping or self.active_algo is None:
            return
        missing = self.unavailable_inputs(time.monotonic())
        status = {
            'algorithm': self.active_algo,
            'algorithm_display': ALGO_DISPLAY[self.active_algo],
            'selected_next': self.algo,
            'session': os.path.basename(self.session) if self.session else '',
            'scan_count': self.scan_count,
            'started': self.start_ts,
            'gear': self.gear,
            'gear_display': self.gear_display(self.gear),
            'sensors_ok': self.sensors_healthy() and not missing,
            'missing_streams': missing,
            'camera_ok': (not any(name in missing for name in ('rgb', 'depth'))
                          if self.active_algo == 'rtabmap_rgbd' else None),
            'rgb_count': self.rgb_count,
            'depth_count': self.depth_count,
            'voltage': round(self.voltage, 1),
            'pose_jumps': self.pose_jump_count,
            'loop_closure': LOOP_CLOSURE_MODE[self.active_algo],
            'trajectory_source': self.trajectory_source,
            'slam_alive': bool(self.slam_proc and self.slam_proc.poll() is None),
            'finalizing': self.stopping,
        }
        tmp = LIVE_STATUS + '.tmp'
        try:
            with open(tmp, 'w') as f:
                json.dump(status, f, ensure_ascii=False)
            os.replace(tmp, LIVE_STATUS)
        except OSError as error:
            self.get_logger().warn('cannot write live status: {}'.format(error))

    def start_mapping(self, retry_algo=None):
        self.start_pending_since = None
        faults = self.start_faults()
        if faults:
            self.get_logger().error('mapping refused: ' + '; '.join(faults))
            return
        self.start_ts = time.strftime('%Y%m%d_%H%M%S')
        self.active_algo = retry_algo or self.algo
        self.session_gear = self.gear
        record_rgbd = (self.active_algo == 'rtabmap_rgbd'
                       and self.get_parameter('record_rgbd_frames').value)
        session_name = '{}_{}_{}'.format(
            self.start_ts, self.active_algo, self.gear_display(self.session_gear))
        self.session = os.path.join(MAPS_DIR, session_name)
        try:
            os.makedirs(self.session)
        except OSError as error:
            self.get_logger().error('cannot create new mapping session: {}'.format(error))
            self.session = self.active_algo = None
            return
        try:
            snapshot_configuration(self.session, self.active_algo)
        except OSError as error:
            self.get_logger().warn('config snapshot failed: {}'.format(error))
        metadata_path = os.path.join(self.session, 'metadata.txt')
        metadata_tmp = metadata_path + '.tmp'
        with open(metadata_tmp, 'w') as f:
            f.write(
                'session: {}\nscan_start: {}\nalgo: {}\nalgo_display: {}\n'
                'loop_closure: {}\nstart_gear: {}\nrecord_rgbd_frames: {}\n'.format(
                    session_name, self.start_ts, self.active_algo,
                    ALGO_DISPLAY[self.active_algo],
                    LOOP_CLOSURE_MODE[self.active_algo],
                    self.gear_display(self.session_gear), record_rgbd))
            f.flush()
            os.fsync(f.fileno())
        os.replace(metadata_tmp, metadata_path)
        self.last_map = None
        self.last_map_rx = 0.0
        self.scan_count = 0
        self.last_scan_rx = None
        self.rgb_count = 0
        self.depth_count = 0
        self.last_rgb_rx = None
        self.last_depth_rx = None
        self.inputs_ready = False
        self.finalizer = None
        self.pose_jump_count = 0
        self.stopping = False
        self.stop_deadline = 0.0
        if retry_algo is None:
            self.startup_retries = 0
        self.lidar_release()
        self.nodes_log = open(os.path.join(self.session, 'nodes.log'), 'w')
        self.traj = []
        self.optimized_traj = []
        self.graph_segments = []
        self.trajectory_source = 'live_tf'
        self.pose_frame = ''
        self.last_motion_rx = 0.0
        self.gear_events = [(0.0, self.session_gear)]
        self.start_mono = time.monotonic()
        bag_path = os.path.join(self.session, 'bag')
        if self.active_algo == 'cartographer':
            slam_cmd = ('ros2 launch yahboomcar_nav cartographer_launch.py '
                        'configuration_basename:=rosmaster_carto.lua')
        elif self.active_algo == 'slam_toolbox':
            slam_cmd = (
                'ros2 run slam_toolbox async_slam_toolbox_node --ros-args '
                '--params-file /root/rosmaster_tools/slam_toolbox_r2.yaml')
        elif self.active_algo in RTABMAP_ALGORITHMS:
            params_file = ('/root/rosmaster_tools/rtabmap_rgbd_r2.yaml'
                           if self.active_algo == 'rtabmap_rgbd'
                           else '/root/rosmaster_tools/rtabmap_r2.yaml')
            slam_cmd = (
                'ros2 run rtabmap_slam rtabmap --ros-args '
                '--params-file {} -p database_path:={}/rtabmap.db'.format(
                    params_file, self.session))
        else:
            slam_cmd = 'ros2 launch slam_gmapping slam_gmapping.launch.py'
        lidar_proc = subprocess.Popen(
            ['bash', '-c', ENV + ' && ros2 launch sllidar_ros2 sllidar_launch.py'],
            start_new_session=True, stdout=self.nodes_log, stderr=subprocess.STDOUT)
        self.procs = [lidar_proc]
        self.required_procs = {'lidar': lidar_proc}
        # Give USB serial and the A1 motor time to settle before SLAM subscribes.
        time.sleep(2.0)
        if self.active_algo == 'rtabmap_rgbd':
            camera_cmd = (
                'ros2 launch astra_camera astro_pro_plus.launch.xml '
                'enable_ir:=false enable_point_cloud:=false '
                'color_width:=320 color_height:=240 color_fps:=30 '
                'depth_width:=320 depth_height:=240 depth_fps:=30')
            sync_cmd = (
                'ros2 run rtabmap_sync rgbd_sync --ros-args '
                '-p approx_sync:=true -p approx_sync_max_interval:=0.05 '
                '-p qos:=2 '
                '-r rgb/image:=/camera/color/image_raw '
                '-r rgb/camera_info:=/camera/color/camera_info '
                '-r depth/image:=/camera/depth/image_raw '
                '-r rgbd_image:=/rgbd_image')
            camera_proc = subprocess.Popen(
                ['bash', '-c', ENV + ' && ' + camera_cmd],
                start_new_session=True, stdout=self.nodes_log,
                stderr=subprocess.STDOUT)
            sync_proc = subprocess.Popen(
                ['bash', '-c', ENV + ' && ' + sync_cmd],
                start_new_session=True, stdout=self.nodes_log,
                stderr=subprocess.STDOUT)
            self.procs.extend([camera_proc, sync_proc])
            self.required_procs.update(
                {'astra_camera': camera_proc, 'rgbd_sync': sync_proc})
            # Astra needs about one second to enumerate both USB functions.
            time.sleep(2.0)
        self.slam_proc = subprocess.Popen(
            ['bash', '-c', ENV + ' && ' + slam_cmd],
            start_new_session=True, stdout=self.nodes_log,
            stderr=subprocess.STDOUT)
        bag_command = (
            'ros2 bag record -o {} '
            '--qos-profile-overrides-path /root/rosmaster_tools/slam_record_qos.yaml'
            .format(bag_path))
        if record_rgbd:
            bag_command += ' --max-bag-size {}'.format(RGBD_BAG_SPLIT_BYTES)
        bag_command += (
            ' /scan /odom /odom_raw /tf /tf_static '
            '/imu/data /imu/data_raw /vel_raw /cmd_vel /voltage /edition '
            '/MappingState /SlamAlgo /SpeedGear /diagnostics '
            '/camera/color/camera_info /camera/depth/camera_info '
            '/rtabmap/info /info /mapGraph /rtabmap/mapGraph /mapPath /trajectory_node_list '
            '/slam_toolbox/graph_visualization /rtabmap/mapPath')
        if record_rgbd:
            bag_command += ' /rgbd_image'
        bag_proc = subprocess.Popen(
            ['bash', '-c', ENV + ' && exec ' + bag_command],
            start_new_session=True, stdout=self.nodes_log,
            stderr=subprocess.STDOUT)
        self.procs.extend([self.slam_proc, bag_proc])
        self.required_procs['slam'] = self.slam_proc
        self.required_procs['rosbag'] = bag_proc
        self.mapping = True
        self._tick = 0
        self.write_live_status()
        self.get_logger().info(
            'MAPPING START ({}) -> session {}'.format(self.active_algo, session_name))

    def request_final_optimization(self):
        """Finish/save graph backends without blocking map subscription callbacks."""
        self.finalizer = SessionFinalizer(self, self.active_algo, self.session)

    def stop_mapping(self, reason='requested', finalize=True):
        if self.stopping:
            if not finalize:
                self._complete_stop(reason)
            return
        if finalize and self.active_algo in (
                'cartographer', 'slam_toolbox') + RTABMAP_ALGORITHMS:
            self.stopping = True
            self.stop_reason = reason
            self.stop_deadline = time.monotonic() + FINAL_OPTIMIZE_SEC
            try:
                self.request_final_optimization()
            except Exception as error:
                self.get_logger().error('could not start SLAM finalization: {}'.format(error))
                self.append_metadata('finalization_error: {}\n'.format(error))
                self._complete_stop('finalization_failed')
                return
            self.write_live_status()
            if self.session:
                self.append_metadata('finalization: pending\n')
            self.get_logger().info(
                'FINALIZE ({}) - service/save deadline {:.1f}s'.format(
                    self.active_algo, FINAL_OPTIMIZE_SEC))
            return
        self._complete_stop(reason)

    def _complete_stop(self, reason):
        finalizer = self.finalizer
        if finalizer is not None and not finalizer.done:
            finalizer.finish('interrupted' if reason != 'requested' else 'timeout')
        self.get_logger().info('MAPPING STOP -> saving final map...')
        self.stopping = False
        self.mapping = False
        saved_final = False
        try:
            saved_final = self.save_map(final=True)
        except OSError as error:
            self.get_logger().error('final map write failed: {}'.format(error))
            self.append_metadata('map_save_error: {}\n'.format(error))
        for p in self.procs:
            try:
                os.killpg(p.pid, signal.SIGINT)   # graceful: lidar motor stop
            except Exception:
                pass
        # rosbag needs time to write metadata.yaml and close SQLite cleanly.
        # Poll instead of blindly killing it after four seconds.
        graceful_deadline = time.monotonic() + 8.0
        while time.monotonic() < graceful_deadline:
            if all(p.poll() is not None for p in self.procs):
                break
            time.sleep(0.2)
        for p in self.procs:
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except Exception:
                    pass
        self.procs = []
        self.slam_proc = None
        self.required_procs = {}
        if self.nodes_log is not None:
            try:
                self.nodes_log.close()
            except Exception:
                pass
            self.nodes_log = None
        time.sleep(1)
        self.lidar_motor_off()
        for ext in ('ppm', 'pgm'):
            try:
                os.remove(os.path.join(MAPS_DIR, 'live_preview.' + ext))
            except OSError:
                pass
        try:
            os.remove(LIVE_STATUS)
        except OSError:
            pass
        if self.traj and self.session and os.path.isdir(self.session):
            try:
                with open(os.path.join(self.session, 'trajectory.csv'), 'w') as f:
                    f.write('x,y\n')
                    for (x, y) in self.traj:
                        f.write('{:.3f},{:.3f}\n'.format(x, y))
            except Exception:
                pass
        if self.optimized_traj and self.session and os.path.isdir(self.session):
            try:
                with open(os.path.join(self.session, 'trajectory_optimized.csv'), 'w') as f:
                    f.write('x,y\n')
                    for (x, y) in self.optimized_traj:
                        f.write('{:.3f},{:.3f}\n'.format(x, y))
            except Exception:
                pass
        if self.graph_segments and self.session and os.path.isdir(self.session):
            try:
                with open(os.path.join(self.session, 'pose_graph_edges.csv'), 'w') as f:
                    f.write('x1,y1,x2,y2\n')
                    for ((x1, y1), (x2, y2)) in self.graph_segments:
                        f.write('{:.3f},{:.3f},{:.3f},{:.3f}\n'.format(
                            x1, y1, x2, y2))
            except Exception:
                pass
        if self.gear_events and self.session and os.path.isdir(self.session):
            try:
                with open(os.path.join(self.session, 'gear_events.csv'), 'w') as f:
                    f.write('elapsed_s,gear\n')
                    for elapsed, gear in self.gear_events:
                        f.write('{:.3f},{}\n'.format(elapsed, self.gear_display(gear)))
            except Exception:
                pass
        if self.session and os.path.isdir(self.session):
            try:
                has_map = all(os.path.isfile(os.path.join(self.session, name))
                              for name in ('map.pgm', 'map.yaml'))
                bag_metadata = os.path.join(self.session, 'bag', 'metadata.yaml')
                bag_closed = (os.path.isfile(bag_metadata)
                              and os.path.getsize(bag_metadata) > 0)
                status = 'incomplete_no_map'
                if has_map:
                    status = ('complete' if saved_final and self.inputs_ready and bag_closed
                              and (finalizer is None or finalizer.status == 'complete')
                              and reason in ('requested', 'service_requested') else 'partial_map')
                final_traj = self.optimized_traj or self.traj
                endpoint_distance = 0.0
                if len(final_traj) >= 2:
                    endpoint_distance = math.sqrt(
                        (final_traj[-1][0] - final_traj[0][0]) ** 2
                        + (final_traj[-1][1] - final_traj[0][1]) ** 2)
                self.append_metadata(
                    'scan_end: {}\nstatus: {}\nstop_reason: {}\nbag_metadata_present: {}\n'
                    'pose_jumps: {}\n'
                    'trajectory_source: {}\n'
                    'trajectory_endpoint_distance_m: {:.3f}\n'.format(
                        time.strftime('%Y%m%d_%H%M%S'), status, reason, bag_closed,
                        self.pose_jump_count, self.trajectory_source,
                        endpoint_distance))
            except Exception:
                pass
        self.active_algo = None
        self.get_logger().info('lidar + SLAM stopped, motor off')

    def tick(self):
        if self.stopping:
            if time.monotonic() >= self.stop_deadline:
                self._complete_stop(self.stop_reason)
            else:
                self.write_live_status()
            return
        if not self.mapping:
            if (self.start_pending_since is not None
                    and time.monotonic() - self.start_pending_since >= START_SETTLE_SEC):
                self.start_pending_since = None
                self.start_mapping()
            return
        self._tick += 1
        failed_proc = next(
            ((name, proc) for name, proc in self.required_procs.items()
             if proc.poll() is not None), None)
        if failed_proc is not None:
            name, proc = failed_proc
            exit_code = proc.returncode
            self.get_logger().error(
                '{} process exited unexpectedly with code {}'.format(
                    name, exit_code))
            self.append_metadata(
                'process_exit: {},{}\n'.format(name, exit_code))
            self.stop_mapping(reason='{}_process_exited'.format(name), finalize=False)
            return
        if self._tick % 2 == 0 and not self.sensors_healthy():
            self.get_logger().error(
                'sensor health lost during mapping - saving and stopping SLAM')
            self.stop_mapping(reason='sensor_health_lost', finalize=False)
            return
        now = time.monotonic()
        if not self.check_session_inputs(now):
            return
        moving_recently = now - self.last_motion_rx < 2.0
        map_age = now - self.last_map_rx if self.last_map_rx else float('inf')
        if (now - self.start_mono > 20.0 and moving_recently
                and map_age > MAP_STALL_TIMEOUT_SEC):
            self.get_logger().error(
                'map update stalled for {:.1f}s while moving'.format(map_age))
            self.append_metadata('map_stall_seconds: {:.3f}\n'.format(map_age))
            self.stop_mapping(reason='map_update_stalled', finalize=False)
            return
        if self._tick % 2 == 0:
            self.write_live_status()
        if self._tick % 20 == 0:
            free = shutil.disk_usage(MAPS_DIR).free
            if free < MIN_RUNTIME_FREE_BYTES:
                self.get_logger().error(
                    'disk safety stop: only {:.2f} GiB free'.format(free / 1024 ** 3))
                self.stop_mapping(reason='low_disk', finalize=False)
                return
        self.update_pose()
        if self._map_dirty or (self._tick % 2 == 0):  # re-render on new map or every 1s (traj moves)
            self._map_dirty = False
            self.write_preview()
        if self._tick % AUTOSAVE_TICKS == 0:
            try:
                self.save_map()
            except OSError as error:
                self.get_logger().error('map autosave failed: {}'.format(error))
                self.stop_mapping(reason='map_write_failed', finalize=False)

    def update_pose(self):
        t = None
        for frame in ('base_footprint', 'base_link', 'laser'):
            try:
                t = self.tf_buf.lookup_transform('map', frame, RclTime())
                self.pose_frame = frame
                break
            except Exception:
                continue
        if t is None:
            return
        try:
            x = t.transform.translation.x
            y = t.transform.translation.y
            if self.traj:
                step = math.sqrt(
                    (x - self.traj[-1][0]) ** 2 + (y - self.traj[-1][1]) ** 2)
                if step > MAX_POSE_STEP_M:
                    self.pose_jump_count += 1
                    self.get_logger().error(
                        'SLAM pose jump detected: {:.2f} m'.format(step))
            if not self.traj or (x - self.traj[-1][0]) ** 2 + (y - self.traj[-1][1]) ** 2 > 0.0025:
                self.traj.append((x, y))
        except Exception:
            return

    def render_preview(self, m, ppm_path):
        """Color preview: map + trajectory (red) + robot position (blue)."""
        w, h, res = m.info.width, m.info.height, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        data = np.array(m.data, dtype=np.int8).reshape((h, w))
        img = np.full((h, w), 205, dtype=np.uint8)
        img[(data >= 0) & (data <= 25)] = 254   # free
        img[data >= 55] = 0                     # occupied (gmapping=100, carto>=55)
        img = np.flipud(img)
        rgb = np.stack([img, img, img], axis=-1)

        def px(x, y):
            c = int((x - ox) / res)
            r = h - 1 - int((y - oy) / res)
            return r, c

        segments = self.graph_segments
        if not segments:
            segments = list(zip(self.traj, self.traj[1:]))

        # Draw either the optimized pose graph/path or, until one is
        # available, the live TF history. Rasterize each line so graph
        # corrections replace the complete old trajectory on the next frame.
        for ((x1, y1), (x2, y2)) in segments:
            r1, c1 = px(x1, y1)
            r2, c2 = px(x2, y2)
            steps = max(abs(r2 - r1), abs(c2 - c1), 1)
            for step in range(steps + 1):
                fraction = float(step) / steps
                r = int(round(r1 + (r2 - r1) * fraction))
                c = int(round(c1 + (c2 - c1) * fraction))
                if 0 <= r < h and 0 <= c < w:
                    rgb[max(0, r - 1):r + 2,
                        max(0, c - 1):c + 2] = (220, 40, 40)
        if self.traj:
            r, c = px(*self.traj[-1])
            if 0 <= r < h and 0 <= c < w:
                rgb[max(0, r - 2):r + 3, max(0, c - 2):c + 3] = (0, 90, 255)

        tmp = ppm_path + '.tmp'
        with open(tmp, 'wb') as f:
            f.write('P6\n{} {}\n255\n'.format(w, h).encode())
            f.write(rgb.astype(np.uint8).tobytes())
        os.replace(tmp, ppm_path)

    def render_pgm(self, m, pgm_path):
        w, h = m.info.width, m.info.height
        data = np.array(m.data, dtype=np.int8).reshape((h, w))
        img = np.full((h, w), 205, dtype=np.uint8)
        img[(data >= 0) & (data <= 25)] = 254   # free
        img[data >= 55] = 0                     # occupied (gmapping=100, carto>=55)
        img = np.flipud(img)
        tmp = pgm_path + '.tmp'
        with open(tmp, 'wb') as f:
            f.write('P5\n{} {}\n255\n'.format(w, h).encode())
            f.write(img.tobytes())
        os.replace(tmp, pgm_path)

    def write_preview(self):
        if self.last_map is None:
            return
        try:
            self.render_preview(self.last_map, os.path.join(MAPS_DIR, 'live_preview.ppm'))
        except Exception as e:
            self.get_logger().warn('preview failed: {}'.format(e))

    def save_map(self, final=False):
        m = self.last_map
        if m is None or self.session is None:
            if final:
                self.get_logger().warn('no /map received this session — nothing to save')
            return False
        w, h, res = m.info.width, m.info.height, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        self.render_pgm(m, os.path.join(self.session, 'map.pgm'))
        yaml_path = os.path.join(self.session, 'map.yaml')
        yaml_tmp = yaml_path + '.tmp'
        with open(yaml_tmp, 'w') as f:
            f.write('image: map.pgm\nresolution: {}\norigin: [{}, {}, 0.0]\n'
                    'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'.format(res, ox, oy))
        os.replace(yaml_tmp, yaml_path)
        if final:
            self.append_metadata(
                'map: {}x{} res={}\n'.format(w, h, res))
            self.get_logger().info('final map saved: {}x{}'.format(w, h))
        return True


def main():
    rclpy.init()
    node = SlamSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.mapping:
            node.stop_mapping(reason='supervisor_shutdown', finalize=False)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
