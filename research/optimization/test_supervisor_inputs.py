"""Check SLAM input handling without starting ROS or opening a serial port."""

import importlib.util
import stat
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch


class SupervisorInputsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        imports = {
            'rclpy.node': 'Node', 'rclpy.time': 'Time',
            'tf2_ros': 'Buffer TransformListener',
            'rclpy.qos': 'QoSProfile DurabilityPolicy qos_profile_sensor_data',
            'std_msgs.msg': 'Bool Float32 Int32 String', 'geometry_msgs.msg': 'Twist',
            'nav_msgs.msg': 'OccupancyGrid Odometry Path', 'sensor_msgs.msg': 'Image Imu LaserScan',
            'rtabmap_msgs.msg': 'MapGraph',
            'std_srvs.srv': 'Trigger', 'visualization_msgs.msg': 'MarkerArray',
            'slam_finalization': 'SessionFinalizer snapshot_configuration',
            'numpy': '', 'serial': '', 'rclpy': '',
        }
        stubs = {name: types.SimpleNamespace(**{attr: object for attr in attrs.split()})
                 for name, attrs in imports.items()}
        spec = importlib.util.spec_from_file_location(
            'slam_supervisor', Path(__file__).parents[1] / 'slam_supervisor.py')
        cls.module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, stubs):
            spec.loader.exec_module(cls.module)

    def setUp(self):
        self.node = self.module.SlamSupervisor.__new__(self.module.SlamSupervisor)
        self.node.active_algo = 'gmapping'
        self.node.last_scan_rx = None
        self.node.last_rgb_rx = None
        self.node.last_depth_rx = None
        self.node.inputs_ready = False
        self.node.start_mono = 100
        self.node.startup_retries = 0
        self.node.get_logger = Mock()
        self.node.stop_mapping = Mock()
        self.node.start_mapping = Mock()
        self.node.append_metadata = Mock()

    def test_missing_device_is_reported_at_preflight(self):
        self.node.sensors_healthy = Mock(return_value=True)
        with patch.object(self.module.os, 'stat', side_effect=FileNotFoundError(2, 'missing')), \
                patch.object(self.module.shutil, 'disk_usage',
                             return_value=types.SimpleNamespace(free=4 * 1024 ** 3)):
            self.assertEqual(self.node.start_faults(), ['/dev/rplidar unavailable: missing'])

    def test_healthy_preflight(self):
        self.node.sensors_healthy = Mock(return_value=True)
        with patch.object(self.module.os, 'stat', return_value=types.SimpleNamespace(st_mode=stat.S_IFCHR)), \
                patch.object(self.module.shutil, 'disk_usage',
                             return_value=types.SimpleNamespace(free=4 * 1024 ** 3)):
            self.assertEqual(self.node.start_faults(), [])

    def test_lidar_drop_stops_session_after_first_scan(self):
        self.node.last_scan_rx = 101
        self.assertTrue(self.node.check_session_inputs(101))
        self.assertFalse(self.node.check_session_inputs(104))
        self.node.stop_mapping.assert_called_once_with(reason='sensor_stream_lost', finalize=False)

    def test_rgbd_startup_grace_and_single_retry(self):
        self.node.active_algo = 'rtabmap_rgbd'
        self.node.last_scan_rx = 114
        self.node.last_rgb_rx = 114
        self.assertTrue(self.node.check_session_inputs(114))
        self.assertFalse(self.node.check_session_inputs(115))
        self.node.start_mapping.assert_called_once_with(retry_algo='rtabmap_rgbd')
        self.assertFalse(self.node.check_session_inputs(115))
        self.node.stop_mapping.assert_called_with(reason='sensor_start_failed', finalize=False)

    def test_rtabmap_graph_exports_optimized_poses_and_actual_edges(self):
        self.node.mapping = True
        self.node.active_algo = 'rtabmap'
        self.node.trajectory_source = 'live_tf'
        graph = types.SimpleNamespace(
            header=types.SimpleNamespace(frame_id='map'),
            poses_id=[2, -1, 1, 3],
            poses=[types.SimpleNamespace(position=types.SimpleNamespace(x=i, y=0))
                   for i in (2, -1, 1, 3)],
            links=[types.SimpleNamespace(from_id=a, to_id=b)
                   for a, b in ((1, 2), (2, 1), (1, 3), (3, 3), (3, -1), (3, 4))])
        self.node.rtab_graph_cb(graph)
        self.assertEqual(self.node.optimized_traj, [(1, 0), (2, 0), (3, 0)])
        self.assertEqual(self.node.graph_segments, [((1, 0), (2, 0)), ((1, 0), (3, 0))])
        self.node.rtab_path_cb(None)
        self.assertEqual(self.node.trajectory_source, 'rtabmap_pose_graph')

    def test_rtabmap_graph_ignores_invalid_pose_frame(self):
        self.node.mapping = True
        self.node.active_algo = 'rtabmap'
        self.node.trajectory_source = 'live_tf'
        self.node.rtab_graph_cb(types.SimpleNamespace(header=types.SimpleNamespace(frame_id='odom')))
        self.assertEqual(self.node.trajectory_source, 'live_tf')

    def check_stop_status(self, reason, has_bag_metadata, expected):
        with tempfile.TemporaryDirectory() as directory:
            self.node.session = directory
            path = Path(directory)
            (path / 'map.pgm').touch()
            (path / 'map.yaml').touch()
            if has_bag_metadata:
                (path / 'bag').mkdir()
                (path / 'bag' / 'metadata.yaml').write_text('bag metadata')
            self.node.inputs_ready = True
            self.node.finalizer = None
            self.node.procs = []
            self.node.nodes_log = None
            self.node.traj = self.node.optimized_traj = []
            self.node.graph_segments = self.node.gear_events = []
            self.node.pose_jump_count = 0
            self.node.trajectory_source = 'live_tf'
            self.node.save_map = Mock(return_value=True)
            self.node.lidar_motor_off = Mock()
            with patch.object(self.module, 'MAPS_DIR', directory), \
                    patch.object(self.module, 'LIVE_STATUS', str(path / 'live_status.json')), \
                    patch.object(self.module.time, 'sleep'):
                self.node._complete_stop(reason)
            self.assertIn('status: ' + expected + '\n', self.node.append_metadata.call_args.args[0])

    def test_session_status_reflects_stop_reason_and_bag_metadata(self):
        for reason, has_bag_metadata, expected in (
                ('requested', True, 'complete'),
                ('requested', False, 'partial_map'),
                ('sensor_stream_lost', True, 'partial_map')):
            with self.subTest(reason=reason, has_bag_metadata=has_bag_metadata):
                self.check_stop_status(reason, has_bag_metadata, expected)


if __name__ == '__main__':
    unittest.main()
