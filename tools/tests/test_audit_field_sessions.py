"""Exercise the offline field audit using small synthetic ROS 2 fixtures."""
from contextlib import closing
import csv
import importlib.util
import json
from pathlib import Path
import sqlite3
import struct
import tempfile
import unittest


spec = importlib.util.spec_from_file_location(
    'audit_field_sessions', Path(__file__).parents[1] / 'audit_field_sessions.py')
audit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


class FieldAuditTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name) / 'field_sessions'
        self.out = self.root.parent / 'reports'
        self.session = self.root / '20260722_123456_gmapping'
        self.bag = self.session / 'bag' / 'bag_0.db3'
        self.bag.parent.mkdir(parents=True)

    def test_map_pair_and_status_are_independent(self):
        self.session.joinpath('metadata.txt').write_bytes(b'algo: gmap\x00ping\n')
        self.session.joinpath('map.yaml').write_bytes(b'image: map.pgm\nresolution: 0.05\n')
        pgm = self.session / 'map.pgm'
        header = b'P5\n2 1\n255\n'
        for data, expected in [(b'', 'empty'), (header + b'\x00', 'invalid'),
                               (header + b'\xcd\xcd', 'all_unknown'),
                               (header + b'\xcd\xfe', 'one_known_class'),
                               (header + b'\x00\xfe', 'occupied_and_free')]:
            with self.subTest(state=expected):
                pgm.write_bytes(data)
                row = audit.session(self.session)
                self.assertEqual(row['map_pair'], 1)
                self.assertEqual(row['map_state'], expected)
                self.assertEqual(row['status'], 'missing')
                self.assertEqual(row['algo'], 'gmapping')
                self.assertIn('metadata_nul', row['flags'])

    def test_reports_reproduce_without_exposing_free_text_or_overwriting(self):
        self.session.joinpath('metadata.txt').write_bytes(
            b'status: complete\nstop_reason: private string\n')
        result = audit.audit(self.root, self.out)
        self.assertEqual(result['totals']['complete'], 1)
        self.assertEqual(result['flags']['complete_without_readable_map'], 1)
        self.assertEqual(json.loads((self.out / 'field_summary.json').read_text()), result)
        with (self.out / 'field_sessions.csv').open() as stream:
            row, = csv.DictReader(stream)
        self.assertEqual(row['stop_reason'], 'unrecognized')
        self.assertEqual(row['vel_raw_decoded'], '0')
        self.assertEqual(row['bag_manifest'], 'no_bag')
        with self.assertRaises(FileExistsError):
            audit.audit(self.root, self.out)
        with self.assertRaises(ValueError):
            audit.audit(self.root, self.session)
        other = self.out.parent / 'repeat'
        audit.audit(self.root, other)
        for path in self.out.iterdir():
            self.assertEqual(path.read_bytes(), (other / path.name).read_bytes())

    def test_nonempty_wal_and_motion_samples_are_read_without_modifying_input(self):
        with closing(sqlite3.connect(self.bag)) as db:
            db.execute('PRAGMA journal_mode=WAL')
            db.executescript("""
                CREATE TABLE topics(id INTEGER, name TEXT, type TEXT, serialization_format TEXT);
                CREATE TABLE messages(id INTEGER, topic_id INTEGER, timestamp INTEGER, data BLOB);
                INSERT INTO topics VALUES(1, '/scan', 'sensor_msgs/msg/LaserScan', 'cdr');
                INSERT INTO topics VALUES(2, '/vel_raw', 'geometry_msgs/msg/Twist', 'cdr');
                INSERT INTO topics VALUES(3, '/cmd_vel', 'geometry_msgs/msg/Twist', 'cdr');
                INSERT INTO topics VALUES(4, '/info', 'sensor_msgs/msg/CameraInfo', 'cdr');
                INSERT INTO topics VALUES(5, '/image', 'sensor_msgs/msg/Image', 'cdr');
            """)
            db.execute('PRAGMA wal_checkpoint(TRUNCATE)')
            # Only the WAL contains these messages. The steering value in y
            # must not turn a zero linear.x into a nonzero x measurement.
            raw = b'\0\1\0\0' + struct.pack('<6d', 0, 45, 0, 0, 0, 0)
            cmd = b'\0\0\0\0' + struct.pack('>6d', -0.5, 0, 0, 0, 0, 0)
            db.executemany('INSERT INTO messages VALUES(?,?,?,?)', [
                (1, 1, 10, b''), (2, 2, 20, raw), (3, 3, 30, cmd),
                (4, 4, 40, b''), (5, 5, 50, b''), (6, 2, 60, b'unexpected')])
            db.commit()
            self.bag.with_name('metadata.yaml').write_bytes(
                b'rosbag2_bagfile_information:\n  duration:\n    nanoseconds: 50\n  message_count: 6\n')
            before = {p: p.read_bytes() for p in self.bag.parent.iterdir()}
            row = audit.session(self.session)
            self.assertEqual(before, {p: p.read_bytes() for p in self.bag.parent.iterdir()})
            self.assertEqual(row['quick_check_ok'], 1)
            self.assertEqual(row['bag_manifest'], 'matched')
            self.assertEqual(row['nonempty_wal'], 1)
            self.assertEqual(row['messages'], 6)
            self.assertEqual(row['scan_messages'], 1)
            self.assertEqual(row['bag_span_s'], 50e-9)
            self.assertEqual(row['vel_raw_decoded'], 1)
            self.assertEqual(row['vel_raw_x_nonzero'], 0)
            self.assertEqual(row['cmd_vel_x_nonzero'], 1)
            self.assertEqual(row['camera_info'], 1)
            self.assertEqual(row['image_or_rgbd'], 1)
            self.assertIn('vel_raw_decode_gap', row['flags'])

    def test_unreadable_bag_is_not_counted_as_empty(self):
        self.bag.write_bytes(b'broken database')
        row = audit.session(self.session)
        self.assertEqual(row['quick_check_ok'], 0)
        self.assertIn('bag_read_error', row['flags'])
        self.assertNotIn('empty_bag', row['flags'])

    def test_rtab_payload_counts_exclude_nulls_and_empty_blobs(self):
        with closing(sqlite3.connect(self.session / 'rtabmap.db')) as db:
            db.executescript("""
                CREATE TABLE Node(id INTEGER);
                CREATE TABLE Link(type INTEGER);
                CREATE TABLE Data(image BLOB, depth BLOB, calibration BLOB, scan BLOB);
                INSERT INTO Node VALUES (1);
                INSERT INTO Data VALUES (X'01', X'', NULL, X'02');
            """)
        row = audit.session(self.session)
        self.assertEqual(row['rtab_nodes'], 1)
        self.assertEqual(row['rtab_links'], 0)
        self.assertEqual(row['rtab_image_rows'], 1)
        self.assertEqual(row['rtab_depth_rows'], 0)
        self.assertEqual(row['rtab_calibration_rows'], 0)
        self.assertEqual(row['rtab_scan_rows'], 1)


if __name__ == '__main__':
    unittest.main()
