#!/usr/bin/env python3
"""Rebuild the field inventory from an extracted, offline ROSMASTER snapshot.

Use --root for the directory directly containing the timestamped sessions.
Only reports are written. No ROS installation or third-party packages required.
"""
from __future__ import annotations

import argparse
from collections import Counter
from contextlib import closing, contextmanager
import csv
import json
import math
from pathlib import Path
import re
import shutil
import sqlite3
import struct
import tempfile


ALGORITHMS = {'gmapping', 'cartographer', 'slam_toolbox', 'rtabmap', 'rtabmap_rgbd'}
STATUS = {'complete', 'incomplete_no_map'}
STOPS = {'requested', 'map_update_stalled', 'sensor_health_lost',
         'slam_process_exited', 'supervisor_shutdown'}
TWISTS = {'/vel_raw': 'vel_raw', '/cmd_vel': 'cmd_vel'}
IMAGE_TYPES = {'sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage',
               'rtabmap_msgs/msg/RGBDImage', 'rtabmap_ros/msg/RGBDImage'}


@contextmanager
def snapshot(path):
    """Keep SQLite and its shared-memory files away from the original evidence."""
    with tempfile.TemporaryDirectory() as tmp:
        copy = Path(tmp) / path.name
        shutil.copyfile(path, copy)
        wal = Path(str(path) + '-wal')
        # A nonempty WAL may contain committed data missing in the main file.
        # Read it on a scratch copy. SQLite rebuilds the disposable -shm index.
        if wal.exists() and wal.stat().st_size:
            shutil.copyfile(wal, Path(str(copy) + '-wal'))
        with closing(sqlite3.connect(copy.as_uri() + '?mode=ro', uri=True)) as db:
            db.execute('PRAGMA query_only=ON')
            yield db


def fields(data):
    """Read the flat key/value lines emitted by the supervisor and map saver."""
    result = {}
    for line in data.replace(b'\0', b'').decode('utf-8', 'replace').splitlines():
        key, sep, value = line.partition(':')
        if sep:
            result[key.strip()] = value.strip()
    return result


def inspect_map(folder, row, flags):
    pgm, yaml = folder / 'map.pgm', folder / 'map.yaml'
    row.update(map_pair=int(pgm.is_file() and yaml.is_file()), map_state='absent',
               width_px=None, height_px=None, resolution_m=None,
               occupied_px=None, free_px=None, unknown_px=None)
    if not row['map_pair']:
        if pgm.exists() or yaml.exists():
            flags.append('unpaired_map')
        return
    data, config = pgm.read_bytes(), yaml.read_bytes()
    if not data or not config:
        row['map_state'] = 'empty'
        flags.append('empty_map')
        return
    # Validate the exact 8-bit P5 variant produced by this robot.
    header = re.match(rb'P5\n(\d+) (\d+)\n255\n', data)
    meta = fields(config)
    try:
        resolution = float(meta.get('resolution', ''))
    except ValueError:
        resolution = 0
    if header:
        width, height = map(int, header.groups())
        pixels = data[header.end():]
    if (not header or width * height != len(pixels) or not pixels
            or meta.get('image') != 'map.pgm' or not math.isfinite(resolution)
            or resolution <= 0 or pixels.translate(None, b'\x00\xcd\xfe')):
        flags.append('unsupported_or_invalid_map')
        row['map_state'] = 'invalid'
        return
    row.update(width_px=width, height_px=height, resolution_m=resolution,
               occupied_px=pixels.count(0), free_px=pixels.count(254),
               unknown_px=pixels.count(205))
    if row['occupied_px'] and row['free_px']:
        row['map_state'] = 'occupied_and_free'
    elif row['unknown_px'] == len(pixels):
        row['map_state'] = 'all_unknown'
        flags.append('all_unknown')
    else:
        row['map_state'] = 'one_known_class'
        flags.append('one_known_class')


def twist_x(payload):
    """Decode linear.x for a plain ROS 2 CDR Twist (header and six doubles)."""
    if len(payload) != 52 or payload[:2] not in (b'\0\0', b'\0\1'):
        return None
    value = struct.unpack_from('<d' if payload[1] else '>d', payload, 4)[0]
    return value if math.isfinite(value) else None


def read_bag(path):
    """Return one SQLite file's statistics, including all topics in the span."""
    counts = Counter(bag_files=1)
    wal = Path(str(path) + '-wal')
    counts['nonempty_wal'] = int(wal.exists() and wal.stat().st_size > 0)
    with snapshot(path) as db:
        counts['quick_check_ok'] = int(db.execute('PRAGMA quick_check').fetchall() == [('ok',)])
        n, start, end = db.execute(
            'SELECT COUNT(*), MIN(timestamp), MAX(timestamp) FROM messages').fetchone()
        counts.update(messages=n, nonempty_bags=int(n > 0), span_ns=(end - start if n else 0))
        for key, name, kind, encoding, n in db.execute(
                'SELECT t.id, t.name, t.type, t.serialization_format, COUNT(m.id) '
                'FROM topics t LEFT JOIN messages m ON m.topic_id=t.id GROUP BY t.id'):
            if name == '/scan':
                counts['scan_messages'] += n
            if kind == 'sensor_msgs/msg/CameraInfo':
                counts['camera_info'] += n
            if kind in IMAGE_TYPES:
                counts['image_or_rgbd'] += n
            if name not in TWISTS:
                continue
            field = TWISTS[name]
            counts[field + '_samples'] += n
            if kind == 'geometry_msgs/msg/Twist' and encoding == 'cdr':
                for data, in db.execute('SELECT data FROM messages WHERE topic_id=?', (key,)):
                    x = twist_x(data)
                    if x is not None:
                        counts[field + '_decoded'] += 1
                        counts[field + '_x_nonzero'] += int(x != 0.0)
    return counts


def bag_manifest(path, counts):
    """Cross-check the top-level totals of the Foxy rosbag2 metadata format."""
    if not path.is_file():
        return 'missing'
    raw = path.read_bytes()
    if not raw:
        return 'empty'
    n = re.search(rb'^  message_count: (\d+)\s*$', raw, re.M)
    span = re.search(rb'^  duration:\s+nanoseconds: (\d+)\s*$', raw, re.M)
    if not n or not span:
        return 'unrecognized'
    if int(n[1]) != counts['messages'] or int(span[1]) != counts['span_ns']:
        return 'mismatch'
    return 'matched'


def inspect_bags(folder, row, flags):
    counts = Counter()
    for path in sorted(folder.rglob('*.db3')):
        try:
            counts.update(read_bag(path))
        except sqlite3.Error:
            counts.update(bag_files=1, read_errors=1)
            flags.append('bag_read_error')
    for name in ('bag_files', 'quick_check_ok', 'nonempty_bags', 'nonempty_wal',
                 'messages', 'scan_messages', 'camera_info', 'image_or_rgbd'):
        row[name] = counts[name]
    row['bag_span_s'] = counts['span_ns'] / 1e9
    if not counts['bag_files']:
        flags.append('no_bag')
        row['bag_manifest'] = 'no_bag'
    elif counts['bag_files'] == 1 and not counts['read_errors']:
        row['bag_manifest'] = bag_manifest(folder / 'bag' / 'metadata.yaml', counts)
        if row['bag_manifest'] != 'matched':
            flags.append('bag_manifest_' + row['bag_manifest'])
    else:
        row['bag_manifest'] = 'unchecked'
    if counts['nonempty_wal']:
        flags.append('nonempty_wal')
    if counts['quick_check_ok'] != counts['bag_files']:
        flags.append('bag_integrity_unverified')
    if counts['bag_files'] > counts['nonempty_bags'] + counts['read_errors']:
        flags.append('empty_bag')
    if counts['messages'] and not counts['scan_messages']:
        flags.append('messages_without_scan')
    for field in TWISTS.values():
        for suffix in ('_samples', '_decoded', '_x_nonzero'):
            row[field + suffix] = counts[field + suffix]
        if counts[field + '_decoded'] != counts[field + '_samples']:
            flags.append(field + '_decode_gap')


def inspect_rtab(path, row, flags):
    row.update(rtab_db=int(path.is_file()), rtab_nodes=None, rtab_links=None,
               rtab_image_rows=None, rtab_depth_rows=None,
               rtab_calibration_rows=None, rtab_scan_rows=None)
    if not row['rtab_db']:
        return
    try:
        with snapshot(path) as db:
            if db.execute('PRAGMA quick_check').fetchall() != [('ok',)]:
                flags.append('rtab_integrity_unverified')
            row['rtab_nodes'] = db.execute('SELECT COUNT(*) FROM Node').fetchone()[0]
            row['rtab_links'] = db.execute('SELECT COUNT(*) FROM Link').fetchone()[0]
            for name in ('image', 'depth', 'calibration', 'scan'):
                row['rtab_' + name + '_rows'] = db.execute(
                    f'SELECT COUNT(*) FROM Data WHERE length({name}) > 0').fetchone()[0]
    except sqlite3.Error:
        flags.append('rtab_read_error')


def session(folder):
    flags = []
    stamp = folder.name[:8]
    row = {'session': folder.name, 'date': f'{stamp[:4]}-{stamp[4:6]}-{stamp[6:]}'}
    path = folder / 'metadata.txt'
    raw = path.read_bytes() if path.is_file() else b''
    if not raw:
        flags.append('no_metadata_content')
    if b'\0' in raw:
        flags.append('metadata_nul')
    meta = fields(raw)
    for name, options in [('algo', ALGORITHMS), ('status', STATUS), ('stop_reason', STOPS)]:
        value = meta.get(name)
        row[name] = value if value in options else ('unrecognized' if value else 'missing')
    if row['status'] == 'missing':
        flags.append('no_status')
    inspect_map(folder, row, flags)
    if row['status'] == 'complete' and row['map_state'] in {'absent', 'invalid', 'empty'}:
        flags.append('complete_without_readable_map')
    if row['status'] == 'incomplete_no_map' and row['map_pair']:
        flags.append('map_despite_incomplete')
    inspect_bags(folder, row, flags)
    for key in ('trajectory', 'trajectory_optimized', 'pose_graph_edges'):
        path = folder / (key + '.csv')
        row[key + '_rows'] = None
        if path.is_file():
            with path.open('rb') as stream:
                next(stream, None)  # header
                row[key + '_rows'] = sum(bool(line.strip()) for line in stream)
            if not row[key + '_rows']:
                flags.append('empty_' + key)
    inspect_rtab(folder / 'rtabmap.db', row, flags)
    row['flags'] = '|'.join(flags)
    return row


def tally(rows, key):
    return dict(sorted(Counter(row[key] for row in rows).items()))


def totals(rows):
    velocity = [r for r in rows if r['vel_raw_decoded']]
    return {
        'sessions': len(rows),
        'complete': sum(r['status'] == 'complete' for r in rows),
        'incomplete_no_map': sum(r['status'] == 'incomplete_no_map' for r in rows),
        'status_missing': sum(r['status'] == 'missing' for r in rows),
        'map_pairs': sum(r['map_pair'] for r in rows),
        'readable_maps': sum(r['width_px'] is not None for r in rows),
        'maps_with_known_cells': sum(bool(r['occupied_px'] or r['free_px']) for r in rows),
        'bags': sum(r['bag_files'] for r in rows),
        'quick_check_ok': sum(r['quick_check_ok'] for r in rows),
        'nonempty_bags': sum(r['nonempty_bags'] for r in rows),
        'sessions_with_scan': sum(r['scan_messages'] > 0 for r in rows),
        'messages': sum(r['messages'] for r in rows),
        'scan_messages': sum(r['scan_messages'] for r in rows),
        'bag_span_s': sum(round(r['bag_span_s'] * 1e9) for r in rows) / 1e9,
        'sessions_with_vel_raw': len(velocity),
        'sessions_with_nonzero_vel_raw_x': sum(r['vel_raw_x_nonzero'] > 0 for r in velocity),
        'rtab_databases': sum(r['rtab_db'] for r in rows),
    }


def audit(root, out):
    if root.resolve() == out.resolve() or root.resolve() in out.resolve().parents:
        raise ValueError('Choose an output directory outside the raw snapshot.')
    names = re.compile(r'\d{8}_\d{6}(?:_(?:' + '|'.join(sorted(ALGORITHMS)) + r')(?:_gear\d+)?)?')
    folders = sorted(f for f in root.iterdir() if f.is_dir())
    if not folders or any(not names.fullmatch(f.name) for f in folders):
        raise ValueError('Expected a directory containing only timestamped ROSMASTER sessions.')
    out.mkdir(parents=True, exist_ok=True)
    csv_path, json_path = out / 'field_sessions.csv', out / 'field_summary.json'
    if csv_path.exists() or json_path.exists():
        raise FileExistsError('Refusing to overwrite an existing report.')
    rows = [session(folder) for folder in folders]
    summary = {
        'definitions': {
            'session': 'One timestamped directory. Date comes from the name. Status and algo come from metadata.txt.',
            'map_pairs': 'Both map.pgm and map.yaml exist, even if empty.',
            'readable_maps': 'P5 dimensions, payload size, pixels (0, 205, 254), image reference and positive resolution checked.',
            'known_cells': 'At least one occupied (0) or free (254) cell. No accuracy inference.',
            'bag_span_s': 'Sum of per-db3 last minus first timestamps over all messages. Empty bags add zero.',
            'quick_check_ok': 'Count of bag SQLite files passing PRAGMA quick_check. Replay is untested.',
            'bag_manifest': 'Single-file bag message count and span compared with bag/metadata.yaml.',
            'motion': 'Nonzero decoded Twist.linear.x samples on /vel_raw (feedback) or /cmd_vel (commands). Missing data cannot establish rest.',
            'image_or_rgbd': 'Bag messages typed Image, CompressedImage or RGBDImage. CameraInfo is counted separately.',
            'rtab': 'Only databases present in the input. Payload counts are nonempty rows, without image decoding.',
            'trajectory': 'Nonblank rows after CSV header. Blank field means file absent.',
        },
        'totals': totals(rows),
        'by_algorithm': {k: totals([r for r in rows if r['algo'] == k]) for k in tally(rows, 'algo')},
        'by_date': {k: totals([r for r in rows if r['date'] == k]) for k in tally(rows, 'date')},
        'map_state_by_status': {k: tally([r for r in rows if r['status'] == k], 'map_state')
                                for k in tally(rows, 'status')},
        'stop_reason': tally(rows, 'stop_reason'),
        'bag_manifest': tally(rows, 'bag_manifest'),
        'flags': dict(sorted(Counter(f for r in rows for f in r['flags'].split('|') if f).items())),
    }
    with csv_path.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    with json_path.open('x', encoding='utf-8', newline='\n') as stream:
        json.dump(summary, stream, indent=2)
        stream.write('\n')
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--out', type=Path, default=Path('audit_output/field'))
    args = parser.parse_args()
    print(json.dumps(audit(args.root, args.out)['totals'], indent=2))
