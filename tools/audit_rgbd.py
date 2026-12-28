#!/usr/bin/env python3
"""Audit an archived RTAB-Map RGB-D session without exporting images or log text.

Run with the directory containing rtabmap.db and nodes.log. This checks stored
frames, not the live camera. The warning distribution excludes unlogged pairs.
"""

from __future__ import annotations

import argparse
from collections import Counter
from contextlib import closing
import hashlib
import io
import json
from pathlib import Path
import re
import sqlite3
import statistics

from PIL import Image


SYNC_WARNING = re.compile(
    r"\[rgbd_sync\]: The time difference between rgb and depth frames is high "
    r"\(diff=(\d+(?:\.\d+)?)s,"
)


def warning_stats(log: Path) -> dict:
    with log.open(encoding="utf-8", errors="replace") as stream:
        delays = [float(match.group(1)) * 1000 for line in stream
                  for match in SYNC_WARNING.finditer(line)]
    return {
        "population": "Only logged high RGB/depth time differences, not all pairs",
        "count": len(delays),
        "min_ms": round(min(delays), 6) if delays else None,
        "median_ms": round(statistics.median(delays), 6) if delays else None,
        "max_ms": round(max(delays), 6) if delays else None,
    }


def frame_stats(db: sqlite3.Connection, field: str) -> dict:
    """Decode every populated row, including duplicates. Reject unknown encodings."""
    if field not in ("image", "depth"):
        raise ValueError("Expected the image or depth column")
    depth = field == "depth"
    formats = Counter()
    digests = set()
    total_bytes = zero_frames = 0
    low = high = None
    for (blob,) in db.execute(f"SELECT {field} FROM Data WHERE length({field}) > 0"):
        total_bytes += len(blob)
        digests.add(hashlib.sha256(blob).digest())
        with Image.open(io.BytesIO(blob), formats=["JPEG", "PNG"]) as frame:
            frame.load()
            mode = frame.mode
            if depth:
                # The PNG IHDR specifies 16 bits and grayscale. Older versions
                # of Pillow decode this as mode I, newer versions as I;16.
                if frame.format != "PNG" or blob[24:26] != b"\x10\x00":
                    raise ValueError("Expected a grayscale 16-bit depth PNG")
                mode = "uint16"
                minimum, maximum = frame.getextrema()
                low = minimum if low is None else min(low, minimum)
                high = maximum if high is None else max(high, maximum)
                if minimum == maximum == 0:
                    zero_frames += 1
            formats[f"{frame.format} {mode} {frame.width}x{frame.height}"] += 1
    result = {
        "decoded_frames": sum(formats.values()),
        "encoded_bytes": total_bytes,
        "distinct_encoded_payloads": len(digests),
        "formats": dict(sorted(formats.items())),
    }
    if depth:
        result.update(all_zero_frames=zero_frames, min_raw_sample=low, max_raw_sample=high)
    return result


def audit(session: Path) -> dict:
    path = session / "rtabmap.db"
    # immutable=1 prevents SQLite creating sidecars. Do not ignore pending writes.
    for suffix in ("-wal", "-journal"):
        sidecar = path.with_name(path.name + suffix)
        if sidecar.exists() and sidecar.stat().st_size:
            raise ValueError("Provide a closed archive database without pending writes")
    uri = path.resolve().as_uri() + "?mode=ro&immutable=1"
    with closing(sqlite3.connect(uri, uri=True)) as db:
        db.execute("PRAGMA trusted_schema = OFF")
        if db.execute("PRAGMA quick_check").fetchall() != [("ok",)]:
            raise ValueError("SQLite quick_check failed")
        rows, paired, calibration, scans = db.execute(
            "SELECT count(*), count(CASE WHEN length(image)>0 AND length(depth)>0 THEN 1 END), "
            "count(CASE WHEN length(calibration)>0 THEN 1 END), "
            "count(CASE WHEN length(scan)>0 THEN 1 END) FROM Data"
        ).fetchone()
        return {
            "session": session.name if re.fullmatch(
                r"\d{8}_\d{6}_rtabmap_rgbd(?:_gear\d+)?", session.name) else None,
            "sqlite_quick_check": "ok",
            "node_rows": db.execute("SELECT count(*) FROM Node").fetchone()[0],
            "link_rows": db.execute("SELECT count(*) FROM Link").fetchone()[0],
            "data_rows": rows,
            "rows_with_image_and_depth": paired,
            "rows_with_calibration": calibration,
            "rows_with_scan": scans,
            "image": frame_stats(db, "image"),
            "depth": frame_stats(db, "depth"),
            "rgbd_sync_warnings": warning_stats(session / "nodes.log"),
        }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="Archived RGB-D session directory")
    parser.add_argument("--output", type=Path, help="Write a new JSON file instead of stdout")
    args = parser.parse_args()
    try:
        report = json.dumps(audit(args.session), indent=2) + "\n"
        if args.output:
            with args.output.open("x", encoding="utf-8", newline="\n") as stream:
                stream.write(report)
        else:
            print(report, end="")
    except (OSError, sqlite3.Error, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
