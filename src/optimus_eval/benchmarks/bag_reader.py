# Copyright 2026 Optimus Team
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""Shared rosbag2 MCAP/SQLite3 reader and time-alignment helpers for benchmarks."""

from bisect import bisect_left
import math
from pathlib import Path
from typing import Any, Iterator, Optional, Sequence, Tuple
import yaml


def detect_storage_id(bag_path: Path) -> str:
    """Detect rosbag2 storage backend ('mcap' or 'sqlite3') from metadata or files."""
    meta_file = bag_path / 'metadata.yaml'
    if meta_file.is_file():
        meta = yaml.safe_load(meta_file.read_text(encoding='utf-8')) or {}
        info = meta.get('rosbag2_bagfile_information', {})
        storage = info.get('storage_identifier')
        if storage:
            return str(storage)
    if list(bag_path.glob('*.db3')):
        return 'sqlite3'
    return 'mcap'


def read_bag_topics(
    bag_path: str,
    topics: Optional[Sequence[str]] = None,
) -> Iterator[Tuple[str, float, Any]]:
    """Yield (topic, timestamp_s, deserialized_msg) tuples from a rosbag2 directory."""
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message

    path_obj = Path(bag_path)
    storage_id = detect_storage_id(path_obj)
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=str(path_obj), storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr',
    )
    reader.open(storage_options, converter_options)

    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topics:
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))

    msg_classes = {}
    while reader.has_next():
        topic, raw_data, t_ns = reader.read_next()
        msg_type = type_map.get(topic)
        if msg_type is None:
            continue
        cls = msg_classes.get(msg_type)
        if cls is None:
            cls = get_message(msg_type)
            msg_classes[msg_type] = cls
        msg = deserialize_message(raw_data, cls)
        yield topic, float(t_ns) * 1e-9, msg


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw [rad] from a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def find_nearest_by_time(
    timestamps: Sequence[float],
    values: Sequence[Any],
    target_t: float,
    max_dt_s: float = 0.15,
) -> Optional[Any]:
    """Return the sample closest in time to target_t within max_dt_s, or None."""
    if not timestamps:
        return None
    idx = bisect_left(timestamps, target_t)
    candidates = []
    if idx < len(timestamps):
        candidates.append((abs(timestamps[idx] - target_t), values[idx]))
    if idx > 0:
        candidates.append((abs(timestamps[idx - 1] - target_t), values[idx - 1]))
    best_dt, best_val = min(candidates, key=lambda pair: pair[0])
    return best_val if best_dt <= max_dt_s else None
