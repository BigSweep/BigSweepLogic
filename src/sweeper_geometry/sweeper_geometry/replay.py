"""Read-only bag audit: direct CDR feed, no ROS context, publishers or playback."""
import argparse
from collections import Counter
import json
from pathlib import Path
import resource
import sqlite3
import time

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from .controller import HallwayController
from .geometry import scan_points
from .safety import Freshness


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('database', type=Path, help='SQLite rosbag2 .db3 file')
    parser.add_argument('--assume-axle-aligned', action='store_true', required=True,
                        help='explicitly use known planar axle-aligned laser geometry; no TF resolution')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.database.resolve() == args.output.resolve():
        parser.error('output must not overwrite the input bag')
    # Exclusive result creation preserves previous evidence and bag sidecars.
    if args.output.exists():
        parser.error('output exists; choose a new result path')
    db = sqlite3.connect(args.database.resolve().as_uri() + '?mode=ro', uri=True)
    topics = {row[0]: (row[1], get_message(row[2])) for row in db.execute(
        "select id,name,type from topics where name in ('/scan','/odom')")}
    if {name for name, cls in topics.values()} != {'/scan', '/odom'}:
        parser.error('both /scan and /odom are required')
    states = Counter()
    controller = HallwayController()
    scan_guard, odom_guard = Freshness(), Freshness()
    yaw = 0.
    durations = []
    cpu_start, wall_start = time.process_time(), time.perf_counter()
    start = None
    scan_count = 0
    recording_end = None
    for tid, stamp, data in db.execute(
            'select topic_id,timestamp,data from messages where topic_id in (?,?) order by timestamp,id',
            tuple(topics)):
        now = stamp * 1e-9
        recording_end = now
        if start is None:
            start = now
        mono = now - start
        name, cls = topics[tid]
        msg = deserialize_message(data, cls)
        acquisition = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if name == '/odom':
            if odom_guard.accept(acquisition, now, mono):
                from .ros_nodes import planar_pose
                try:
                    _, _, yaw = planar_pose(msg.pose.pose.orientation)
                except ValueError:
                    odom_guard.valid = False
            continue
        scan_count += 1
        began = time.perf_counter()
        try:
            if msg.header.frame_id != 'laser_frame':
                raise ValueError('unsupported scan frame for axle-aligned assumption')
            if not scan_guard.accept(acquisition, now, mono) or not odom_guard.current(now, mono):
                raise ValueError('sensor timestamp invalid/stale')
            points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                 msg.range_min, msg.range_max)
            decision = controller.decide(points, yaw, mono)
            states[decision.state] += 1
        except ValueError:
            controller.reset()
            states['SENSOR_HOLD'] += 1
        durations.append((time.perf_counter() - began) * 1000)
    db.close()
    result = {
        'input': str(args.database.resolve()), 'scan_count': scan_count,
        'states': dict(states),
        'processing_ms': ({key: float(np.percentile(durations, percentile))
                           for key, percentile in [('p50', 50), ('p95', 95), ('p99', 99), ('max', 100)]}
                          if durations else None),
        'recording_seconds': recording_end - start if start is not None else 0.0,
        'cpu_seconds': time.process_time() - cpu_start,
        'wall_seconds': time.perf_counter() - wall_start,
        'peak_harness_rss_mib': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
        'limits': 'Offline scan-triggered feed; axle alignment assumed; no TF resolution, timer simulation, '
                  'command transport, safety-node integration, hardware actuation or ground truth. '
                  'Turns disabled. Hold output is not evidence of successful navigation.',
    }
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
