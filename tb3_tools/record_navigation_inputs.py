#!/usr/bin/env python3
"""Read-only ROS input recorder. No publishers, goals, services or parameter writes."""
import argparse
import collections
import json
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=180)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be finite and positive')
    rclpy.init()
    node = rclpy.create_node('tb3_read_only_input_recorder')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    counts = collections.Counter()
    latest = {}
    previous = {}
    gaps = collections.defaultdict(float)
    ages = {}
    pending = collections.deque()

    def received(kind, msg):
        now = time.monotonic()
        counts[kind] += 1
        if kind in previous:
            gaps[kind] = max(gaps[kind], now - previous[kind])
        previous[kind] = latest[kind] = now
        ages[kind] = (node.get_clock().now().nanoseconds -
                      Time.from_msg(msg.header.stamp).nanoseconds) / 1e9
        if kind == 'scan':
            usable = sum(math.isfinite(x) and x > 0 for x in msg.ranges)
            counts['scan_finite_positive_latest'] = usable
            if not msg.header.frame_id or not msg.angle_increment > 0 or usable < 30:
                counts['scan_rejected_by_bridge'] += 1
            pending.append((now, msg.header))

    subscriptions = [
        node.create_subscription(LaserScan, '/scan', lambda m: received('scan', m), qos_profile_sensor_data),
        node.create_subscription(Odometry, '/odom', lambda m: received('odom', m), qos_profile_sensor_data),
    ]
    start = last_report = time.monotonic()
    try:
        while time.monotonic() - start < args.seconds:
            rclpy.spin_once(node, timeout_sec=.02)
            now = time.monotonic()
            for item in list(pending):
                arrived, header = item
                if buffer.can_transform('odom', header.frame_id, Time.from_msg(header.stamp)):
                    counts['scan_tf_available_within_1s'] += 1
                    pending.remove(item)
                elif now - arrived > 1:
                    counts['scan_tf_missing_after_1s'] += 1
                    pending.remove(item)
            if now - last_report >= 1:
                report = dict(ros_time_ns=node.get_clock().now().nanoseconds,
                              elapsed_s=round(now-start, 3), totals=dict(counts),
                              silence_s={k: round(now-latest[k], 3) if k in latest else None
                                         for k in ('scan', 'odom')},
                              max_receive_gap_s={k: round(v, 3) for k, v in gaps.items()},
                              last_header_age_at_receipt_s=ages.copy())
                print(json.dumps(report), flush=True)
                last_report = now
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
