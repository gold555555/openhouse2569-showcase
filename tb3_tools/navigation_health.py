#!/usr/bin/env python3
"""Bounded, read-only navigation audit. No goal, velocity or motor requests."""
import argparse
import json
import math
import statistics
import time
import sys


def timing_summary(samples, started, ended):
    if not samples:
        return {'count': 0}
    gaps = [b[0] - a[0] for a, b in zip(samples, samples[1:])]
    ages = [sample[1] for sample in samples]
    return {'count': len(samples), 'source_age_max_sec': round(max(ages), 4),
            'source_age_median_sec': round(statistics.median(ages), 4),
            'arrival_gap_max_sec': round(max(gaps, default=0), 4),
            'first_message_after_sec': round(samples[0][0] - started, 4),
            'last_receive_age_sec': round(ended - samples[-1][0], 4)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=20)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 5 <= args.seconds <= 120:
        parser.error('--seconds must be between 5 and 120')
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from ai_interfaces.msg import NavigationState
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage
    from lifecycle_msgs.srv import GetState

    print('[DOCTOR] Initializing ROS observer on this host...',file=sys.stderr,flush=True)
    rclpy.init()
    node = rclpy.create_node('tb3_navigation_health')
    print(f'[DOCTOR] Observing for {args.seconds:g}s; no goal or motor commands.',file=sys.stderr,flush=True)
    started = time.monotonic()
    records = {key: [] for key in ('scan', 'odom', 'map_tf', 'odom_tf', 'motor', 'bridge')}
    states = []
    motor = {}
    lifecycle = {}
    pending = {}
    missing = []

    def record(key, stamp):
        ns = stamp.sec * 10**9 + stamp.nanosec
        records[key].append((time.monotonic(), (node.get_clock().now().nanoseconds - ns) / 1e9))

    def bridge(msg):
        record('bridge', msg.stamp)
        value = {'phase': msg.phase, 'ready_for_goal': msg.ready_for_goal,
                 'error_code': msg.error_code, 'error_msg': msg.error_msg,
                 'request_id': msg.request_id, 'destination_id': msg.destination_id}
        if not states or states[-1]['state'] != value:
            states.append({'after_sec': round(time.monotonic() - started, 3), 'state': value})

    def tf(msg):
        for transform in msg.transforms:
            edge = (transform.header.frame_id, transform.child_frame_id)
            key = {('map', 'odom'): 'map_tf', ('odom', 'base_footprint'): 'odom_tf'}.get(edge)
            if key:
                record(key, transform.header.stamp)

    def sensor(msg):
        record('motor', msg.header.stamp)
        battery = float(msg.battery)
        motor.update(torque=bool(msg.torque), battery_volts=battery if math.isfinite(battery) else None)

    subs = [
        node.create_subscription(NavigationState, '/robot/navigation_state', bridge,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        node.create_subscription(LaserScan, '/scan', lambda m: record('scan', m.header.stamp), qos_profile_sensor_data),
        node.create_subscription(Odometry, '/odom', lambda m: record('odom', m.header.stamp), qos_profile_sensor_data),
        node.create_subscription(TFMessage, '/tf', tf, QoSProfile(depth=100)),
    ]
    try:
        from turtlebot3_msgs.msg import SensorState
    except ImportError:
        missing.append('turtlebot3_msgs: motor feedback cannot be inspected here; use doctor on Pi')
    else:
        subs.append(node.create_subscription(SensorState, '/sensor_state', sensor, qos_profile_sensor_data))
    clients = {name: node.create_client(GetState, '/' + name + '/get_state')
               for name in ('map_server', 'amcl', 'bt_navigator', 'controller_server', 'collision_monitor')}
    try:
        deadline = started + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            for name, client in clients.items():
                if name not in pending and client.service_is_ready():
                    pending[name] = client.call_async(GetState.Request())
                future = pending.get(name)
                if future is not None and future.done() and name not in lifecycle:
                    try:
                        state = future.result().current_state
                        lifecycle[name] = {'id': state.id, 'label': state.label,
                                           'observed_after_sec': round(time.monotonic() - started, 3)}
                    except Exception as exc:
                        lifecycle[name] = {'error': type(exc).__name__}
        ended = time.monotonic()
        latest = states[-1]['state'] if states else None
        fresh_bridge = bool(records['bridge']) and ended - records['bridge'][-1][0] <= 2
        report = {'read_only': True, 'observed_sec': round(ended - started, 2),
                  'latest_state': latest, 'bridge_receive_fresh': fresh_bridge,
                  'state_changes': states, 'motor': motor,
                  'timing': {key: timing_summary(values, started, ended) for key, values in records.items()},
                  'lifecycle_snapshots': {key: lifecycle.get(key, {'error': 'no response'}) for key in clients},
                  'missing_interfaces': missing,
                  'note': 'A short READY sample is not a full-day reliability or movement test; lifecycle values are point-in-time snapshots.'}
        print(json.dumps(report, indent=2, allow_nan=False))
        return 0 if fresh_bridge and latest['ready_for_goal'] else 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
