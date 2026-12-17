#!/usr/bin/env python3
"""Ask the live Bridge to reconcile a late result; never send a goal or velocity."""
import json
import time


def main():
    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import Trigger
    rclpy.init()
    node = Node('tb3_recovery_check')
    client = node.create_client(Trigger, '/robot/recover_navigation')
    try:
        deadline = time.monotonic() + 15
        while not client.service_is_ready() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not client.service_is_ready():
            print(json.dumps({'ready': False, 'reason': 'Bridge recovery service unavailable; inspect doctor. For a crashed stack use recover --restart --rviz --vr.', 'no_goal_replayed': True}))
            return 2
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if not future.done() or future.result() is None:
            print('Recovery response timed out; readiness is unconfirmed. No automatic retry.')
            return 2
        reply = future.result()
        print(reply.message)
        return 0 if reply.success else 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
