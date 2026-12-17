#!/usr/bin/env python3
"""Explicit attended motor command. A lost reply is an unknown outcome, not OFF."""
import argparse
import math
import sys
import time


def response_result(future):
    if not future.done() or future.cancelled():
        raise TimeoutError('Motor reply timed out: the command may already have taken effect. '
                           'Do not repeat blindly; check torque with turtlebot.sh doctor.')
    response = future.result()
    if response is None:
        raise RuntimeError('Motor reply contained no result; motor state is unconfirmed. Check doctor.')
    if not response.success:
        raise RuntimeError('Motor service rejected command: ' + response.message)
    return response


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('power', choices=('on', 'off'))
    parser.add_argument('--timeout', type=float, default=8.0)
    args = parser.parse_args(argv)
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be positive and finite')
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from std_srvs.srv import SetBool

    rclpy.init()
    node = rclpy.create_node('attended_mapping_motor')
    publisher = node.create_publisher(TwistStamped, '/cmd_vel', 10)
    client = node.create_client(SetBool, '/motor_power')
    try:
        if not client.wait_for_service(timeout_sec=args.timeout):
            raise RuntimeError('Motor service unavailable; check Bringup and DDS. No motor request sent.')
        # Warm both RPC endpoints while sending only the existing zero-velocity preamble.
        until = time.monotonic() + 2.0
        while time.monotonic() < until:
            message = TwistStamped()
            message.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(message)
            rclpy.spin_once(node, timeout_sec=.1)
        request = SetBool.Request()
        request.data = args.power == 'on'
        future = client.call_async(request)  # Exactly one request; never retry on lost reply.
        rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
        response = response_result(future)
        print('motor', args.power, response)
        print('Service acknowledged. Check torque/readiness: bash ~/turtlebot.sh doctor --seconds 10')
        return 0
    except (TimeoutError, RuntimeError) as exc:
        print('[UNCONFIRMED]' if isinstance(exc, TimeoutError) else '[ERROR]', exc, file=sys.stderr)
        return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
