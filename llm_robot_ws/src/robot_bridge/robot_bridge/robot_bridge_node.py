#!/usr/bin/env python3

import time
import math
import threading
import signal
import os
import json
from rclpy.signals import SignalHandlerOptions
from collections import OrderedDict
from pathlib import Path

import rclpy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from ai_interfaces.action import GuideToDestination
from ai_interfaces.msg import NavigationState
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
from std_srvs.srv import Trigger
from robot_bridge.waypoints import DESTINATION_IDS, load_waypoints


# ---------------------------------------------------------------------------
# Stable local error-code table.
#
# Keep these values stable once the LLM team starts depending on them.
# The interface only defines uint16; these meanings are our bridge contract.
# ---------------------------------------------------------------------------
ERR_OK = 0
ERR_CANCELED = 1

ERR_INVALID_REQUEST = 10
ERR_UNKNOWN_DESTINATION = 11
ERR_EXPIRED = 12
ERR_DUPLICATE_REQUEST = 13
ERR_BUSY = 14
ERR_NOT_READY = 15

ERR_NAVIGATION_FAILED = 20
ERR_INTERNAL = 99


DEFAULT_DESTINATIONS = list(DESTINATION_IDS)


class RobotBridgeNode(Node):

    def __init__(self, **kwargs):
        super().__init__('robot_bridge_node', **kwargs)

        self.callback_group = ReentrantCallbackGroup()
        self.state_lock = threading.RLock()

        # ------------------------------------------------------------------
        # Parameters
        # ------------------------------------------------------------------
        self.declare_parameter('mock_mode', False)
        self.declare_parameter('enable_nav2', False, ParameterDescriptor(read_only=True))
        self.declare_parameter('navigation_timeout_sec', 180.0, ParameterDescriptor(read_only=True))
        self.enable_nav2 = self.get_parameter('enable_nav2').value
        self.navigation_timeout = self.get_parameter('navigation_timeout_sec').value
        if not math.isfinite(self.navigation_timeout) or self.navigation_timeout <= 0:
            raise ValueError('navigation_timeout_sec must be positive and finite')
        self.nav2_backend = None
        self.last_readiness_reason = None
        self.declare_parameter(
            'valid_destinations',
            DEFAULT_DESTINATIONS,
            ParameterDescriptor(read_only=True),
        )
        self.declare_parameter(
            'waypoints_file',
            str(Path.home() / 'maps' / 'open_house_waypoints.json'),
            ParameterDescriptor(read_only=True),
        )
        self.declare_parameter('mock_start_distance_m', 5.0)
        self.declare_parameter('mock_step_seconds', 1.0)
        self.declare_parameter('max_seen_request_ids', 2000)

        self.mock_mode = bool(
            self.get_parameter('mock_mode').value
        )

        if self.mock_mode and self.enable_nav2:
            raise ValueError('mock_mode and enable_nav2 cannot both be enabled')

        self.valid_destinations = set(
            self.get_parameter('valid_destinations').value
        )
        self.waypoint_config = load_waypoints(
            self.get_parameter('waypoints_file').value
        )
        self.waypoints = self.waypoint_config['waypoints']
        if self.valid_destinations != set(self.waypoints):
            raise ValueError('valid_destinations must match configured A/B/C/D')
        self.declare_parameter(
            'goal_frame', 'map', ParameterDescriptor(read_only=True)
        )
        if self.get_parameter('goal_frame').value != 'map':
            raise ValueError('A/B/C/D coordinates require goal_frame=map')
        # Expose the actual loaded coordinates; never allow a parameter
        # override to silently disagree with the map-bound waypoint file.
        for name, point in self.waypoints.items():
            for group, keys in [('position', ('x', 'y', 'z')),
                                ('orientation', ('x', 'y', 'z', 'w'))]:
                for key in keys:
                    self.declare_parameter(
                        f'waypoints.{name}.{group}.{key}',
                        float(point[group][key]),
                        ParameterDescriptor(read_only=True),
                        ignore_override=True,
                    )

        self.mock_start_distance = float(
            self.get_parameter('mock_start_distance_m').value
        )

        self.mock_step_seconds = float(
            self.get_parameter('mock_step_seconds').value
        )

        self.max_seen_request_ids = max(
            100,
            int(self.get_parameter('max_seen_request_ids').value)
        )

        # ------------------------------------------------------------------
        # Current robot state
        # ------------------------------------------------------------------
        self.current_request_id = ''
        self.current_destination = ''

        if self.mock_mode:
            self.current_phase = 'READY'
            self.ready_for_goal = True
        else:
            # Until real Nav2 integration is installed, do not pretend the
            # robot is ready when mock mode is disabled.
            self.current_phase = 'NOT_READY'
            self.ready_for_goal = False

        self.distance_remaining = -1.0
        self.error_code = ERR_OK
        self.error_msg = ''

        # Request currently controlling robot motion.
        self.active_request_id = ''

        # Bounded duplicate-request cache.
        self.seen_request_ids = OrderedDict()
        self.request_store = None
        self.declare_parameter('request_store_file', str(
            Path.home() / '.tb3_stack' / ('request_ids_domain' + os.environ.get('ROS_DOMAIN_ID', '0') + '.sqlite3')),
            ParameterDescriptor(read_only=True))
        if self.enable_nav2:
            from robot_bridge.request_store import RequestStore
            self.request_store = RequestStore(self.get_parameter('request_store_file').value)

        # ------------------------------------------------------------------
        # NavigationState is "latest state", so TRANSIENT_LOCAL allows a new
        # subscriber to immediately receive the most recent published state.
        # ------------------------------------------------------------------
        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.state_pub = self.create_publisher(
            NavigationState,
            '/robot/navigation_state',
            state_qos
        )

        self.action_server = ActionServer(
            self,
            GuideToDestination,
            '/guide/navigate',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group,
            # Default service depth=10 can discard a burst of requests before
            # callbacks take them, leaving clients waiting for acceptance.
            # Keep bounded headroom for competing goals and cancellation.
            goal_service_qos_profile=QoSProfile(depth=64),
            result_service_qos_profile=QoSProfile(depth=64),
            cancel_service_qos_profile=QoSProfile(depth=64),
        )
        self.outcome_service = self.create_service(
            Trigger, '/robot/navigation_outcome', self.navigation_outcome,
            callback_group=self.callback_group)
        self.recovery_service = self.create_service(
            Trigger, '/robot/recover_navigation', self.recover_navigation,
            callback_group=self.callback_group)

        if self.enable_nav2:
            from robot_bridge.nav2_backend import Nav2Backend
            self.nav2_backend = Nav2Backend(self)
            if self.request_store.unfinished():
                self.nav2_backend.inhibited = 'Unconfirmed request from previous Bridge session; stop Nav2 and inspect before recovery'

        # Heartbeat/state refresh for subscribers and monitoring.
        self.create_timer(
            1.0,
            self.heartbeat,
            callback_group=self.callback_group
        )

        self.publish_current_state()

        mode_text = 'MOCK' if self.mock_mode else ('NAV2/WAITING_FOR_LOCALIZATION' if self.enable_nav2 else 'NAV2/DISABLED')

        self.get_logger().info(
            f'Robot Bridge started: mode={mode_text}'
        )
        self.get_logger().info(
            'Action server: /guide/navigate'
        )
        self.get_logger().info(
            'State topic:   /robot/navigation_state'
        )
        self.get_logger().info(
            'Valid destinations: '
            + ', '.join(sorted(self.valid_destinations))
        )
        for name in sorted(self.waypoints):
            point = self.waypoints[name]
            self.get_logger().info(
                f"{name}: frame=map x={point['position']['x']:.3f} "
                f"y={point['position']['y']:.3f} yaw={point['yaw_rad']:.3f}"
            )

    # ----------------------------------------------------------------------
    # Utilities
    # ----------------------------------------------------------------------

    def heartbeat(self):
        if self.nav2_backend is not None:
            self.nav2_backend.reconcile_terminal()
            reason = self.nav2_backend.reason()
            if reason != self.last_readiness_reason:
                self.get_logger().info('READINESS: ' + (reason or 'READY'))
                self.last_readiness_reason = reason
            with self.state_lock:
                if not self.active_request_id:
                    self.ready_for_goal = not bool(reason)
                    if reason:
                        self.current_phase = 'NOT_READY'
                        self.error_msg = reason
                    else:
                        if self.current_phase != 'ARRIVED':
                            self.current_phase = 'READY'
                        self.error_code = ERR_OK
                        self.error_msg = ''
        self.publish_current_state()

    def recover_navigation(self, request, response):
        self.heartbeat()
        with self.state_lock:
            response.success = bool(self.ready_for_goal and not self.active_request_id)
            response.message = json.dumps({
                'ready_for_goal': response.success,
                'active_request_id': self.active_request_id,
                'phase': self.current_phase,
                'reason': self.error_msg,
                'no_goal_replayed': True})
        return response

    def navigation_outcome(self, request, response):
        with self.state_lock:
            unfinished = self.request_store.unfinished() if self.request_store else []
            response.success = self.request_store is not None
            response.message = json.dumps({
                'active_request_id': self.active_request_id or (unfinished[0] if unfinished else ''),
                'stamp_ns': self.get_clock().now().nanoseconds,
                'outcomes': self.request_store.outcomes() if self.request_store else []})
        return response

    def get_destination_pose(self, destination_id):
        """Resolve a validated ID to a stamped map pose; does not send a goal."""
        point = self.waypoints[destination_id]
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        for key in ('x', 'y', 'z'):
            setattr(pose.pose.position, key, float(point['position'][key]))
        for key in ('x', 'y', 'z', 'w'):
            setattr(pose.pose.orientation, key, float(point['orientation'][key]))
        return pose


    @staticmethod
    def time_to_ns(time_msg):
        return (
            int(time_msg.sec) * 1_000_000_000
            + int(time_msg.nanosec)
        )

    @staticmethod
    def make_result(error_code, error_msg=''):
        result = GuideToDestination.Result()
        result.error_code = int(error_code)
        result.error_msg = str(error_msg)
        return result

    def remember_request_id_locked(self, request_id):
        """
        Caller must hold state_lock.

        Keep a bounded history so a long-running demo cannot grow memory
        forever. Oldest IDs are evicted first.
        """
        self.seen_request_ids[request_id] = True
        self.seen_request_ids.move_to_end(request_id)

        while len(self.seen_request_ids) > self.max_seen_request_ids:
            self.seen_request_ids.popitem(last=False)

    def set_state(
        self,
        *,
        request_id=None,
        destination_id=None,
        phase=None,
        ready_for_goal=None,
        distance_remaining=None,
        error_code=None,
        error_msg=None,
    ):
        with self.state_lock:
            if request_id is not None:
                self.current_request_id = request_id

            if destination_id is not None:
                self.current_destination = destination_id

            if phase is not None:
                self.current_phase = phase

            if ready_for_goal is not None:
                self.ready_for_goal = ready_for_goal

            if distance_remaining is not None:
                self.distance_remaining = float(distance_remaining)

            if error_code is not None:
                self.error_code = int(error_code)

            if error_msg is not None:
                self.error_msg = str(error_msg)

        self.publish_current_state()

    def publish_current_state(self):
        with self.state_lock:
            msg = NavigationState()

            msg.stamp = self.get_clock().now().to_msg()
            msg.request_id = self.current_request_id
            msg.destination_id = self.current_destination
            msg.phase = self.current_phase
            msg.ready_for_goal = self.ready_for_goal
            msg.distance_remaining_m = float(
                self.distance_remaining
            )
            msg.error_code = int(self.error_code)
            msg.error_msg = self.error_msg

        self.state_pub.publish(msg)

    # ----------------------------------------------------------------------
    # Action callbacks
    # ----------------------------------------------------------------------

    def goal_callback(self, goal_request):
        """
        Accept the ROS Action goal into the bridge, then perform semantic
        validation inside execute_callback.

        Reason:
        ROS 2 GoalResponse.REJECT cannot carry our custom error_code/error_msg.
        Accept-then-abort allows the LLM action client to always receive a
        structured GuideToDestination.Result explaining why a request failed.
        """
        self.get_logger().info(
            'Goal received: '
            f'request_id={goal_request.request_id!r}, '
            f'destination={goal_request.destination_id!r}'
        )

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info(
            'Cancel request accepted'
        )
        return CancelResponse.ACCEPT

    def validate_and_reserve(self, request):
        """
        Returns:
            (ok: bool, error_code: int, error_msg: str)

        If ok=True, this method atomically reserves the robot for this request.
        """
        request_id = request.request_id
        destination_id = request.destination_id

        if not request_id or not request_id.strip():
            return (
                False,
                ERR_INVALID_REQUEST,
                'request_id must not be empty'
            )

        if not destination_id or not destination_id.strip():
            return (
                False,
                ERR_INVALID_REQUEST,
                'destination_id must not be empty'
            )

        now_ns = self.get_clock().now().nanoseconds
        valid_until_ns = self.time_to_ns(request.valid_until)

        with self.state_lock:

            if (request_id in self.seen_request_ids
                    or (self.request_store is not None and not self.request_store.reserve(request_id))):
                return (
                    False,
                    ERR_DUPLICATE_REQUEST,
                    f'duplicate request_id: {request_id}'
                )

            # Once a non-empty request_id reaches this bridge, reserve that ID
            # permanently within the bounded cache. A retry must use a new ID.
            self.remember_request_id_locked(request_id)

            if destination_id not in self.valid_destinations:
                return (
                    False,
                    ERR_UNKNOWN_DESTINATION,
                    f'unknown destination: {destination_id}'
                )

            if valid_until_ns <= 0:
                return (
                    False,
                    ERR_INVALID_REQUEST,
                    'valid_until must be a valid non-zero timestamp'
                )

            if now_ns >= valid_until_ns:
                return (
                    False,
                    ERR_EXPIRED,
                    f'request expired before navigation started: {request_id}'
                )

            if self.active_request_id:
                return (
                    False,
                    ERR_BUSY,
                    'robot is busy with another navigation request'
                )

            if self.nav2_backend is not None:
                reason = self.nav2_backend.reason()
                if reason:
                    return False, ERR_NOT_READY, reason

            if self.current_phase == 'NOT_READY':
                return (
                    False,
                    ERR_NOT_READY,
                    'robot is not ready for navigation'
                )

            # Terminal states permit another configured destination after
            # the previous request has released its atomic reservation.
            if (self.current_phase not in {'ARRIVED', 'CANCELED', 'FAILED'}
                    and not self.ready_for_goal):
                return (
                    False,
                    ERR_BUSY,
                    f'robot is not accepting a new goal in phase '
                    f'{self.current_phase}'
                )

            # Atomic reservation prevents two concurrent execute callbacks from
            # starting movement at the same time.
            if self.request_store is not None:
                self.request_store.mark_active(request_id)
            self.active_request_id = request_id
            self.ready_for_goal = False

        return True, ERR_OK, ''

    def destroy_node(self):
        try:
            return super().destroy_node()
        finally:
            if getattr(self, 'request_store', None) is not None:
                self.request_store.close()

    def release_active_request(self, request_id):
        with self.state_lock:
            if self.active_request_id == request_id:
                self.active_request_id = ''

    def execute_callback(self, goal_handle):
        request = goal_handle.request
        request_id = request.request_id
        destination_id = request.destination_id

        reserved = False

        try:
            ok, error_code, error_msg = self.validate_and_reserve(
                request
            )

            if not ok:
                self.get_logger().warning(
                    f'Request rejected after validation: '
                    f'request_id={request_id!r}, '
                    f'code={error_code}, '
                    f'message={error_msg}'
                )

                goal_handle.abort()
                return self.make_result(
                    error_code,
                    error_msg
                )

            reserved = True

            # Reset state/error for a newly started valid goal.
            phase = 'NAVIGATING'
            self.target_pose = self.get_destination_pose(destination_id)

            self.set_state(
                request_id=request_id,
                destination_id=destination_id,
                phase=phase,
                ready_for_goal=False,
                distance_remaining=self.mock_start_distance if self.mock_mode else -1.0,
                error_code=ERR_OK,
                error_msg=''
            )

            if not self.mock_mode:
                if self.nav2_backend is None:
                    goal_handle.abort()
                    self.set_state(phase='NOT_READY', ready_for_goal=False,
                                   distance_remaining=-1.0, error_code=ERR_NOT_READY,
                                   error_msg='Nav2 backend disabled; start navigation mode')
                    return self.make_result(ERR_NOT_READY, 'Nav2 backend disabled')
                outcome, message = self.nav2_backend.execute(
                    goal_handle, self.target_pose, self.navigation_timeout)
                self.get_logger().info(
                    f'NAV2_RESULT request_id={request_id!r} '
                    f'destination={destination_id!r} outcome={outcome!r} '
                    f'message={message!r}'
                )
                if outcome == 'succeeded':
                    goal_handle.succeed()
                    phase, code, distance = 'ARRIVED', ERR_OK, 0.0
                elif outcome == 'canceled':
                    goal_handle.canceled()
                    phase, code, distance = 'CANCELED', ERR_CANCELED, -1.0
                else:
                    goal_handle.abort()
                    phase, code, distance = 'FAILED', ERR_NAVIGATION_FAILED, -1.0
                self.set_state(phase=phase, ready_for_goal=False,
                               distance_remaining=distance, error_code=code,
                               error_msg=message)
                return self.make_result(code, message)

            return self.execute_mock_navigation(
                goal_handle
            )

        except Exception as exc:
            self.get_logger().error(
                f'Unhandled navigation error for '
                f'request_id={request_id!r}: {exc}'
            )

            try:
                goal_handle.abort()
            except Exception:
                pass

            if reserved:
                self.set_state(
                    phase='FAILED',
                    ready_for_goal=False,
                    distance_remaining=-1.0,
                    error_code=ERR_INTERNAL,
                    error_msg='internal robot bridge error'
                )

            return self.make_result(
                ERR_INTERNAL,
                'internal robot bridge error'
            )

        finally:
            if reserved:
                if self.request_store is not None:
                    with self.state_lock:
                        statuses = {'ARRIVED': 4, 'CANCELED': 5, 'FAILED': 6}
                        status = statuses.get(self.current_phase)
                        if status is not None:
                            try:
                                self.request_store.terminal(request_id, status, self.error_code)
                                if not self.nav2_backend.inhibited:
                                    self.request_store.clear_active(request_id)
                            except Exception as exc:
                                self.nav2_backend.inhibited = 'Outcome persistence failed; inspect Bridge before recovery'
                                self.get_logger().error('Outcome persistence failed: ' + type(exc).__name__)
                self.release_active_request(request_id)
                if self.nav2_backend is not None:
                    self.heartbeat()

    # ----------------------------------------------------------------------
    # Mock navigation
    #
    # Replace ONLY this navigation backend when the event map/waypoints and
    # Nav2 are ready. The public LLM Action/State interface does not change.
    # ----------------------------------------------------------------------

    def execute_mock_navigation(self, goal_handle):
        request = goal_handle.request
        request_id = request.request_id
        destination_id = request.destination_id

        feedback = GuideToDestination.Feedback()

        remaining = max(
            0.0,
            float(self.mock_start_distance)
        )

        while True:

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()

                self.set_state(
                    phase='CANCELED',
                    ready_for_goal=True,
                    distance_remaining=-1.0,
                    error_code=ERR_CANCELED,
                    error_msg='Goal canceled'
                )

                self.get_logger().info(
                    f'Goal canceled: request_id={request_id}'
                )

                return self.make_result(
                    ERR_CANCELED,
                    'Goal canceled'
                )

            self.set_state(
                distance_remaining=remaining
            )

            feedback.distance_remaining_m = float(remaining)
            goal_handle.publish_feedback(feedback)

            self.get_logger().info(
                f'{self.current_phase}: '
                f'{destination_id}, '
                f'{remaining:.1f} m remaining'
            )

            if remaining <= 0.0:
                break

            time.sleep(
                max(0.05, self.mock_step_seconds)
            )

            remaining = max(
                0.0,
                remaining - 1.0
            )

        goal_handle.succeed()

        final_phase = 'ARRIVED'

        self.set_state(
            phase=final_phase,
            ready_for_goal=True,
            distance_remaining=0.0,
            error_code=ERR_OK,
            error_msg=''
        )

        self.get_logger().info(
            f'Goal completed: '
            f'request_id={request_id}, '
            f'destination={destination_id}, '
            f'phase={final_phase}'
        )

        return self.make_result(
            ERR_OK,
            ''
        )


def main(args=None):
    # Keep the ROS context alive long enough to cancel an active Nav2 goal.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    def request_shutdown(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    node = RobotBridgeNode()

    executor = MultiThreadedExecutor(
        num_threads=4
    )
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        if node.nav2_backend is not None:
            node.nav2_backend.stopping = True
            deadline = time.monotonic() + 25
            while node.active_request_id and time.monotonic() < deadline:
                try:
                    executor.spin_once(timeout_sec=.1)
                except KeyboardInterrupt:
                    break
        executor.shutdown(timeout_sec=2)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
