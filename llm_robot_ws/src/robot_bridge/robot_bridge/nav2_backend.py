"""Nav2 adapter with readiness checks and confirmed action cancellation."""
import math
import time
import threading
from collections import deque

from action_msgs.msg import GoalStatus
from ai_interfaces.action import GuideToDestination
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from robot_bridge.runtime_map import ExpectedMap


class Nav2Backend:
    def __init__(self, bridge):
        self.node = bridge
        self.expected_map = ExpectedMap(bridge.waypoint_config['map_yaml'])
        self.client = ActionClient(bridge, NavigateToPose, '/navigate_to_pose',
                                   callback_group=bridge.callback_group)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, bridge)
        self.scan_times = deque(maxlen=10)
        self.last_odom = 0.0
        self.odom_stamp = None
        self.localized = False
        self.map_seen = False
        self.inhibited = ''
        self.stopping = False
        self.motor_state = None
        self.motor_received = 0.0
        self.motor_stamp = None
        self.motor_subscription_error = ''
        self.lifecycle_lock = threading.RLock()
        self.lifecycle = {}
        self.pending = {}
        self.pending_since = {}
        self.clients = {name: bridge.create_client(
            GetState, f'/{name}/get_state', callback_group=bridge.callback_group)
            for name in ('amcl', 'bt_navigator', 'controller_server',
                         'planner_server', 'collision_monitor')}
        self.subscriptions = [
            bridge.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data),
            bridge.create_subscription(Odometry, '/odom', self.odom, qos_profile_sensor_data),
            bridge.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose, 10),
            bridge.create_subscription(OccupancyGrid, '/map', self.map,
                                       QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        ]
        # SensorState is supplied by the Pi's TurtleBot3 workspace. Missing
        # feedback must never make a real robot appear ready to move.
        try:
            from turtlebot3_msgs.msg import SensorState
        except ImportError:
            self.motor_subscription_error = 'Motor feedback unavailable: source turtlebot3_ws containing turtlebot3_msgs'
            bridge.get_logger().error(self.motor_subscription_error)
        else:
            self.subscriptions.append(bridge.create_subscription(
                SensorState, '/sensor_state', self.motor, qos_profile_sensor_data))
        self.timer = bridge.create_timer(1.0, self.poll_lifecycle,
                                          callback_group=bridge.callback_group)

    def motor(self, msg):
        self.motor_state = bool(msg.torque)
        self.motor_stamp = msg.header.stamp
        self.motor_received = time.monotonic()

    def scan(self, msg):
        if (msg.header.frame_id and math.isfinite(msg.angle_increment) and msg.angle_increment > 0
                and sum(math.isfinite(x) and x > 0 for x in msg.ranges) >= 30):
            self.scan_times.append((time.monotonic(), msg.header))

    def odom(self, msg):
        p = msg.pose.pose.position
        if all(math.isfinite(x) for x in (p.x, p.y)):
            self.last_odom = time.monotonic()
            self.odom_stamp = msg.header.stamp

    def pose(self, msg):
        c = msg.pose.covariance
        p = msg.pose.pose.position
        self.localized = (msg.header.frame_id == 'map'
                          and all(math.isfinite(x) for x in (p.x, p.y, c[0], c[7], c[35]))
                          # AMCL can produce tiny negative roundoff at zero
                          # variance. Reject meaningful negatives, not -1e-13.
                          and -1e-9 <= c[0] <= .25 and -1e-9 <= c[7] <= .25
                          and -1e-9 <= c[35] <= .5)

    def map(self, msg):
        self.map_seen = self.expected_map.matches(msg)

    def poll_lifecycle(self):
        # Reentrant action callbacks can overlap timer invocations. Serialize
        # request replacement and completions so stale replies cannot revive
        # a node, or leave multiple outstanding requests for the same service.
        with self.lifecycle_lock:
            self._poll_lifecycle()

    def _poll_lifecycle(self):
        now = time.monotonic()
        for name, client in self.clients.items():
            old = self.pending.get(name)
            if old is not None and not old.done():
                if now - self.pending_since[name] < 3.0:
                    continue
                # Detach first: a late callback must not revive an old state.
                self.pending.pop(name, None)
                self.lifecycle.pop(name, None)
                client.remove_pending_request(old)
                old.cancel()
            if not client.service_is_ready():
                self.lifecycle.pop(name, None)
                continue
            future = client.call_async(GetState.Request())
            self.pending[name] = future
            self.pending_since[name] = now
            def finished(f, key=name):
                with self.lifecycle_lock:
                    if self.pending.get(key) is not f:
                        return
                    try:
                        self.lifecycle[key] = (f.result().current_state.id, time.monotonic())
                    except Exception:
                        self.lifecycle.pop(key, None)
            future.add_done_callback(finished)

    def source_fresh(self, stamp, max_age):
        if stamp is None or stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
            return False
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self.node.get_clock().now().nanoseconds - ns) / 1e9
        # Small bounded skew; receive-time limits still apply independently.
        return ns > 0 and -.15 <= age <= max_age

    def reason(self):
        if getattr(self, 'stopping', False):
            return 'Bridge shutting down'
        if self.inhibited:
            return self.inhibited
        now = time.monotonic()
        if self.motor_subscription_error:
            return self.motor_subscription_error
        if (self.motor_state is None or now - self.motor_received > 1.0
                or not self.source_fresh(self.motor_stamp, 1.0)):
            return 'Motor feedback stale or unavailable (/sensor_state)'
        if not self.motor_state:
            return 'Motor power is OFF; enable motors explicitly after checking the robot area'
        if not self.map_seen:
            return 'Waiting for runtime map matching A/B/C/D map (cells, origin, resolution)'
        if self.node.count_publishers('/map') > 1:
            return 'Multiple /map publishers; stop duplicate map sessions before navigation'
        if not self.localized:
            return 'Set 2D Pose Estimate in RViz and align laser scan with map'
        if not self.client.server_is_ready():
            return 'Nav2 /navigate_to_pose unavailable'
        with self.lifecycle_lock:
            lifecycle = dict(self.lifecycle)
        for name in self.clients:
            state, received = lifecycle.get(name, (0, 0))
            if state != 3 or now - received > 4:
                return f'{name} is not confirmed active'
        if now - self.last_odom > 1 or not self.source_fresh(self.odom_stamp, 1.0):
            return 'Odometry stale'
        recent = [h for received, h in list(self.scan_times)
                  if now - received < .8 and self.source_fresh(h.stamp, .8)]
        if not recent:
            return 'LaserScan stale'
        try:
            transform = self.buffer.lookup_transform('map', 'base_footprint', Time())
            stamp = Time.from_msg(transform.header.stamp).nanoseconds
            age = (self.node.get_clock().now().nanoseconds - stamp) / 1e9
            # AMCL postdates map->odom by transform_tolerance (0.5s).
            if not -.75 <= age <= 1.0:
                return 'Localization TF timestamp stale or clock mismatch'
            if not any(self.buffer.can_transform('odom', h.frame_id, Time.from_msg(h.stamp))
                       for h in recent):
                return 'No odom TF at recent scan timestamps'
        except Exception:
            return 'Waiting for map -> odom -> base_footprint TF'
        return ''

    @staticmethod
    def wait(future, seconds):
        until = time.monotonic() + seconds
        while not future.done() and time.monotonic() < until:
            time.sleep(.03)
        if not future.done():
            raise TimeoutError('Nav2 response timed out')
        return future.result()

    def cancel_and_confirm(self, handle, result_future):
        terminal = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_ABORTED)
        # A completed goal needs no cancellation RPC. In particular, Nav2 may
        # finish while a sensor/readiness check is running.
        if result_future.done():
            try:
                if result_future.result().status in terminal:
                    return True
            except Exception:
                pass
        try:
            self.wait(handle.cancel_goal_async(), 5)
        except Exception:
            # The cancellation reply is not the terminal outcome. A lost or
            # late reply must not hide a separately received terminal result.
            pass
        try:
            result = self.wait(result_future, 8)
            if result.status in terminal:
                return True
        except Exception:
            pass
        self.inhibited = 'Nav2 cancellation unconfirmed: stop robot and restart Bridge after inspection'
        return False

    def execute(self, outer, pose, timeout_sec):
        self._request_id = outer.request.request_id
        self._handle = None
        self._result = None
        self._send = None
        try:
            return self._execute(outer, pose, timeout_sec)
        except Exception as exc:
            if self._handle is not None and self._result is not None:
                self.cancel_and_confirm(self._handle, self._result)
            elif self._send is not None:
                def cancel_if_accepted(f):
                    try:
                        handle = f.result()
                        if handle and handle.accepted:
                            handle.cancel_goal_async()
                    except Exception:
                        pass
                self._send.add_done_callback(cancel_if_accepted)
            self.inhibited = 'Nav2 exception; inspect before restarting Bridge: ' + str(exc)
            return ('failed', self.inhibited)

    def _execute(self, outer, pose, timeout_sec):
        bridge = self.node
        request_id = outer.request.request_id
        last_feedback_at = [float('-inf')]
        def feedback(msg):
            if bridge.active_request_id != request_id:
                return
            # Nav2 can emit feedback at its 100 Hz BT tick rate. Forwarding
            # each one also publishes reliable NavigationState across Wi-Fi.
            # Five updates/second suffice for progress; terminal results and
            # sensor/cancel checks remain immediate and independent.
            now = time.monotonic()
            if now - last_feedback_at[0] < .2:
                return
            last_feedback_at[0] = now
            distance = float(msg.feedback.distance_remaining)
            if not math.isfinite(distance) or distance < 0:
                distance = -1.0
            bridge.set_state(distance_remaining=distance)
            response = GuideToDestination.Feedback()
            response.distance_remaining_m = distance
            outer.publish_feedback(response)
        if outer.is_cancel_requested:
            return ('canceled', 'Canceled before dispatch')
        goal = NavigateToPose.Goal(); goal.pose = pose
        send = self.client.send_goal_async(goal, feedback_callback=feedback)
        self._send = send
        try:
            handle = self.wait(send, 8)
        except TimeoutError:
            self.inhibited = 'Nav2 goal acknowledgement timed out; inspect before restarting Bridge'
            def cancel_late(f):
                try:
                    late = f.result()
                    if late and late.accepted:
                        self._handle = late
                        self._result = late.get_result_async()
                        late.cancel_goal_async()
                except Exception:
                    pass
            send.add_done_callback(cancel_late)
            return ('failed', self.inhibited)
        if not handle.accepted:
            return ('failed', 'Nav2 rejected the target')
        self._handle = handle
        result_future = handle.get_result_async()
        self._result = result_future
        deadline = time.monotonic() + timeout_sec
        while not result_future.done():
            reason = self.reason()
            canceled = outer.is_cancel_requested
            if canceled or reason or time.monotonic() > deadline:
                # Recheck after readiness: it may overlap result delivery.
                # A confirmed outcome takes precedence over canceling a goal
                # that has already ended. Readiness still gates the next goal.
                if result_future.done():
                    break
                confirmed = self.cancel_and_confirm(handle, result_future)
                if not confirmed:
                    return ('failed', self.inhibited)
                if canceled:
                    return ('canceled', 'Goal canceled and Nav2 termination confirmed')
                return ('failed', reason or 'Navigation time limit exceeded')
            time.sleep(.05)
        result = result_future.result()
        if (result.status == GoalStatus.STATUS_SUCCEEDED
                and getattr(result.result, 'error_code', 0) == 0):
            return ('succeeded', '')
        if result.status == GoalStatus.STATUS_CANCELED and outer.is_cancel_requested:
            return ('canceled', 'Nav2 canceled')
        return ('failed', getattr(result.result, 'error_msg', '') or f'Nav2 status={result.status}')

    def reconcile_terminal(self):
        """Release only an uncertain goal from this live Bridge session.

        Never resend a goal, clear a previous-session orphan, or reinterpret
        the already returned public Action result as success.
        """
        allowed = ('Nav2 cancellation unconfirmed: stop robot and restart Bridge after inspection',
                   'Nav2 goal acknowledgement timed out; inspect before restarting Bridge')
        node = self.node
        with node.state_lock:
            if self.inhibited not in allowed or node.active_request_id:
                return False
            request_id = getattr(self, '_request_id', None)
            if not request_id or node.request_store is None:
                return False
            confirmed = False
            future = getattr(self, '_result', None)
            try:
                if future is not None and future.done():
                    confirmed = future.result().status in (
                        GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                        GoalStatus.STATUS_ABORTED)
                elif getattr(self, '_send', None) is not None and self._send.done():
                    handle = self._send.result()
                    confirmed = handle is not None and not handle.accepted
            except Exception:
                return False
            if not confirmed:
                return False
            # Public terminal outcome must already be durable before lifting
            # the interlock. Preserve it and the duplicate-ID reservation.
            outcomes = node.request_store.outcomes()
            if not any(o['request_id'] == request_id and o['status'] in (4, 5, 6)
                       for o in outcomes):
                return False
            try:
                node.request_store.clear_active(request_id)
            except Exception as exc:
                node.get_logger().error('Recovery persistence failed: ' + type(exc).__name__)
                return False
            self.inhibited = ''
            node.get_logger().info(
                f'RECOVERED: late Nav2 termination confirmed for {request_id}; '
                'public outcome preserved, readiness will be checked; no goal replayed')
            return True
