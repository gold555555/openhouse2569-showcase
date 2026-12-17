#!/usr/bin/env python3
"""TurtleBot3 VR Bridge, arena edition (ROS 2 Jazzy / websockets 10.x).

Preserves the existing WebSocket messages and adds an arena scene:
- arena_targets: fixed DISPLAY targets A/B/C/D from config (NOT Nav2 goals)
- arena_robot_pose: robot pose in configured TF world frame
- lidar_world_points: LiDAR points in world frame (requires TF)
- arena_obstacles: recent occupied 2-D grid cells in a 3x3m arena
- occupancy_map, navigation_costmap: optional source grids when published

The obstacle grid represents scanned cells, NOT identified 3-D boxes.
The program NEVER sends robot motion commands.
"""
import asyncio
import json
import math
import os
import threading
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from sensor_msgs.msg import LaserScan, BatteryState
from nav_msgs.msg import Odometry, OccupancyGrid
from ai_interfaces.msg import NavigationState
# These interfaces may be absent in older ai_interfaces builds; do not break
# the existing VR stack if optional producers are unavailable.
try:
    from ai_interfaces.msg import UserRequest, SceneObservation, Subtitle
except ImportError:
    UserRequest = SceneObservation = Subtitle = None
import websockets


CONFIG_PATH = os.environ.get(
    'ARENA_CONFIG',
    os.path.join(os.path.dirname(os.path.realpath(__file__)), 'arena_config.json')
)


def load_config():
    if not os.path.isfile(CONFIG_PATH):
        raise FileNotFoundError(
            f'Arena config missing: {CONFIG_PATH}. '
            'Set ARENA_CONFIG to the downloaded arena_config.json path.'
        )
    with open(CONFIG_PATH, encoding='utf-8') as f:
        cfg = json.load(f)
    for key in ('world_frame', 'origin', 'size_m', 'resolution_m', 'targets'):
        if key not in cfg:
            raise ValueError(f'Missing arena config field: {key}')
    if len(cfg['origin']) != 2 or len(cfg['size_m']) != 2:
        raise ValueError('origin and size_m must each have two numbers')
    if min(cfg['size_m']) <= 0 or not 0 < cfg['resolution_m'] <= 0.20:
        raise ValueError('Invalid arena size or grid resolution')
    physical = cfg.get('physical_size_m')
    if physical is not None and (len(physical) != 2 or
            not all(isinstance(v, (int, float)) and math.isfinite(v) and v > 0
                    for v in physical)):
        raise ValueError('physical_size_m must contain two positive finite lengths')
    return cfg


def yaw_from_q(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y),
                      1 - 2 * (q.y*q.y + q.z*q.z))


class RecentOccupancy:
    """Observational grid: positive scan endpoints + ray-cleared cells.

    No class labels or durable object IDs. A cell expires if not seen for
    `ttl_s`; unknown/unobserved does not imply free space.
    """
    def __init__(self, origin, size, resolution, ttl_s=4.0, wall_margin=0.12):
        self.ox, self.oy = map(float, origin)
        self.sx, self.sy = map(float, size)
        self.res = float(resolution)
        self.nx = math.ceil(self.sx / self.res)
        self.ny = math.ceil(self.sy / self.res)
        self.ttl_s = float(ttl_s)
        self.wall_margin = float(wall_margin)
        self.hits = {}  # (cell_x,cell_y) -> last hit monotonic time

    def index(self, x, y):
        i = math.floor((x-self.ox) / self.res)
        j = math.floor((y-self.oy) / self.res)
        if 0 <= i < self.nx and 0 <= j < self.ny:
            return (i, j)
        return None

    def is_interior(self, x, y):
        m = self.wall_margin
        return (self.ox+m <= x < self.ox+self.sx-m and
                self.oy+m <= y < self.oy+self.sy-m)

    def update(self, origin_xy, beams):
        """Beams are (world_end_x, world_end_y, is_valid_hit).
        Ray clearing applies only to traversed cells, not unseen space.
        """
        now = time.monotonic()
        sx, sy = origin_xy
        for ex, ey, is_hit in beams:
            dist = math.hypot(ex-sx, ey-sy)
            if dist <= 0:
                continue
            # Discretized ray; leave final hit cell un-cleared.
            steps = max(1, math.ceil(dist / (self.res * 0.5)))
            for step in range(steps):
                frac = step/steps
                cell = self.index(sx+(ex-sx)*frac, sy+(ey-sy)*frac)
                if cell is not None:
                    self.hits.pop(cell, None)
            if is_hit and self.is_interior(ex, ey):
                cell = self.index(ex, ey)
                if cell is not None:
                    self.hits[cell] = now
        # A stale location is unknown, not a claim of cleared free space.
        self.hits = {
            key: ts for key, ts in self.hits.items()
            if now-ts <= self.ttl_s
        }
        return sorted([list(cell) for cell in self.hits])

    def as_dict(self, occupied):
        return {
            'frame_id': None,  # assigned by calling node
            'origin': [self.ox, self.oy],
            'size_m': [self.sx, self.sy],
            'resolution_m': self.res,
            'width': self.nx,
            'height': self.ny,
            'occupied_cells': occupied,
            'kind': 'recent_lidar_hits',
            'ttl_s': self.ttl_s,
        }


class VRBridgeNode(Node):
    def __init__(self):
        super().__init__('vr_bridge_node')
        self.config = load_config()
        self.world_frame = self.config['world_frame']
        self.grid = RecentOccupancy(
            self.config['origin'], self.config['size_m'],
            self.config['resolution_m'],
            ttl_s=self.config.get('obstacle_ttl_s', 4.0),
            wall_margin=self.config.get('wall_margin_m', 0.12)
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.last_missing_tf_log = 0.0
        self.last_grid_sent = {}

        self.ws_clients = set()
        self.seq = 0
        self.cache_lock = threading.Lock()
        self.latest_messages = {}
        self.latest_received_at = {}

        # "Mind" means OBSERVABLE robot status + explicit rule-based summaries,
        # never inaccessible LLM reasoning and never pretend Nav2 is planning.
        self.bridge_mode = os.environ.get('ROBOT_VR_MODE', 'unknown')
        self.last_scan_at = None
        self.last_odom_at = None
        self.last_tf_at = None
        self.last_battery_at = None
        self.last_map_at = None
        self.last_costmap_at = None
        self.last_nav_at = None
        self.last_user_request_at = None
        self.last_scene_at = None
        self.last_subtitle_at = None
        self.scan_observation = {'rays': 0, 'valid_hits': 0,
                                 'min_range_m': None}
        self.world_observation = {'occupied_cell_count': 0,
                                  'center_x_m': None, 'center_y_m': None}
        self.global_pose = None
        self.navigation_observation = None
        self.latest_command = None
        self.latest_scene_text = None
        self.latest_subtitle_text = None
        self.last_obstacle_center = None
        self.last_obstacle_moved_at = 0.0
        self.event_seq = 0
        self.recent_activities = deque(maxlen=25)
        self._condition_edges = {}
        self._last_nav_signature = None

        self.ws_loop = asyncio.new_event_loop()
        self.ws_thread = threading.Thread(target=self._run_websocket_server, daemon=True)
        self.ws_thread.start()

        self.create_subscription(LaserScan, '/scan', self.scan_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(BatteryState, '/battery_state', self.battery_callback, 10)
        nav_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.create_subscription(NavigationState, '/robot/navigation_state',
                                 self.navigation_state_callback, nav_qos)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap',
                                 self.costmap_callback, 10)
        # Optional observability from existing ai_interfaces producers.
        if UserRequest is not None:
            self.create_subscription(UserRequest, '/guide/user_request',
                                     self.user_request_callback, 10)
        if SceneObservation is not None:
            self.create_subscription(SceneObservation, '/vlm/scene',
                                     self.scene_callback, 10)
        if Subtitle is not None:
            self.create_subscription(Subtitle, '/vr/subtitle',
                                     self.subtitle_callback, 10)
        self.create_timer(1.0, self.publish_mind_state)

        self.emit('arena_targets', {
            'frame_id': self.world_frame,
            'origin': self.config['origin'],
            'size_m': self.config['size_m'],
            'bounds_kind': self.config.get('bounds_kind', 'map_grid'),
            'physical_size_m': self.config.get('physical_size_m'),
            'demo_only': bool(self.config.get('demo_only', True)),
            'targets': self.config['targets']
        })
        self.get_logger().info('VR Bridge ARENA started: ws://0.0.0.0:8765')
        self.get_logger().info(f'Arena frame={self.world_frame}, size={self.config["size_m"]}')
        self.get_logger().info(
            f'Physical arena={self.config.get("physical_size_m")} m; '
            'origin/size_m describe map-grid bounds, not wall dimensions')
        if self.config.get('demo_only', True):
            self.get_logger().warning('A/B/C/D coordinates are VISUAL DEMO ONLY; not Nav2 goals')

    def _run_websocket_server(self):
        asyncio.set_event_loop(self.ws_loop)
        self.ws_server = self.ws_loop.run_until_complete(
            websockets.serve(self._client_handler, '0.0.0.0', 8765)
        )
        try:
            self.ws_loop.run_forever()
        finally:
            pending = asyncio.all_tasks(self.ws_loop)
            for task in pending:
                task.cancel()
            if pending:
                self.ws_loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
            self.ws_loop.run_until_complete(self.ws_loop.shutdown_asyncgens())
            self.ws_loop.close()

    async def _shutdown_websocket(self):
        server = getattr(self, 'ws_server', None)
        if server is None:
            return
        server.close()
        for client in list(self.ws_clients):
            try:
                await client.close(code=1001, reason='VR Bridge shutting down')
            except Exception:
                pass
        await server.wait_closed()

    def stop_websocket(self):
        if not self.ws_loop.is_running():
            return
        try:
            f = asyncio.run_coroutine_threadsafe(self._shutdown_websocket(), self.ws_loop)
            f.result(timeout=10)
        except Exception as exc:
            self.get_logger().warning(f'WebSocket shutdown warning: {exc}')
        finally:
            if self.ws_loop.is_running():
                self.ws_loop.call_soon_threadsafe(self.ws_loop.stop)
        self.ws_thread.join(timeout=5)

    def _next_seq(self):
        self.seq += 1
        return self.seq

    @staticmethod
    def _stamp_ms(stamp):
        return stamp.sec*1000 + stamp.nanosec//1_000_000

    def emit(self, message_type, data, stamp=None):
        message = {
            'v': 1, 'type': message_type, 'seq': self._next_seq(),
            'ts_ms': self._stamp_ms(stamp) if stamp is not None else
                     int(self.get_clock().now().nanoseconds / 1_000_000),
            'data': data
        }
        with self.cache_lock:
            self.latest_messages[message_type] = message
            self.latest_received_at[message_type] = time.monotonic()
        if self.ws_loop.is_running() and self.ws_clients:
            text = json.dumps(message, separators=(',', ':'), allow_nan=False)
            asyncio.run_coroutine_threadsafe(self._broadcast(text), self.ws_loop)

    async def _broadcast(self, text):
        for client in list(self.ws_clients):
            try:
                await client.send(text)
            except Exception:
                self.ws_clients.discard(client)

    async def _send_initial_snapshot(self, websocket):
        ttl = {
            'arena_targets': None,
            'robot_pose': 2., 'arena_robot_pose': 2.,
            'lidar_points': 2., 'lidar_world_points': 2.,
            'arena_obstacles': 3.,
            'robot_telemetry': 30., 'navigation_status': 30.,
            'occupancy_map': None, 'navigation_costmap': 5.,
            'robot_mind_state': 3., 'robot_activity': 30.
        }
        now = time.monotonic()
        with self.cache_lock:
            messages = [self.latest_messages[k].copy() for k, age in ttl.items()
                        if k in self.latest_messages
                        and (age is None or now-self.latest_received_at[k] <= age)]
        for message in messages:
            await websocket.send(json.dumps(message, separators=(',', ':'), allow_nan=False))

    async def _client_handler(self, websocket, path):
        self.ws_clients.add(websocket)
        self.get_logger().info(f'VR client connected: {len(self.ws_clients)}')
        try:
            await self._send_initial_snapshot(websocket)
            await websocket.wait_closed()
        finally:
            self.ws_clients.discard(websocket)
            print(f'[VR Bridge] Client disconnected. clients={len(self.ws_clients)}', flush=True)

    def lookup(self, target_frame, source_frame, stamp=None):
        if source_frame == target_frame:
            return 0.0, 0.0, 0.0
        try:
            use_time = Time.from_msg(stamp) if stamp and (stamp.sec or stamp.nanosec) else Time()
            result = self.tf_buffer.lookup_transform(target_frame, source_frame, use_time)
            tr = result.transform.translation
            return float(tr.x), float(tr.y), yaw_from_q(result.transform.rotation)
        except TransformException as exc:
            now = time.monotonic()
            if now-self.last_missing_tf_log > 15:
                self.last_missing_tf_log = now
                self.get_logger().warning(
                    f'Waiting for TF {target_frame} <- {source_frame}: {exc}'
                )
            return None

    def odom_callback(self, msg):
        self.last_odom_at = time.monotonic()
        p = msg.pose.pose.position
        yaw = yaw_from_q(msg.pose.pose.orientation)
        self.emit('robot_pose', {'x': p.x, 'y': p.y, 'yaw': yaw}, msg.header.stamp)
        # Robot's global pose is derived ONLY from TF (no mixing map and odom).
        base_frame = msg.child_frame_id or 'base_footprint'
        pose = self.lookup(self.world_frame, base_frame, msg.header.stamp)
        if pose is not None:
            self.last_tf_at = time.monotonic()
            self.global_pose = {'frame_id': self.world_frame,
                                'x': round(pose[0], 3),
                                'y': round(pose[1], 3),
                                'yaw': round(pose[2], 3)}
            self.emit('arena_robot_pose', {
                'frame_id': self.world_frame,
                'x': pose[0], 'y': pose[1], 'yaw': pose[2]
            }, msg.header.stamp)

    def scan_callback(self, msg):
        self.last_scan_at = time.monotonic()
        valid_ranges = [float(r) for r in msg.ranges
                        if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        self.scan_observation = {
            'rays': len(msg.ranges),
            'valid_hits': len(valid_ranges),
            'min_range_m': round(min(valid_ranges), 3) if valid_ranges else None,
        }
        local_points = []
        beam_entries = []
        angle = msg.angle_min
        for r in msg.ranges:
            valid_hit = math.isfinite(r) and msg.range_min <= r <= msg.range_max
            if valid_hit:
                local_points.append([r*math.cos(angle), r*math.sin(angle)])
            # Ray through empty space is valid for +/-inf or finite range > max.
            if valid_hit or (r == float('inf') or (math.isfinite(r) and r > msg.range_max)):
                ray_len = float(r) if valid_hit else float(msg.range_max)
                beam_entries.append((ray_len*math.cos(angle),
                                     ray_len*math.sin(angle), valid_hit))
            angle += msg.angle_increment
        self.emit('lidar_points', {
            'frame_id': msg.header.frame_id, 'points': local_points
        }, msg.header.stamp)
        if not msg.header.frame_id:
            return
        pose = self.lookup(self.world_frame, msg.header.frame_id, msg.header.stamp)
        if pose is None:
            return
        ox, oy, yaw = pose
        co, si = math.cos(yaw), math.sin(yaw)
        beams = [(ox+co*x-si*y, oy+si*x+co*y, hit)
                 for x, y, hit in beam_entries]
        world_points = [[x, y] for x, y, hit in beams if hit]
        self.emit('lidar_world_points', {
            'frame_id': self.world_frame, 'points': world_points
        }, msg.header.stamp)
        occupied = self.grid.update((ox, oy), beams)
        scene = self.grid.as_dict(occupied)
        scene['frame_id'] = self.world_frame
        self.emit('arena_obstacles', scene, msg.header.stamp)
        self._observe_obstacle_change(occupied)

    def battery_callback(self, msg):
        self.last_battery_at = time.monotonic()
        # Real batteries may report NaN when percentage is unavailable.
        def finite_or_null(value):
            return float(value) if math.isfinite(value) else None
        self.emit('robot_telemetry', {
            'battery_voltage': finite_or_null(msg.voltage),
            'battery_percentage': finite_or_null(msg.percentage),
            'battery_present': bool(msg.present)
        }, msg.header.stamp)

    def navigation_state_callback(self, msg):
        self.last_nav_at = time.monotonic()
        phase = str(msg.phase)
        distance = float(msg.distance_remaining_m)
        self.navigation_observation = {
            'phase': phase,
            'ready_for_goal': bool(msg.ready_for_goal),
            'request_id': str(msg.request_id),
            'destination_id': str(msg.destination_id),
            'distance_remaining_m': round(distance, 3) if math.isfinite(distance) and distance >= 0 else None,
            'error_code': int(msg.error_code),
            'error_msg': str(msg.error_msg),
        }
        signature = (phase, str(msg.request_id), str(msg.destination_id), int(msg.error_code))
        if signature != self._last_nav_signature:
            self._last_nav_signature = signature
            self._activity('NAVIGATION_STATE', 'navigation',
                           f'สถานะนำทาง: {phase}',
                           f'ปลายทาง: {msg.destination_id or "ยังไม่มี"}; '
                           f'ready_for_goal={bool(msg.ready_for_goal)}; '
                           f'error_code={int(msg.error_code)}',
                           basis='ros_topic:/robot/navigation_state')
        self.emit('navigation_status', {
            'request_id': msg.request_id,
            'destination_id': msg.destination_id,
            'phase': msg.phase,
            'ready_for_goal': msg.ready_for_goal,
            'distance_remaining_m': float(msg.distance_remaining_m),
            'error_code': int(msg.error_code),
            'error_msg': msg.error_msg
        }, msg.stamp)

    def _grid_callback(self, msg, key):
        # Keep graph serializations under control. Grid samples are 0.5Hz max.
        now = time.monotonic()
        if now - self.last_grid_sent.get(key, -1e20) < 2.0:
            return
        self.last_grid_sent[key] = now
        if len(msg.data) > 100000:
            self.get_logger().warning(f'{key} too large to stream ({len(msg.data)} cells)')
            return
        q = msg.info.origin.orientation
        self.emit(key, {
            'frame_id': msg.header.frame_id,
            'resolution_m': msg.info.resolution,
            'width': msg.info.width, 'height': msg.info.height,
            'origin': [msg.info.origin.position.x, msg.info.origin.position.y],
            'origin_yaw': yaw_from_q(q),
            'cells': list(msg.data),
            'encoding': 'ros_occupancy_grid',
        }, msg.header.stamp)

    def map_callback(self, msg):
        self.last_map_at = time.monotonic()
        self._grid_callback(msg, 'occupancy_map')

    def costmap_callback(self, msg):
        self.last_costmap_at = time.monotonic()
        self._grid_callback(msg, 'navigation_costmap')


    # ------------------------------------------------------------------
    # Observability, not inaccessible AI reasoning or fabricated planning.
    # ------------------------------------------------------------------
    @staticmethod
    def _age(last, now):
        return None if last is None else round(max(0.0, now - last), 2)

    @staticmethod
    def _fresh(last, now, max_age):
        return last is not None and now - last <= max_age

    def _activity(self, code, category, title_th, detail_th, basis='derived_rule', severity='info'):
        self.event_seq += 1
        data = {
            'event_id': self.event_seq,
            'observed_at_ms': int(time.time() * 1000),
            'code': code,
            'category': category,
            'severity': severity,
            'title_th': title_th,
            'detail_th': detail_th,
            'basis': basis,
            'mode': self.bridge_mode,
            'simulated': self.bridge_mode == 'demo',
        }
        self.recent_activities.append(data.copy())
        self.emit('robot_activity', data)

    def _edge(self, key, condition, on_code, off_code, on_title, off_title, on_detail='', off_detail=''):
        previous = self._condition_edges.get(key)
        if previous is not None and previous == condition:
            return
        self._condition_edges[key] = condition
        self._activity(on_code if condition else off_code, 'health',
                       on_title if condition else off_title,
                       on_detail if condition else off_detail,
                       severity='info' if condition else 'warning')

    def _observe_obstacle_change(self, occupied):
        self.world_observation['occupied_cell_count'] = len(occupied)
        if not occupied:
            self.world_observation['center_x_m'] = None
            self.world_observation['center_y_m'] = None
            self.last_obstacle_center = None
            return
        # Only recent hit cells; 2-D reflections are not object identity.
        # Median is less affected by sporadic scan outliers than mean.
        sx = sorted(c[0] for c in occupied)
        sy = sorted(c[1] for c in occupied)
        i = sx[len(sx)//2]
        j = sy[len(sy)//2]
        x = self.grid.ox + (i + 0.5) * self.grid.res
        y = self.grid.oy + (j + 0.5) * self.grid.res
        self.world_observation['center_x_m'] = round(x, 2)
        self.world_observation['center_y_m'] = round(y, 2)
        now = time.monotonic()
        prev = self.last_obstacle_center
        if prev is not None and math.hypot(x-prev[0], y-prev[1]) >= 0.50 \
                and now-self.last_obstacle_moved_at >= 2.0:
            self.last_obstacle_moved_at = now
            self._activity('LIDAR_HITS_SHIFTED', 'perception',
                           'ตำแหน่งจุดสะท้อน LiDAR เปลี่ยน',
                           f'ค่ากลางของเซลล์ที่ตรวจพบเปลี่ยนจาก '
                           f'({prev[0]:.2f},{prev[1]:.2f}) ไป '
                           f'({x:.2f},{y:.2f}) เมตร; '
                           'ยังไม่ยืนยันว่าเป็นวัตถุชิ้นเดียวกัน',
                           basis='derived_from:/scan')
        self.last_obstacle_center = (x, y)

    def user_request_callback(self, msg):
        self.last_user_request_at = time.monotonic()
        self.latest_command = {
            'request_id': str(msg.request_id),
            'session_id': str(msg.session_id),
            'text': str(msg.text),
        }
        self._activity('USER_REQUEST_SEEN', 'command',
                       'ได้รับข้อความคำขอจาก ROS',
                       f'request_id={msg.request_id}; คำขอ={msg.text}',
                       basis='ros_topic:/guide/user_request')
        # Seeing a request does NOT mean the Robot Bridge accepted a goal.

    def scene_callback(self, msg):
        self.last_scene_at = time.monotonic()
        self.latest_scene_text = str(msg.description)
        self._activity('VLM_SCENE_SEEN', 'perception',
                       'ได้รับคำบรรยายภาพจาก VLM',
                       str(msg.description), basis='ros_topic:/vlm/scene')

    def subtitle_callback(self, msg):
        self.last_subtitle_at = time.monotonic()
        self.latest_subtitle_text = str(msg.text)
        self._activity('SUBTITLE_SEEN', 'communication',
                       'มีข้อความคำบรรยายสำหรับ VR',
                       str(msg.text) if msg.text else 'ล้างคำบรรยาย',
                       basis='ros_topic:/vr/subtitle')

    def publish_mind_state(self):
        now = time.monotonic()
        scan_ok = self._fresh(self.last_scan_at, now, 2.5)
        odom_ok = self._fresh(self.last_odom_at, now, 2.5)
        tf_ok = self._fresh(self.last_tf_at, now, 2.5)
        nav_known = self._fresh(self.last_nav_at, now, 30.0)
        battery_ok = self._fresh(self.last_battery_at, now, 30.0)
        self._edge('scan', scan_ok, 'SCAN_ONLINE', 'SCAN_UNAVAILABLE',
                   'LiDAR ส่งข้อมูลแล้ว', 'ยังไม่มีข้อมูล LiDAR ที่ใหม่พอ',
                   'ได้รับ /scan ต่อเนื่อง', 'รอ /scan หรือตรวจเครือข่าย ROS 2')
        self._edge('odom', odom_ok, 'ODOM_ONLINE', 'ODOM_UNAVAILABLE',
                   'Odometry ส่งข้อมูลแล้ว', 'ยังไม่มี Odometry ที่ใหม่พอ',
                   'ได้รับ /odom ต่อเนื่อง', 'รอ /odom หรือตรวจ ROS 2')
        self._edge('tf', tf_ok, 'MAP_TF_READY', 'MAP_TF_UNAVAILABLE',
                   'แปลงตำแหน่งเป็นพิกัด map ได้', 'ยังแปลงตำแหน่งเป็น map ไม่ได้',
                   'TF map ไปฐานหุ่นพร้อม', 'รอ TF หรือข้อมูล pose ใหม่')

        nav = self.navigation_observation if nav_known else None
        if nav and nav['phase'] in ('NAVIGATING', 'RETURNING_HOME',
                                     'ARRIVED', 'CANCELED', 'FAILED', 'HOME'):
            overall = nav['phase']
        elif not scan_ok or not odom_ok or not tf_ok:
            overall = 'WAITING_FOR_DATA'
        elif nav and nav['phase'] == 'NOT_READY':
            overall = 'OBSERVING_NAV_NOT_READY'
        elif nav and nav['phase'] == 'READY':
            overall = 'OBSERVING_NAV_READY'
        else:
            overall = 'OBSERVING'
        summary = []
        if scan_ok:
            summary.append(f'LiDAR ทำงาน: {self.scan_observation["rays"]} ลำแสง, '
                           f'จุดสะท้อนที่มีระยะ: {self.scan_observation["valid_hits"]}')
        else:
            summary.append('รอข้อมูล LiDAR (/scan) ที่ใหม่พอ')
        if odom_ok and tf_ok and self.global_pose:
            summary.append(f'ตำแหน่งใน map: x={self.global_pose["x"]:.2f}, '
                           f'y={self.global_pose["y"]:.2f} เมตร')
        elif not odom_ok:
            summary.append('รอข้อมูล Odometry (/odom)')
        else:
            summary.append('รอ TF สำหรับพิกัด map')
        count = self.world_observation['occupied_cell_count'] if scan_ok and tf_ok else None
        if count is None:
            summary.append('ยังประเมินเซลล์สิ่งกีดขวางล่าสุดไม่ได้')
        else:
            summary.append(f'ตรวจพบเซลล์สะท้อน LiDAR ภายในสนามล่าสุด {count} เซลล์ '
                           '(ไม่ใช่การนับจำนวนวัตถุ)')
        nearest = self.scan_observation['min_range_m'] if scan_ok else None
        if nearest is not None:
            summary.append(f'จุดสะท้อนที่ใกล้ที่สุดตาม /scan ≈ {nearest:.2f} เมตร '
                           '(ไม่ใช่ระยะปลอดภัยสำหรับการเคลื่อนที่)')
        if nav is not None:
            summary.append(f'Robot Bridge รายงาน Navigation: {nav["phase"]}; '
                           f'ready_for_goal={nav["ready_for_goal"]}')
        else:
            summary.append('ยังไม่มีสถานะ Navigation ที่ใหม่พอ')
        if not battery_ok:
            summary.append('ยังไม่มีข้อมูลแบตเตอรี่ที่ใหม่พอ')
        if not self._fresh(self.last_map_at, now, 3600.0):
            summary.append('ยังไม่ได้รับแผนที่ /map ในช่วงการทำงานปัจจุบัน')
        if not self._fresh(self.last_costmap_at, now, 5.0):
            summary.append('ยังไม่มี Costmap ล่าสุดสำหรับสรุปการหลบสิ่งกีดขวาง')
        if self.latest_command and self._fresh(self.last_user_request_at, now, 60.0):
            summary.append('พบคำขอผ่าน /guide/user_request แต่ยังยืนยันว่า Goal ถูกยอมรับไม่ได้')
        elif not nav or not nav['request_id']:
            summary.append('ยังไม่มี Goal/คำสั่งนำทางที่ยืนยันได้')

        self.emit('robot_mind_state', {
            'schema': 'observability-v1',
            'mode': self.bridge_mode,
            'simulated': self.bridge_mode == 'demo',
            'not_private_reasoning': True,
            'status': overall,
            'headline_th': ('กำลังติดตามข้อมูล ROS 2 (DEMO)' if self.bridge_mode == 'demo'
                            else 'กำลังติดตามข้อมูล ROS 2'),
            'observations_th': summary,
            'sensors': {
                'scan': {'fresh': scan_ok, 'age_s': self._age(self.last_scan_at, now),
                         **(self.scan_observation if scan_ok else {})},
                'odom': {'fresh': odom_ok, 'age_s': self._age(self.last_odom_at, now)},
                'tf_map': {'fresh': tf_ok, 'age_s': self._age(self.last_tf_at, now)},
                'battery': {'fresh': battery_ok, 'age_s': self._age(self.last_battery_at, now)},
                'map': {'ever_received': self.last_map_at is not None},
                'costmap': {'fresh': self._fresh(self.last_costmap_at, now, 5.0),
                            'ever_received': self.last_costmap_at is not None},
            },
            'pose_map': self.global_pose if tf_ok and odom_ok else None,
            'lidar_summary': self.world_observation if scan_ok and tf_ok else None,
            'navigation': nav,
            'decision_checks': [
                {'code': 'SCAN', 'passed': scan_ok, 'basis': '/scan',
                 'detail_th': 'มีข้อมูล LiDAR ที่ใหม่พอ' if scan_ok else 'ยังไม่ได้รับ LiDAR ใหม่'},
                {'code': 'ODOM', 'passed': odom_ok, 'basis': '/odom',
                 'detail_th': 'มี Odometry ที่ใหม่พอ' if odom_ok else 'ยังไม่มี Odometry ใหม่'},
                {'code': 'TF_MAP', 'passed': tf_ok, 'basis': 'TF',
                 'detail_th': 'แปลงตำแหน่งเข้ากรอบ map ได้' if tf_ok else 'ยังรอ TF map'},
                {'code': 'NAV_GOAL_READY',
                 'passed': (nav['ready_for_goal'] if nav is not None else False),
                 'basis': '/robot/navigation_state',
                 'detail_th': 'รับ Goal ได้ตามสถานะ Robot Bridge' if nav and nav['ready_for_goal']
                              else 'ยังไม่ยืนยันว่ารับ Goal ได้'},
                {'code': 'COSTMAP_FRESH',
                 'passed': self._fresh(self.last_costmap_at, now, 5.0),
                 'basis': '/local_costmap/costmap',
                 'detail_th': 'ได้รับ Costmap ล่าสุด' if self._fresh(self.last_costmap_at, now, 5.0)
                              else 'ไม่มี Costmap ล่าสุด'},
                {'code': 'NAV2_PLANNER_TRACE', 'passed': False,
                 'basis': 'not_instrumented',
                 'detail_th': 'ยังไม่ได้ต่อ Topic/Feedback ที่ยืนยันขั้นตอนภายใน Nav2'},
            ],
            'last_command': self.latest_command if self._fresh(self.last_user_request_at, now, 60.0) else None,
            'last_vlm_observation': self.latest_scene_text if self._fresh(self.last_scene_at, now, 30.0) else None,
            'last_vr_subtitle': self.latest_subtitle_text if self._fresh(self.last_subtitle_at, now, 30.0) else None,
            'recent_activities': list(self.recent_activities),
            'updated_every_s': 1.0,
        })


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VRBridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop_websocket()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
