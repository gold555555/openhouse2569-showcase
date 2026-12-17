"""TurtleBot3 / ROS 2 image -> Tailscale WebSocket, replies -> ROS 2 status.

Demo/integration bridge only. VLM descriptions must never control robot motion directly.
"""
import asyncio
import base64
import json
import os
import queue
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import String
from ai_interfaces.msg import SceneObservation
import websockets


def epoch_ms():
    return int(time.time() * 1000)


def frame_stamp_ms(header):
    sec, ns = int(header.stamp.sec), int(header.stamp.nanosec)
    return sec * 1000 + ns // 1_000_000 if sec or ns else epoch_ms()


class VlmBridge(Node):
    def __init__(self):
        super().__init__('vlm_bridge')
        self.declare_parameter('raw_topic', '/camera/image_raw')
        self.declare_parameter('compressed_topic', '/camera/image_raw/compressed')
        self.declare_parameter('max_width', 640)
        self.declare_parameter('jpeg_quality', 70)
        self.declare_parameter('send_fps', 0.5)
        self.raw_topic = self.get_parameter('raw_topic').value
        self.compressed_topic = self.get_parameter('compressed_topic').value
        self.max_width = max(160, int(self.get_parameter('max_width').value))
        self.quality = max(30, min(90, int(self.get_parameter('jpeg_quality').value)))
        self.send_fps = max(0.1, min(2.0, float(self.get_parameter('send_fps').value)))
        self.frame_lock = threading.Lock()
        self.latest_frame = None
        self.latest_counter = 0
        self.last_frame_received_ms = None
        self.ws_clients = set()
        self.result_queue = queue.Queue(maxsize=40)
        self.result_pub = self.create_publisher(String, '/vlm/result_json', 10)
        self.scene_pub = self.create_publisher(SceneObservation, '/vlm/scene', 10)
        self.status_pub = self.create_publisher(String, '/vlm/status_json', 10)
        self.create_subscription(CompressedImage, self.compressed_topic, self.on_compressed, qos_profile_sensor_data)
        self.create_subscription(Image, self.raw_topic, self.on_raw, qos_profile_sensor_data)
        self.create_timer(0.2, self.drain_results)
        self.create_timer(1.0, self.publish_status)
        self.get_logger().info(f'Camera topics: {self.raw_topic} OR {self.compressed_topic}')
        self.get_logger().info(f'JPEG output up to {self.max_width}px, <= {self.send_fps:.1f} fps')
        self.warned_raw = False
        self.warned_format = False
        self.warned_cv = False

    def remember_frame(self, jpeg, width, height, header, source_topic):
        if not jpeg or len(jpeg) > 2_000_000:
            return
        frame = {
            'stamp_ms': frame_stamp_ms(header),
            'frame_id': header.frame_id or 'camera_optical_frame',
            'width': int(width),
            'height': int(height),
            'source_topic': source_topic,
            'encoding': 'jpeg',
            'image_b64': base64.b64encode(jpeg).decode('ascii'),
        }
        with self.frame_lock:
            self.latest_frame = frame
            self.latest_counter += 1
            self.last_frame_received_ms = epoch_ms()

    def on_compressed(self, msg):
        # JPEG is already efficiently compressed; no conversion needed.
        fmt = (msg.format or '').lower()
        data = bytes(msg.data)
        if 'jpeg' not in fmt and 'jpg' not in fmt and not data.startswith(b'\xff\xd8'):
            if not self.warned_format:
                self.get_logger().warning('Compressed camera must be JPEG; use raw topic for other formats.')
                self.warned_format = True
            return
        # Determine exact dimensions if OpenCV is available; otherwise 0 means unknown.
        width = height = 0
        try:
            import cv2
            import numpy as np
            decoded = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if decoded is None:
                self.get_logger().warning('Cannot decode camera JPEG')
                return
            height, width = decoded.shape[:2]
            if width > self.max_width:
                scale = self.max_width / width
                decoded = cv2.resize(decoded, (self.max_width, round(height * scale)))
            decoded = cv2.rotate(decoded, cv2.ROTATE_180)
            success, result = cv2.imencode('.jpg', decoded, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if not success:
                return
            data = result.tobytes()
            height, width = decoded.shape[:2]
        except ImportError:
            self.get_logger().error('OpenCV required for 180-degree rotation')
            return
        self.remember_frame(data, width, height, msg.header, self.compressed_topic)

    def on_raw(self, msg):
        # Handle row padding (`step`) correctly for the requested raw encodings.
        try:
            import cv2
            import numpy as np
        except ImportError:
            if not self.warned_cv:
                self.get_logger().warning('Raw camera needs python3-opencv and python3-numpy. Compressed JPEG still works.')
                self.warned_cv = True
            return
        encoding = str(msg.encoding).lower()
        channels = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(encoding)
        if channels is None or msg.height == 0 or msg.width == 0 or msg.step < msg.width * channels:
            if not self.warned_raw:
                self.get_logger().warning(f'Unsupported raw image: encoding={encoding}; expected rgb8/bgr8/mono8')
                self.warned_raw = True
            return
        try:
            a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            a = a[:, :msg.width * channels].reshape((msg.height, msg.width, channels)) if channels == 3 else a[:, :msg.width]
            if encoding == 'rgb8':
                a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
            if msg.width > self.max_width:
                a = cv2.resize(a, (self.max_width, round(msg.height * self.max_width / msg.width)))
            a = cv2.rotate(a, cv2.ROTATE_180)
            ok, packed = cv2.imencode('.jpg', a, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok:
                h, w = a.shape[:2]
                self.remember_frame(packed.tobytes(), w, h, msg.header, self.raw_topic)
        except (ValueError, cv2.error) as exc:
            self.get_logger().warning(f'Invalid raw camera image: {exc}')

    def drain_results(self):
        for _ in range(20):
            try:
                obj = self.result_queue.get_nowait()
            except queue.Empty:
                break
            result = String()
            result.data = json.dumps(obj, ensure_ascii=False, separators=(',', ':'))
            self.result_pub.publish(result)
            scene = SceneObservation()
            scene.header.stamp = self.get_clock().now().to_msg()
            scene.generated_at = scene.header.stamp
            scene.observation_id = f"vlm-{obj.get('ts_ms', 0)}-{obj.get('data', {}).get('frame_seq', -1)}"
            scene.description = str(obj.get('data', {}).get('description', ''))
            self.scene_pub.publish(scene)
            desc = str(obj.get('data', {}).get('description', ''))[:110]
            self.get_logger().info(f'VLM result received: {desc}')

    def publish_status(self):
        now = epoch_ms()
        age = now - self.last_frame_received_ms if self.last_frame_received_ms else None
        payload = {
            'camera': 'OK' if age is not None and age < 3000 else 'WAITING',
            'camera_age_ms': age,
            'connected_vlm_clients': len(self.ws_clients),
            'cloud_inference_on_vm': False,
            'mode': 'BRIDGE_ONLY',
            'ts_ms': now,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(msg)


async def ws_server(node, host, port):
    async def handler(ws, path=None):
        node.ws_clients.add(ws)
        node.get_logger().info('VLM Windows client connected')
        try:
            hello = {'v':1,'type':'vlm_hello','ts_ms':epoch_ms(),'data':{'protocol':'vlm_bridge_v1','image_type':'vlm_frame','reply_type':'vlm_result','requires_goal':False}}
            await ws.send(json.dumps(hello))
            async for text in ws:
                if not isinstance(text, str) or len(text) > 100_000:
                    continue
                try:
                    obj = json.loads(text)
                except (ValueError, TypeError):
                    continue
                if obj.get('v') == 1 and obj.get('type') == 'vlm_result' and isinstance(obj.get('data'), dict):
                    body = obj['data']
                    if not isinstance(body.get('description'), str) or len(body['description']) > 4000:
                        continue
                    # Never accept cloud-generated motor goals or commands here.
                    safe = {
                        'v': 1,
                        'type': 'vlm_result',
                        'ts_ms': epoch_ms(),
                        'data': {
                            'frame_seq': int(body.get('frame_seq', -1)),
                            'description': body['description'],
                            'objects': body.get('objects', []) if isinstance(body.get('objects', []), list) else [],
                            'model': str(body.get('model', 'unknown'))[:100],
                            'is_mock': bool(body.get('is_mock', False)),
                        },
                    }
                    try:
                        node.result_queue.put_nowait(safe)
                    except queue.Full:
                        node.get_logger().warning('Dropping VLM reply: result queue is full')
        except websockets.exceptions.ConnectionClosed:
            pass
        finally:
            node.ws_clients.discard(ws)
            node.get_logger().info('VLM Windows client disconnected')

    async def frame_pump():
        seq = 0
        last_counter = -1
        while rclpy.ok():
            await asyncio.sleep(1.0 / node.send_fps)
            if not node.ws_clients:
                continue
            with node.frame_lock:
                current = node.latest_frame
                counter = node.latest_counter
            if current is None or counter == last_counter:
                continue
            last_counter = counter
            seq += 1
            wire = json.dumps({'v':1,'type':'vlm_frame','seq':seq,'ts_ms':epoch_ms(),'data':current},separators=(',',':'))
            clients = list(node.ws_clients)
            await asyncio.gather(*(send_safely(client, wire) for client in clients))

    async def send_safely(ws, wire):
        try:
            await asyncio.wait_for(ws.send(wire), timeout=3.0)
        except (asyncio.TimeoutError, websockets.exceptions.ConnectionClosed, OSError):
            node.ws_clients.discard(ws)
            try:
                await ws.close()
            except Exception:
                pass

    async with websockets.serve(handler, host, port, max_size=150_000, ping_interval=20, ping_timeout=15):
        node.get_logger().info(f'VLM WebSocket ready ws://{host}:{port} (Tailscale only recommended)')
        await frame_pump()


def main(args=None):
    rclpy.init(args=args)
    node = VlmBridge()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    host = os.environ.get('VLM_BRIDGE_BIND', '127.0.0.1')
    port = int(os.environ.get('VLM_BRIDGE_PORT', '8766'))
    try:
        asyncio.run(ws_server(node, host, port))
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()
        spinner.join(timeout=2)
        node.destroy_node()


if __name__ == '__main__':
    main()
