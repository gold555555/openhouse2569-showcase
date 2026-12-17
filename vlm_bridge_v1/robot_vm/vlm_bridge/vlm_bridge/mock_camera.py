"""Publish a JPEG test frame; useful before buying/connecting real camera."""
from pathlib import Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from ament_index_python.packages import get_package_share_directory


class MockCamera(Node):
    def __init__(self):
        super().__init__('vlm_mock_camera')
        self.declare_parameter('topic', '/camera/image_raw/compressed')
        self.topic = str(self.get_parameter('topic').value)
        image_path = Path(get_package_share_directory('vlm_bridge')) / 'demo_camera.jpg'
        self.jpeg = image_path.read_bytes()
        self.pub = self.create_publisher(CompressedImage, self.topic, 10)
        self.create_timer(2.0, self.publish)
        self.get_logger().warning('PUBLISHING FAKE CAMERA IMAGE, NOT REAL TURTLEBOT3 VIDEO')

    def publish(self):
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'mock_camera_optical_frame'
        msg.format = 'jpeg'
        msg.data = self.jpeg
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MockCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
