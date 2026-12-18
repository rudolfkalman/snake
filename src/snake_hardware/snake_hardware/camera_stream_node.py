#!/usr/bin/env python3
"""Convert the authenticated MJPEG camera stream into ROS Image messages."""

import base64
import http.client
import io
import threading
import time
from urllib.parse import urlsplit

from PIL import Image as PillowImage
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class CameraStreamNode(Node):
    def __init__(self):
        super().__init__('snake_camera_stream')
        self.declare_parameter('stream_url', 'http://192.168.1.168/action/live.flv')
        self.declare_parameter('username', 'admin')
        self.declare_parameter('password', '')
        self.declare_parameter('image_topic', '/snake/camera/image')
        self.declare_parameter('frame_id', 'camera_link')
        self.publisher = self.create_publisher(
            Image, str(self.get_parameter('image_topic').value), 2)
        self.running = True
        self.worker = threading.Thread(target=self.read_stream, daemon=True)
        self.worker.start()
        self.get_logger().info(
            f"Publishing camera stream on {self.get_parameter('image_topic').value}")

    def read_stream(self):
        while self.running:
            password = str(self.get_parameter('password').value)
            if not password:
                self.get_logger().error(
                    'Set the password parameter to connect to the IP camera')
                time.sleep(5.0)
                continue
            user = str(self.get_parameter('username').value)
            credentials = base64.b64encode(
                f'{user}:{password}'.encode('utf-8')).decode('ascii')
            url = urlsplit(str(self.get_parameter('stream_url').value))
            connection_type = (http.client.HTTPSConnection if url.scheme == 'https'
                               else http.client.HTTPConnection)
            connection = connection_type(
                url.hostname, url.port, timeout=10.0)
            try:
                path = url.path or '/'
                if url.query:
                    path += '?' + url.query
                connection.request('GET', path, headers={
                    'Authorization': f'Basic {credentials}',
                    'Accept': 'multipart/x-mixed-replace',
                })
                response = connection.getresponse()
                if response.status != 200:
                    raise RuntimeError(
                        f'Camera HTTP returned {response.status} {response.reason}')
                self.consume_mjpeg(response)
            except Exception as error:  # Keep the stream reconnecting on network errors.
                self.get_logger().warning(f'Camera stream error: {error}')
                time.sleep(1.0)
            finally:
                connection.close()

    def consume_mjpeg(self, response):
        buffer = bytearray()
        while self.running:
            chunk = response.read1(8192)
            if not chunk:
                return
            buffer.extend(chunk)
            while True:
                start = buffer.find(b'\xff\xd8')
                if start < 0:
                    if len(buffer) > 1:
                        del buffer[:-1]
                    break
                end = buffer.find(b'\xff\xd9', start + 2)
                if end < 0:
                    if start:
                        del buffer[:start]
                    break
                jpeg = bytes(buffer[start:end + 2])
                del buffer[:end + 2]
                self.publish_jpeg(jpeg)

    def publish_jpeg(self, jpeg):
        try:
            with PillowImage.open(io.BytesIO(jpeg)) as decoded:
                rgb = decoded.convert('RGB')
                message = Image()
                message.header.stamp = self.get_clock().now().to_msg()
                message.header.frame_id = str(self.get_parameter('frame_id').value)
                message.height = rgb.height
                message.width = rgb.width
                message.encoding = 'rgb8'
                message.is_bigendian = False
                message.step = rgb.width * 3
                message.data = rgb.tobytes()
                self.publisher.publish(message)
        except Exception as error:
            self.get_logger().debug(f'Discarding invalid camera frame: {error}')

    def destroy_node(self):
        self.running = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraStreamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
