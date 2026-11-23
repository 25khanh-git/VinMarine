"""Publish frames from a USB camera, a video file or a single image.

source = "0"            -> /dev/video0
source = "/dev/video2"  -> that device
source = "pool.mp4"     -> video file (loops when loop:=true), good for testing on the laptop
source = "frame.jpg"    -> one image, re-published at fps
"""
import os

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

IMAGE_EXT = ('.jpg', '.jpeg', '.png', '.bmp')


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        self.source = str(self.declare_parameter('source', '0').value)
        self.fps = float(self.declare_parameter('fps', 15.0).value)
        self.width = int(self.declare_parameter('width', 640).value)
        self.height = int(self.declare_parameter('height', 480).value)
        self.loop = bool(self.declare_parameter('loop', True).value)
        self.frame_id = str(self.declare_parameter('frame_id', 'camera').value)

        self.bridge = CvBridge()
        self.still = None
        self.cap = None
        self.open_source()

        self.pub = self.create_publisher(Image, 'image_raw', 1)
        self.create_timer(1.0 / self.fps, self.grab)
        self.get_logger().info(f'Camera "{self.source}" -> {self.pub.topic_name} @ {self.fps} fps')

    def open_source(self):
        if self.source.lower().endswith(IMAGE_EXT):
            self.still = cv2.imread(os.path.expanduser(self.source), cv2.IMREAD_COLOR)
            if self.still is None:
                raise RuntimeError(f'Could not read image {self.source}')
            return
        src = int(self.source) if self.source.isdigit() else os.path.expanduser(self.source)
        self.cap = cv2.VideoCapture(src)
        if isinstance(src, int) or src.startswith('/dev/'):
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # always hand out the newest frame
        if not self.cap.isOpened():
            raise RuntimeError(f'Could not open camera/video {self.source}')

    def grab(self):
        if self.still is not None:
            frame = self.still
        else:
            ok, frame = self.cap.read()
            if not ok and self.loop:
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)  # video ended -> start again
                ok, frame = self.cap.read()
            if not ok:
                self.get_logger().warn('No frame from camera', throttle_duration_sec=2.0)
                return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.pub.publish(msg)

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
