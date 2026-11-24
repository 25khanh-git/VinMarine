"""Fake front camera + YOLO for Gazebo: turns the robot's true pose into gate-post detections.

SITL/Gazebo has no camera model, so this node does what camera + YOLO would do for the gate:
it projects the two gate posts into a pinhole camera on the robot's nose and publishes them as
a DetectionArray. The real gate_detector -> mission_gate chain runs unchanged on top of it.

  /world/rov_pool/dynamic_pose/info  --ros_gz_bridge-->  poses (tf2_msgs/TFMessage)
  poses -> [this node] -> detections (rov_interfaces/DetectionArray)

Modelled: field of view, max visible range (murky water), posts leaving the frame when close,
pixel noise, random missed frames. Not modelled: roll/pitch, occlusion, false positives.
Gate parameters must match the gate model in worlds/rov_pool.sdf.
"""
import math
import random

from rclpy.node import Node
from tf2_msgs.msg import TFMessage

from rov_interfaces.msg import Detection, DetectionArray
from rov_sensors.target_utils import spin


class FakeGateCamera(Node):
    def __init__(self):
        super().__init__('fake_gate_camera')
        p = self.declare_parameter
        self.robot_name = p('robot_name', 'vinmarine_rov').value
        self.post_class = p('post_class', 'navigation_gate_post').value
        # gate in Gazebo world coordinates (x forward from spawn, y left, z up)
        self.gate_x = p('gate_x', 7.0).value
        self.gate_y = p('gate_y', 1.0).value
        self.gate_z = p('gate_z', -1.1).value       # centre height
        self.gate_yaw = p('gate_yaw', 0.0).value    # rad, 0 = robot passes along +x
        self.gate_width = p('gate_width', 1.5).value  # m between post centres
        self.post_height = p('post_height', 1.0).value
        self.post_width = p('post_width', 0.08).value
        # camera
        self.width = int(p('image_width', 640).value)
        self.height = int(p('image_height', 480).value)
        self.hfov = math.radians(p('hfov_deg', 116.0).value)  # 130 deg lens, flat port, in water
        self.cam_forward = p('cam_forward', 0.25).value  # m, camera ahead of model origin
        self.max_range = p('max_range', 8.0).value       # m, visibility in water
        self.min_range = p('min_range', 0.3).value
        self.fps = p('fps', 15.0).value
        self.noise_px = p('noise_px', 3.0).value
        self.dropout = p('dropout', 0.1).value           # chance a post is missed in a frame

        self.f = (self.width / 2.0) / math.tan(self.hfov / 2.0)
        self.pose = None  # (x, y, z, yaw)
        self.warned = False
        self.create_subscription(TFMessage, 'poses', self.on_poses, 10)
        self.pub = self.create_publisher(DetectionArray, 'detections', 10)
        self.create_timer(1.0 / self.fps, self.tick)
        self.get_logger().info(
            f'Fake camera: gate at ({self.gate_x}, {self.gate_y}, {self.gate_z}), '
            f'width {self.gate_width} m, hfov {math.degrees(self.hfov):.0f} deg')

    def on_poses(self, msg):
        if not msg.transforms:
            return
        # ros_gz_bridge (jazzy) leaves child_frame_id empty. dynamic_pose/info lists only moving
        # models and their links, model first, and the ROV is the only moving model -> entry 0.
        if all(not tf.child_frame_id for tf in msg.transforms):
            found = msg.transforms[0]
        else:
            found = next((tf for tf in msg.transforms
                          if tf.child_frame_id == self.robot_name), None)
        if found is not None:
            t, q = found.transform.translation, found.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.pose = (t.x, t.y, t.z, yaw)
            return
        if not self.warned:
            self.warned = True
            names = sorted({tf.child_frame_id for tf in msg.transforms})
            self.get_logger().warn(f'{self.robot_name} not in poses, got {names}')

    def project_post(self, px, py):
        """Box (x1, y1, x2, y2) of one post in pixels, or None if not visible."""
        rx, ry, rz, yaw = self.pose
        cam_x = rx + self.cam_forward * math.cos(yaw)
        cam_y = ry + self.cam_forward * math.sin(yaw)
        dx, dy = px - cam_x, py - cam_y
        bx = math.cos(yaw) * dx + math.sin(yaw) * dy     # forward
        by = -math.sin(yaw) * dx + math.cos(yaw) * dy    # left
        if bx < self.min_range or math.hypot(bx, by) > self.max_range:
            return None
        cu, cv = self.width / 2.0, self.height / 2.0
        u = cu - self.f * by / bx
        half = self.f * self.post_width / 2.0 / bx
        top = cv - self.f * (self.gate_z + self.post_height / 2.0 - rz) / bx
        bot = cv - self.f * (self.gate_z - self.post_height / 2.0 - rz) / bx
        x1, x2 = max(0.0, u - half), min(float(self.width), u + half)
        y1, y2 = max(0.0, top), min(float(self.height), bot)
        if x2 - x1 < 2.0 or y2 - y1 < 2.0:
            return None
        n = self.noise_px
        x1, x2 = x1 + random.gauss(0, n), x2 + random.gauss(0, n)
        y1, y2 = y1 + random.gauss(0, n), y2 + random.gauss(0, n)
        return min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2), bx

    def tick(self):
        out = DetectionArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'front_camera'
        out.image_width, out.image_height = self.width, self.height
        if self.pose is None:
            self.pub.publish(out)
            return
        # posts at +-gate_width/2 along the gate's own left axis
        lx, ly = -math.sin(self.gate_yaw), math.cos(self.gate_yaw)
        for side in (1.0, -1.0):
            if random.random() < self.dropout:
                continue
            px = self.gate_x + side * lx * self.gate_width / 2.0
            py = self.gate_y + side * ly * self.gate_width / 2.0
            box = self.project_post(px, py)
            if box is None:
                continue
            x1, y1, x2, y2, dist = box
            d = Detection()
            d.class_name = self.post_class
            d.class_id = 0
            d.confidence = float(max(0.45, 0.95 - 0.05 * dist))
            d.x1, d.y1, d.x2, d.y2 = float(x1), float(y1), float(x2), float(y2)
            d.cx = float(((x1 + x2) / 2.0 - self.width / 2.0) / (self.width / 2.0))
            d.cy = float(((y1 + y2) / 2.0 - self.height / 2.0) / (self.height / 2.0))
            out.detections.append(d)
        self.pub.publish(out)


def main():
    spin(FakeGateCamera)
