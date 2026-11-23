"""Shared helpers for gate / bucket / pole detectors."""
import rclpy
from rclpy.node import Node

from rov_interfaces.msg import DetectionArray, Target


def box_size(det, image_width):
    return (det.x2 - det.x1) / max(image_width, 1)


def make_target(header, label='', cx=0.0, cy=0.0, size=0.0, conf=0.0):
    t = Target()
    t.header = header
    t.found = bool(label)
    t.label = label
    t.cx, t.cy, t.size, t.confidence = float(cx), float(cy), float(size), float(conf)
    return t


class ClassTargetNode(Node):
    """Pick the best detection whose class is in target_classes and publish it as a Target.

    detections (DetectionArray) -> target (Target), one message per frame (found=false if none).
    """

    def __init__(self, name, default_classes):
        super().__init__(name)
        self.classes = list(self.declare_parameter('target_classes', default_classes).value)
        self.min_conf = float(self.declare_parameter('min_confidence', 0.4).value)
        self.pub = self.create_publisher(Target, 'target', 10)
        self.create_subscription(DetectionArray, 'detections', self.on_detections, 10)
        self.get_logger().info(f'{name} looking for {self.classes}')

    def on_detections(self, msg):
        cands = [d for d in msg.detections
                 if d.class_name in self.classes and d.confidence >= self.min_conf]
        if not cands:
            self.pub.publish(make_target(msg.header))
            return
        # Prefer the earliest class in the list, then the biggest (closest) box
        best = min(cands, key=lambda d: (self.classes.index(d.class_name),
                                         -box_size(d, msg.image_width)))
        self.pub.publish(make_target(msg.header, best.class_name, best.cx, best.cy,
                                     box_size(best, msg.image_width), best.confidence))


def spin(node_cls):
    rclpy.init()
    node = node_cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
