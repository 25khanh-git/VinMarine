"""Turn gate-post detections into one gate target (front camera).

The model sees each post separately. Two posts -> label "gate", cx/cy = the gap between them,
size = gap width. One post -> label "gate_post" so the mission can still turn toward it.

post_class:=navigation_gate_post     (default, main run)
post_class:=qualification_gate_post  (qualification run)
"""
from rclpy.node import Node

from rov_interfaces.msg import DetectionArray, Target
from rov_sensors.target_utils import box_size, make_target, spin


class GateDetector(Node):
    def __init__(self):
        super().__init__('gate_detector')
        self.post_class = self.declare_parameter('post_class', 'navigation_gate_post').value
        self.min_conf = float(self.declare_parameter('min_confidence', 0.4).value)
        # Two posts must be at least this far apart (fraction of image width) to count as a gate.
        # 0.03: with the 116 deg (in water) lens a 1.5 m gate at 8 m is only ~0.055 wide.
        self.min_gap = float(self.declare_parameter('min_gap', 0.03).value)
        self.pub = self.create_publisher(Target, 'target', 10)
        self.create_subscription(DetectionArray, 'detections', self.on_detections, 10)
        self.get_logger().info(f'Gate detector looking for {self.post_class}')

    def on_detections(self, msg):
        posts = [d for d in msg.detections
                 if d.class_name == self.post_class and d.confidence >= self.min_conf]
        posts.sort(key=lambda d: -d.confidence)
        w = msg.image_width

        # Best pair: highest-confidence posts that are clearly left and right of each other
        for i, a in enumerate(posts):
            for b in posts[i + 1:]:
                left, right = (a, b) if a.cx < b.cx else (b, a)
                gap = (right.x1 - left.x2) / max(w, 1)
                if gap < self.min_gap:
                    continue
                t = make_target(
                    msg.header, 'gate',
                    cx=(left.cx + right.cx) / 2.0,
                    cy=(left.cy + right.cy) / 2.0,
                    size=(right.x2 - left.x1) / max(w, 1),
                    conf=min(left.confidence, right.confidence))
                t.skew = self.skew(left, right, msg.image_height)
                self.pub.publish(t)
                return

        if posts:
            p = posts[0]
            self.pub.publish(make_target(msg.header, 'gate_post', p.cx, p.cy,
                                         box_size(p, w), p.confidence))
        else:
            self.pub.publish(make_target(msg.header))

    @staticmethod
    def skew(left, right, image_height):
        """Closer post looks taller. Only trusted if no box is cut by the image edge."""
        edge = 2.0
        for d in (left, right):
            if d.y1 <= edge or d.y2 >= image_height - edge:
                return 0.0
        hl, hr = left.y2 - left.y1, right.y2 - right.y1
        return float((hl - hr) / max(hl + hr, 1e-6))


def main():
    spin(GateDetector)
