import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from mavros_msgs.msg import ManualControl


def clip(v):
    return max(-1.0, min(1.0, v))


class MavrosBridge(Node):
    def __init__(self):
        super().__init__('mavros_bridge')
        self.timeout = self.declare_parameter('timeout', 0.5).value  # failsafe (s)
        self.cmd = Twist()
        self.last_cmd = self.get_clock().now()

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.pub = self.create_publisher(ManualControl, '/mavros/manual_control/send', 10)
        self.create_timer(0.05, self.send)  # 20 Hz
        self.get_logger().info('MAVROS bridge started')

    def on_cmd(self, msg):
        self.cmd = msg
        self.last_cmd = self.get_clock().now()

    def send(self):
        # No new command for too long -> send neutral (stop)
        age = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        c = self.cmd if age < self.timeout else Twist()

        out = ManualControl()
        out.header.stamp = self.get_clock().now().to_msg()
        out.x = 1000.0 * clip(c.linear.x)         # forward +
        out.y = -1000.0 * clip(c.linear.y)        # ROS left+  -> MAVLink right+
        out.z = 500.0 + 500.0 * clip(c.linear.z)  # 0 down, 500 neutral, 1000 up
        out.r = -1000.0 * clip(c.angular.z)       # ROS CCW+   -> MAVLink CW+
        self.pub.publish(out)


def main():
    rclpy.init()
    node = MavrosBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    