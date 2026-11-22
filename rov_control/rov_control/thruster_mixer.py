import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray


def clip(v):
    return max(-1.0, min(1.0, v))


class ThrusterMixer(Node):
    def __init__(self):
        super().__init__('thruster_mixer')
        self.sub = self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.pub = self.create_publisher(Float32MultiArray, 'thruster_cmd', 10)
        self.get_logger().info('Thruster mixer started')

    def on_cmd(self, msg):
        x = msg.linear.x      # tiến / lùi
        y = msg.linear.y      # sang trái / phải
        z = msg.linear.z      # lên / xuống
        yaw = msg.angular.z   # xoay

        fl = x - y - yaw      # trước-trái
        fr = x + y + yaw      # trước-phải
        rl = x + y - yaw      # sau-trái
        rr = x - y + yaw      # sau-phải
        v = [z, z, z, z]      # 4 thruster đứng

        out = Float32MultiArray()
        out.data = [clip(t) for t in [fl, fr, rl, rr] + v]
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ThrusterMixer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()