import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import Wrench

# Same layout as thruster_mixer: (x, y, yaw) sign for FL, FR, RL, RR
MIX = [
    (1, -1, -1),
    (1, 1, 1),
    (1, 1, -1),
    (1, -1, 1),
]
COS45 = math.cos(math.radians(45))


class FakeThrusters(Node):
    def __init__(self):
        super().__init__('fake_thrusters')
        self.max_thrust = self.declare_parameter('max_thrust', 40.0).value  # N per thruster
        self.tau = self.declare_parameter('tau', 0.15).value               # motor response time (s)
        self.timeout = self.declare_parameter('timeout', 0.5).value        # failsafe (s)
        self.arm = self.declare_parameter('arm', 0.2).value                # lever arm for yaw (m)
        self.dt = 0.02                                                     # 50 Hz

        self.target = [0.0] * 8
        self.thrust = [0.0] * 8
        self.last_cmd = self.get_clock().now()

        self.create_subscription(Float32MultiArray, 'thruster_cmd', self.on_cmd, 10)
        self.pub = self.create_publisher(Wrench, 'thrust_wrench', 10)
        self.create_timer(self.dt, self.update)
        self.get_logger().info('Fake thrusters ready')

    def on_cmd(self, msg):
        if len(msg.data) != 8:
            self.get_logger().warn(f'Expected 8 values, got {len(msg.data)}')
            return
        self.target = [max(-1.0, min(1.0, v)) for v in msg.data]
        self.last_cmd = self.get_clock().now()

    def update(self):
        # Failsafe: no command for too long -> stop all thrusters
        age = (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
        if age > self.timeout:
            self.target = [0.0] * 8

        # Motor lag: thrust moves gradually toward the target
        alpha = min(1.0, self.dt / self.tau)
        for i in range(8):
            goal = self.target[i] * self.max_thrust
            self.thrust[i] += (goal - self.thrust[i]) * alpha

        h = self.thrust[:4]
        v = self.thrust[4:]
        w = Wrench()
        w.force.x = COS45 * sum(m[0] * t for m, t in zip(MIX, h))
        w.force.y = COS45 * sum(m[1] * t for m, t in zip(MIX, h))
        w.torque.z = self.arm * sum(m[2] * t for m, t in zip(MIX, h))
        w.force.z = sum(v)
        self.pub.publish(w)


def main():
    rclpy.init()
    node = FakeThrusters()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()