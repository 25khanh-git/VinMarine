"""Measure speed_per_stick in Gazebo: how many m/s the robot moves per unit of forward command.

Dives to target_depth, turns face_turn degrees (default 180: away from the gate, into the open
half of the pool), then for each command in `commands` drives straight for run_time seconds.
The first accel_time seconds of each run are skipped (robot still speeding up); speed is measured
over the rest from the robot's true Gazebo position (/gz/poses, via ros_gz_bridge).

    speed_per_stick = measured speed / command

Prints one line per run and the average at the end, then surfaces and disarms.
Run with:  tools/start_gazebo_sim.sh calibrate
      or:  ros2 launch rov_bringup calibrate_speed.launch.py   (Gazebo + SITL already running)
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from mavros_msgs.msg import State, VfrHud
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage

DT = 0.05


def clip(v, lim=1.0):
    return max(-lim, min(lim, v))


class CalibrateSpeed(Node):
    def __init__(self):
        super().__init__('calibrate_speed')
        p = self.declare_parameter
        self.commands = [float(c) for c in p('commands', [0.3, 0.5]).value]
        self.run_time = p('run_time', 10.0).value
        self.accel_time = p('accel_time', 3.0).value
        self.rest_time = p('rest_time', 4.0).value     # stop between runs
        self.target_depth = p('target_depth', 1.0).value
        self.mode = p('mode', 'ALT_HOLD').value
        self.face_turn = p('face_turn', 180.0).value   # deg clockwise before the runs

        self.fcu = State()
        self.depth = None
        self.depth_zero = None
        self.heading = None
        self.turned = 0.0
        self.pos = None            # (x, y) in Gazebo
        self.start_pos = None
        self.results = []          # (command, speed, speed_per_stick, sideways drift)
        self.i = 0

        self.create_subscription(State, '/mavros/state', lambda m: setattr(self, 'fcu', m), 10)
        self.create_subscription(VfrHud, '/mavros/vfr_hud', self.on_hud, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/gz/poses', self.on_poses, 10)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')

        self.state = 'WAIT'
        self.t_state = self.now()
        self.t_request = 0.0
        self.create_timer(DT, self.step)
        self.get_logger().info(f'Speed calibration, commands {self.commands}, '
                               f'{self.run_time:.0f} s each')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def go(self, state):
        self.state = state
        self.t_state = self.now()
        self.t_request = 0.0

    def send(self, x=0.0, z=0.0):
        t = Twist()
        t.linear.x, t.linear.z = clip(x), clip(z)
        self.pub.publish(t)

    def hold_z(self):
        err = self.depth - self.target_depth
        return 0.0 if abs(err) < 0.08 else clip(0.8 * err, 0.4)

    def request(self, client, req):
        if self.now() - self.t_request < 1.0 or not client.service_is_ready():
            return
        self.t_request = self.now()
        client.call_async(req)

    def on_hud(self, msg):
        raw = -float(msg.altitude)
        if self.depth_zero is None:
            self.depth_zero = raw
        self.depth = raw - self.depth_zero
        h = float(msg.heading)
        if self.heading is not None:
            self.turned += (h - self.heading + 180.0) % 360.0 - 180.0  # + = clockwise
        self.heading = h

    def on_poses(self, msg):
        # ros_gz_bridge leaves names empty; the ROV is the only moving model -> entry 0
        if msg.transforms:
            t = msg.transforms[0].transform.translation
            self.pos = (t.x, t.y)

    def finish_run(self):
        cmd = self.commands[self.i]
        dx, dy = self.pos[0] - self.start_pos[0], self.pos[1] - self.start_pos[1]
        dist = math.hypot(dx, dy)
        secs = self.run_time - self.accel_time
        speed = dist / secs
        sps = speed / cmd
        self.results.append((cmd, speed, sps))
        self.get_logger().info(
            f'command {cmd:.2f}: {dist:.2f} m in {secs:.1f} s = {speed:.3f} m/s '
            f'-> speed_per_stick {sps:.2f}')

    def step(self):
        s, t = self.state, self.now() - self.t_state

        if s == 'WAIT':
            self.send()
            missing = [n for n, ok in (('FCU', self.fcu.connected),
                                       ('vfr_hud', self.depth is not None),
                                       ('Gazebo pose /gz/poses', self.pos is not None)) if not ok]
            if not missing:
                self.depth_zero = None
                self.go('SET_MODE')
            elif t > 5.0:
                self.get_logger().warn(f'Waiting for: {", ".join(missing)}',
                                       throttle_duration_sec=5.0)

        elif s == 'SET_MODE':
            self.send()
            if self.fcu.mode == self.mode:
                self.go('ARM')
            else:
                self.request(self.mode_cli, SetMode.Request(custom_mode=self.mode))

        elif s == 'ARM':
            self.send()
            if self.fcu.armed:
                self.get_logger().info('Armed, diving')
                self.go('DIVE')
            else:
                self.request(self.arm_cli, CommandBool.Request(value=True))

        elif s == 'DIVE':
            self.send(z=-0.5)
            if self.depth >= self.target_depth - 0.08 or t > 15.0:
                self.turned = 0.0
                self.get_logger().info(f'Turning {self.face_turn:.0f} deg away from the gate')
                self.go('TURN')

        elif s == 'TURN':
            # ROS angular.z > 0 = CCW, so clockwise = negative
            left = self.face_turn - 15.0 - self.turned  # release early, yaw coasts
            t_msg = Twist()
            t_msg.linear.z = self.hold_z()
            t_msg.angular.z = -0.4 if left > 0 else 0.0
            self.pub.publish(t_msg)
            if left <= 0 or t > 20.0:
                self.go('REST')

        elif s == 'REST':
            self.send(z=self.hold_z())
            if t >= self.rest_time:
                if self.i >= len(self.commands):
                    self.go('SURFACE')
                else:
                    self.get_logger().info(f'Run {self.i + 1}: forward {self.commands[self.i]}')
                    self.start_pos = None
                    self.go('RUN')

        elif s == 'RUN':
            self.send(x=self.commands[self.i], z=self.hold_z())
            if self.start_pos is None and t >= self.accel_time:
                self.start_pos = self.pos
            if t >= self.run_time:
                self.finish_run()
                self.i += 1
                self.go('REST')

        elif s == 'SURFACE':
            self.send(z=0.6)
            if self.depth <= 0.15 or t > 15.0:
                self.report()
                self.go('DONE')

        elif s == 'DONE':
            self.send()
            if self.fcu.armed:
                self.request(self.arm_cli, CommandBool.Request(value=False))

    def report(self):
        if not self.results:
            return
        avg = sum(r[2] for r in self.results) / len(self.results)
        lines = '\n'.join(f'  command {c:.2f}: {v:.3f} m/s -> {k:.2f}' for c, v, k in self.results)
        self.get_logger().info(
            f'\n===== RESULT =====\n{lines}\n  speed_per_stick = {avg:.2f}\n'
            f'Use it:  ros2 launch rov_bringup sim_gate.launch.py speed_per_stick:={avg:.2f}\n'
            'If the per-command values differ a lot, speed is not proportional to the command:\n'
            'use the value measured at your pass_speed (default 0.5).')


def main():
    rclpy.init()
    node = CalibrateSpeed()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.send()  # leave the bridge with a zero command
    except ExternalShutdownException:
        pass  # context already gone, the bridge's own timeout stops the thrusters
    node.destroy_node()
    rclpy.try_shutdown()
