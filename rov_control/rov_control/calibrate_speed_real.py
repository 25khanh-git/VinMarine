"""Measure speed_per_stick on the REAL robot, with a tape measure (no Gazebo pose available).

Two straight runs at the same command, a short one and a long one. Between runs the robot stops
and holds still for mark_time seconds so someone on the pool deck can mark its position.

    START --(short_time s)--> A --(long_time s)--> B

    d1 = START -> A,   d2 = A -> B
    speed           = (d2 - d1) / (long_time - short_time)
    speed_per_stick = speed / command

Using the difference cancels the speeding-up at the start of a run and the coasting after it,
which a single run would count wrongly.

    ros2 launch rov_bringup calibrate_speed_real.launch.py fcu_url:=/dev/ttyACM0:115200
    ... command:=0.5 short_time:=5.0 long_time:=10.0

Needs a clear straight line in the pool, about (short_time + long_time) * 1 m/s at command 1.0.
Kill switch / QGC disarm stops everything (ABORTED).

No depth sensor (use_depth_sensor:=false, the default): mode STABILIZE, dive by time, hold with
a fixed thrust, surface by time. Trim the robot slightly positively buoyant first.
    DIVE     z = -dive_speed for dive_time s
    hold     z = hold_thrust (small, negative = down; tune until the robot stays level)
    SURFACE  z = +surface_speed for surface_time s
With a Bar30/Bar02: use_depth_sensor:=true -> ALT_HOLD and closed-loop depth as before.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from mavros_msgs.msg import State, VfrHud
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

DT = 0.05


def clip(v, lim=1.0):
    return max(-lim, min(lim, v))


class CalibrateSpeedReal(Node):
    RUNNING = ('DIVE', 'MARK_START', 'RUN_SHORT', 'MARK_A', 'RUN_LONG', 'MARK_B', 'SURFACE')

    def __init__(self):
        super().__init__('calibrate_speed_real')
        p = self.declare_parameter
        self.command = float(p('command', 0.9).value)
        self.short_time = float(p('short_time', 4.0).value)
        self.long_time = float(p('long_time', 8.0).value)
        self.mark_time = float(p('mark_time', 20.0).value)    # s still, to mark the position
        self.target_depth = float(p('target_depth', 0.5).value)  # shallow = easy to see
        self.start_delay = float(p('start_delay', 20.0).value)
        self.use_depth_sensor = bool(p('use_depth_sensor', False).value)
        self.dive_speed = float(p('dive_speed', 0.5).value)
        self.dive_time = float(p('dive_time', 3.0).value)        # s, no-sensor dive
        self.hold_thrust = float(p('hold_thrust', -0.1).value)   # z while holding, no sensor
        self.surface_speed = float(p('surface_speed', 0.6).value)
        self.surface_time = float(p('surface_time', 10.0).value)  # s, no-sensor surface
        mode = str(p('mode', 'auto').value)
        if mode in ('', 'auto'):
            mode = 'ALT_HOLD' if self.use_depth_sensor else 'STABILIZE'
        self.mode = mode

        self.fcu = State()
        self.depth = None
        self.depth_zero = None

        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(VfrHud, '/mavros/vfr_hud', self.on_hud, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')

        self.state = 'WAIT'
        self.t_state = self.now()
        self.t_request = 0.0
        self.create_timer(DT, self.step)
        self.say(f'Real speed calibration: command {self.command}, runs of '
                 f'{self.short_time:.0f} s and {self.long_time:.0f} s, '
                 f'{self.mark_time:.0f} s to mark each position')
        if self.use_depth_sensor:
            self.say(f'Depth sensor: {self.mode}, target depth {self.target_depth} m')
        else:
            self.say(f'NO depth sensor: {self.mode}, dive {self.dive_time:.0f} s at '
                     f'{self.dive_speed}, hold thrust {self.hold_thrust}, '
                     f'surface {self.surface_time:.0f} s')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def say(self, text):
        self.get_logger().info(text)

    def go(self, state):
        self.state = state
        self.t_state = self.now()
        self.t_request = 0.0

    def send(self, x=0.0, z=0.0):
        t = Twist()
        t.linear.x, t.linear.z = clip(x), clip(z)
        self.pub.publish(t)

    def hold_z(self):
        if not self.use_depth_sensor:
            return self.hold_thrust
        err = self.depth - self.target_depth
        return 0.0 if abs(err) < 0.08 else clip(0.8 * err, 0.4)

    def request(self, client, req):
        if self.now() - self.t_request < 1.0 or not client.service_is_ready():
            return
        self.t_request = self.now()
        client.call_async(req)

    def on_state(self, msg):
        was_armed = self.fcu.armed
        self.fcu = msg
        if was_armed and not msg.armed and self.state in self.RUNNING:
            self.get_logger().error('Disarmed (kill switch?) -> ABORTED')
            self.go('ABORTED')

    def on_hud(self, msg):
        raw = -float(msg.altitude)
        if self.depth_zero is None:
            self.depth_zero = raw
        self.depth = raw - self.depth_zero

    def mark(self, t, label, next_state, next_text):
        self.send(z=self.hold_z())
        left = self.mark_time - t
        self.get_logger().warn(f'>>> MARK POSITION {label} NOW ({math.ceil(max(left, 0))} s left)',
                               throttle_duration_sec=4.0)
        if left <= 0:
            if next_text:
                self.say(next_text)
            self.go(next_state)

    def step(self):
        s, t = self.state, self.now() - self.t_state

        if s == 'WAIT':
            self.send()
            if self.fcu.connected and self.depth is not None:
                self.depth_zero = None  # zero depth at the surface
                self.go('COUNTDOWN')
            elif t > 5.0:
                self.get_logger().warn(f'Waiting: FCU connected={self.fcu.connected}, '
                                       f'vfr_hud={self.depth is not None}',
                                       throttle_duration_sec=5.0)

        elif s == 'COUNTDOWN':
            self.send()
            left = self.start_delay - t
            self.say_throttled(f'Arming in {math.ceil(max(left, 0))} s - point the robot '
                               'along the clear lane and step back')
            if left <= 0:
                self.go('SET_MODE')

        elif s == 'SET_MODE':
            self.send()
            if self.fcu.mode == self.mode:
                self.go('ARM')
            else:
                self.request(self.mode_cli, SetMode.Request(custom_mode=self.mode))
            if t > 10.0:
                self.get_logger().error(f'FCU refused mode {self.mode}')
                self.go('FAILED')

        elif s == 'ARM':
            self.send()
            if self.fcu.armed:
                self.say('Armed, diving')
                self.go('DIVE')
            else:
                self.request(self.arm_cli, CommandBool.Request(value=True))
            if t > 10.0:
                self.get_logger().error('FCU refused to arm')
                self.go('FAILED')

        elif s == 'DIVE':
            self.send(z=-self.dive_speed)
            if self.use_depth_sensor:
                done = self.depth >= self.target_depth - 0.08 or t > 15.0
            else:
                done = t >= self.dive_time
            if done:
                self.go('MARK_START')

        elif s == 'MARK_START':
            self.mark(t, 'START', 'RUN_SHORT',
                      f'Run 1: forward {self.command} for {self.short_time:.0f} s')

        elif s == 'RUN_SHORT':
            self.send(x=self.command, z=self.hold_z())
            if t >= self.short_time:
                self.say('Stopped, waiting for it to stop drifting')
                self.go('MARK_A')

        elif s == 'MARK_A':
            self.mark(t, 'A', 'RUN_LONG',
                      f'Run 2: forward {self.command} for {self.long_time:.0f} s')

        elif s == 'RUN_LONG':
            self.send(x=self.command, z=self.hold_z())
            if t >= self.long_time:
                self.say('Stopped, waiting for it to stop drifting')
                self.go('MARK_B')

        elif s == 'MARK_B':
            self.mark(t, 'B', 'SURFACE', 'Surfacing')

        elif s == 'SURFACE':
            self.send(z=self.surface_speed)
            if self.use_depth_sensor:
                done = self.depth <= 0.15 or t > 15.0
            else:
                done = t >= self.surface_time
            if done:
                self.report()
                self.go('DONE')

        elif s == 'DONE':
            self.send()
            if self.fcu.armed:
                self.request(self.arm_cli, CommandBool.Request(value=False))

        else:  # ABORTED / FAILED
            self.send()

    def say_throttled(self, text):
        self.get_logger().info(text, throttle_duration_sec=2.0)

    def report(self):
        dt = self.long_time - self.short_time
        self.say(
            '\n===== NOW MEASURE =====\n'
            '  d1 = distance START -> A   (metres)\n'
            '  d2 = distance A -> B       (metres)\n'
            f'  speed           = (d2 - d1) / {dt:.0f}\n'
            f'  speed_per_stick = speed / {self.command}\n'
            'Or let the computer do it:\n'
            f'  ros2 run rov_control speed_from_marks <d1> <d2> {self.short_time} '
            f'{self.long_time} {self.command}')


def speed_from_marks():
    """ros2 run rov_control speed_from_marks d1 d2 [short_time long_time command]."""
    import sys
    a = [float(v) for v in sys.argv[1:]]
    if len(a) < 2:
        print('usage: speed_from_marks d1 d2 [short_time=4 long_time=8 command=1.0]')
        return
    d1, d2 = a[0], a[1]
    short, long_, cmd = (a[2:5] + [4.0, 8.0, 1.0][len(a) - 2:])[:3]
    speed = (d2 - d1) / (long_ - short)
    print(f'speed at command {cmd}: {speed:.3f} m/s')
    print(f'speed_per_stick = {speed / cmd:.2f}')
    if d2 <= d1:
        print('WARNING: d2 should be bigger than d1 - check the marks / that it went straight')


def main():
    rclpy.init()
    node = CalibrateSpeedReal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.send()
    except ExternalShutdownException:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
