"""Basic mission: dive 1 m, hold, forward 8 s, turn 180 deg clockwise, back 8 s, surface.

Talks to ArduSub only through /cmd_vel (-> mavros_bridge) plus two MAVROS services
(set mode, arm). ArduSub runs in ALT_HOLD, so:
  - linear.z = 0     -> ArduSub holds the current depth by itself
  - angular.z = 0    -> ArduSub holds the current heading by itself
  - linear.z / angular.z != 0 -> climb/dive rate, yaw rate

Feedback: /mavros/vfr_hud (altitude = -depth from the depth sensor, heading in degrees).

Safety:
  - any phase that takes too long, or the whole mission passing mission_timeout -> SURFACE
  - FCU disarmed mid-run (kill switch / QGC) -> ABORTED, publish zero forever
  - Ctrl+C -> zero command is published before exit

Do NOT run teleop_twist_keyboard at the same time; both would publish /cmd_vel.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from mavros_msgs.msg import State, VfrHud
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

DT = 0.05  # 20 Hz, same rate as mavros_bridge


def clip(v, lim=1.0):
    return max(-lim, min(lim, v))


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


class MissionBasic(Node):
    def __init__(self):
        super().__init__('mission_basic')
        p = self.declare_parameter
        self.target_depth = p('target_depth', 1.0).value      # m
        self.depth_kp = p('depth_kp', 0.8).value               # correction while holding
        self.depth_deadband = p('depth_deadband', 0.08).value  # m, ALT_HOLD does the rest
        self.dive_speed = p('dive_speed', 0.5).value           # 0..1 stick
        self.hold_time = p('hold_time', 2.0).value             # s at depth before moving
        self.forward_time = p('forward_time', 8.0).value       # s per straight leg
        self.forward_speed = p('forward_speed', 0.5).value     # 0..1 stick
        self.turn_angle = p('turn_angle', 180.0).value         # deg, clockwise
        self.turn_speed = p('turn_speed', 0.4).value           # 0..1 stick
        self.turn_lead = p('turn_lead', 15.0).value            # deg: release early, yaw coasts
        self.settle_time = p('settle_time', 1.5).value         # s min still after the turn
        self.settle_timeout = p('settle_timeout', 4.0).value   # s max spent fixing heading
        self.heading_kp = p('heading_kp', 0.02).value          # stick per deg of error
        self.heading_tol = p('heading_tol', 3.0).value         # deg: good enough to go back
        self.surface_depth = p('surface_depth', 0.15).value    # m: counts as surfaced
        self.surface_speed = p('surface_speed', 0.6).value
        self.phase_timeout = p('phase_timeout', 15.0).value    # s max for dive/turn/surface
        self.mission_timeout = p('mission_timeout', 45.0).value
        self.start_delay = p('start_delay', 3.0).value         # s countdown before arming
        self.mode = p('mode', 'ALT_HOLD').value
        self.disarm_at_end = p('disarm_at_end', True).value

        self.fcu = State()
        self.depth = None      # m, positive down, zeroed at start
        self.depth_zero = None
        self.heading = None    # deg 0..360, clockwise
        self.turned = 0.0
        self.last_heading = None
        self.return_heading = None  # start heading + turn_angle

        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(VfrHud, '/mavros/vfr_hud', self.on_hud, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')

        self.state = 'WAIT_FCU'
        self.t_state = self.now()
        self.t_mission = None
        self.t_request = 0.0
        self.create_timer(DT, self.step)
        self.get_logger().info('Mission node up, waiting for FCU + depth sensor')

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def go(self, state):
        self.get_logger().info(
            f'[{self.mission_time():5.1f}s] {self.state} -> {state}  '
            f'(depth {self.depth if self.depth is None else round(self.depth, 2)} m, '
            f'heading {self.heading})')
        self.state = state
        self.t_state = self.now()
        self.t_request = 0.0
        if state == 'DONE':
            self.get_logger().info(f'Mission complete in {self.mission_time():.1f} s')

    def in_state(self):
        return self.now() - self.t_state

    def mission_time(self):
        return 0.0 if self.t_mission is None else self.now() - self.t_mission

    def send(self, x=0.0, z=0.0, yaw=0.0):
        t = Twist()
        t.linear.x = clip(x)
        t.linear.z = clip(z)
        t.angular.z = clip(yaw)
        self.pub.publish(t)

    def depth_hold_z(self):
        """Small up/down correction; inside the deadband leave it to ALT_HOLD."""
        err = self.depth - self.target_depth  # + = too deep
        if abs(err) < self.depth_deadband:
            return 0.0
        return clip(self.depth_kp * err, 0.4)

    def request(self, client, req, what):
        """Call a service at most once per second (non-blocking)."""
        if self.now() - self.t_request < 1.0:
            return
        self.t_request = self.now()
        if not client.service_is_ready():
            self.get_logger().warn(f'{what}: service not ready', throttle_duration_sec=2.0)
            return
        client.call_async(req)

    # ---------- callbacks ----------
    def on_state(self, msg):
        was_armed = self.fcu.armed
        self.fcu = msg
        if was_armed and not msg.armed and self.state in self.RUNNING:
            self.get_logger().error('FCU disarmed during mission (kill switch?) -> ABORTED')
            self.go('ABORTED')

    def on_hud(self, msg):
        raw = -float(msg.altitude)
        if self.depth_zero is None:
            self.depth_zero = raw
        self.depth = raw - self.depth_zero
        h = float(msg.heading)
        if self.last_heading is not None:
            self.turned += wrap180(h - self.last_heading)  # + = clockwise
        self.last_heading = h
        self.heading = h

    # ---------- state machine ----------
    RUNNING = ('DIVE', 'HOLD', 'FORWARD', 'TURN', 'SETTLE', 'BACK', 'SURFACE')

    def step(self):
        s, t = self.state, self.in_state()

        if s in self.RUNNING and s != 'SURFACE' and self.mission_time() > self.mission_timeout:
            self.get_logger().error('Mission timeout -> SURFACE')
            self.go('SURFACE')
            s, t = self.state, 0.0

        if s == 'WAIT_FCU':
            self.send()
            if self.fcu.connected and self.depth is not None:
                self.depth_zero = None  # re-zero depth at the surface right before starting
                self.go('COUNTDOWN')

        elif s == 'COUNTDOWN':
            self.send()
            left = self.start_delay - t
            self.get_logger().info(f'Starting in {math.ceil(max(left, 0))} s',
                                   throttle_duration_sec=1.0)
            if left <= 0:
                self.go('SET_MODE')

        elif s == 'SET_MODE':
            self.send()
            if self.fcu.mode == self.mode:
                self.go('ARM')
            else:
                self.request(self.mode_cli, SetMode.Request(custom_mode=self.mode), 'set_mode')
            if t > 10.0:
                self.get_logger().error(f'FCU refused mode {self.mode}')
                self.go('FAILED')

        elif s == 'ARM':
            self.send()
            if self.fcu.armed:
                self.t_mission = self.now()
                self.go('DIVE')
            else:
                self.request(self.arm_cli, CommandBool.Request(value=True), 'arm')
            if t > 10.0:
                self.get_logger().error('FCU refused to arm (check QGC messages)')
                self.go('FAILED')

        elif s == 'DIVE':
            self.send(z=-self.dive_speed)
            if self.depth >= self.target_depth - self.depth_deadband:
                self.go('HOLD')
            elif t > self.phase_timeout:
                self.get_logger().error('Could not reach depth -> SURFACE')
                self.go('SURFACE')

        elif s == 'HOLD':
            self.send(z=self.depth_hold_z())
            if t >= self.hold_time:
                self.go('FORWARD')

        elif s == 'FORWARD':
            self.send(x=self.forward_speed, z=self.depth_hold_z())
            if t >= self.forward_time:
                self.turned = 0.0
                self.return_heading = (self.heading + self.turn_angle) % 360.0
                self.go('TURN')

        elif s == 'TURN':
            # ROS angular.z > 0 is CCW, so clockwise = negative
            self.send(z=self.depth_hold_z(), yaw=-self.turn_speed)
            if self.turned >= self.turn_angle - self.turn_lead:
                self.go('SETTLE')
            elif t > self.phase_timeout:
                self.get_logger().error('Turn took too long -> SURFACE')
                self.go('SURFACE')

        elif s == 'SETTLE':
            # Fix the turn's over/undershoot: + err = need to go further clockwise
            err = wrap180(self.return_heading - self.heading)
            yaw = 0.0 if abs(err) < self.heading_tol / 2 else -clip(self.heading_kp * err, 0.3)
            self.send(z=self.depth_hold_z(), yaw=yaw)
            if (t >= self.settle_time and abs(err) <= self.heading_tol) or t > self.settle_timeout:
                self.get_logger().info(f'Turned {self.turned:.0f} deg, error {err:.0f} deg')
                self.go('BACK')

        elif s == 'BACK':
            self.send(x=self.forward_speed, z=self.depth_hold_z())
            if t >= self.forward_time:
                self.go('SURFACE')

        elif s == 'SURFACE':
            self.send(z=self.surface_speed)
            if self.depth <= self.surface_depth or t > self.phase_timeout:
                self.go('DONE')

        elif s == 'DONE':
            self.send()
            if self.disarm_at_end and self.fcu.armed:
                self.request(self.arm_cli, CommandBool.Request(value=False), 'disarm')

        else:  # ABORTED / FAILED: stay still
            self.send()


def main():
    rclpy.init()
    node = MissionBasic()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.send()  # leave the bridge with a zero command
    node.destroy_node()
    rclpy.try_shutdown()
