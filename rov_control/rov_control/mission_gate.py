"""Gate mission: dive, find the gate, go through it, turn 180 deg, come back through it, surface.

    WAIT_FCU -> COUNTDOWN -> SET_MODE -> ARM -> DIVE -> HOLD
      leg 'out':  SEARCH -> ALIGN <-> GO -> PASS -> TURN -> SETTLE
      leg 'back': SEARCH -> ALIGN <-> GO -> PASS -> HOME -> SURFACE -> DONE

Vision input: /front/gate/target (rov_interfaces/Target) from gate_detector (vision.launch.py)
  label 'gate'      -> both posts seen, cx = centre of the gap, size = gate width / image width,
                       skew = (left post height - right post height) / sum (+ = left post closer)
  label 'gate_post' -> only one post seen (usually because we are close)
  found = false     -> nothing seen

SEARCH    out leg: creep forward while sweeping heading +-search_sweep around the start heading.
          back leg: drive straight on the return heading (the gate is right behind us).
          Gate seen on detect_frames frames in a row -> ALIGN.
ALIGN     get on the gate's centre line before going through:
            sway left/right until the gap is in the middle of the image (|cx| < center_tol)
            yaw until both posts look equally tall (|skew| < skew_tol) = facing the gate square
          Only creeps forward while the gate is still far (size < near_size).
          Centred and square for align_hold seconds -> GO.
GO        drive forward, still trimming sway/yaw. Drifts off (|cx| > realign_tol) while not yet
          committed -> back to ALIGN.
          Commit to PASS when the gate fills commit_size of the image, or when it is lost after
          being at least near_size wide (posts left the camera's view = we are at the gate).
ALIGN/GO  gate lost while still far for lost_timeout -> back to SEARCH.
PASS      blind forward on the current heading (ALT_HOLD holds it) far enough to clear the gate
          and end pass_clearance past it. Distance to the gate at commit comes from its size in
          the image (gate_width + camera_hfov); time = distance / (speed_per_stick * pass_speed).
          Calibrate speed_per_stick once (m/s at full forward stick). pass_time > 0 overrides.
TURN/SETTLE  same 180 deg clockwise turn as mission_basic.
HOME      drive on for home_time after the second pass, then surface.

Fallback without vision (e.g. SITL has no camera): if the back-leg SEARCH sees nothing for as
long as the out leg took to drive, it skips to HOME. The out-leg SEARCH surfaces after
search_timeout.

Same safety as mission_basic: phase/mission timeouts -> SURFACE, FCU disarmed -> ABORTED,
Ctrl+C -> zero command.

No depth sensor (use_depth_sensor:=false): mode STABILIZE, dive by time, hold with
a fixed thrust, surface by time. Trim the robot slightly positively buoyant first.
    DIVE     z = -dive_speed for dive_time s
    hold     z = hold_thrust everywhere depth_hold_z() was used (tune until it stays level)
    SURFACE  z = +surface_speed for surface_time s
Heading still comes from vfr_hud (compass), so TURN/SETTLE/HOME work the same.
With a Bar30/Bar02 (use_depth_sensor:=true, the default): ALT_HOLD, dive until target_depth,
then hold it closed-loop. The robot has one, so this is the normal mode.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from mavros_msgs.msg import State, VfrHud
from mavros_msgs.srv import CommandBool, SetMode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from rov_interfaces.msg import Target

DT = 0.05  # 20 Hz, same rate as mavros_bridge


def clip(v, lim=1.0):
    return max(-lim, min(lim, v))


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def triangle(phase):
    """-1..+1 triangle wave, period 1, starts at 0 going up."""
    p = (phase + 0.25) % 1.0
    return 4.0 * p - 1.0 if p < 0.5 else 3.0 - 4.0 * p


class MissionGate(Node):
    RUNNING = ('DIVE', 'HOLD', 'SEARCH', 'ALIGN', 'GO', 'PASS', 'TURN', 'SETTLE', 'HOME',
               'SURFACE')

    def __init__(self):
        super().__init__('mission_gate')
        p = self.declare_parameter
        # depth
        self.target_depth = p('target_depth', 1.0).value      # m, set to the gate's mid height
        self.depth_kp = p('depth_kp', 0.8).value
        self.depth_deadband = p('depth_deadband', 0.08).value
        self.dive_speed = p('dive_speed', 0.5).value
        self.use_depth_sensor = bool(p('use_depth_sensor', True).value)
        self.dive_time = p('dive_time', 3.0).value             # s, no-sensor dive
        self.hold_thrust = p('hold_thrust', -0.1).value        # z while holding, no sensor
        self.hold_time = p('hold_time', 2.0).value
        # search
        self.search_speed = p('search_speed', 0.9).value      # forward creep while searching
        self.search_sweep = p('search_sweep', 40.0).value      # deg each side of start heading
        self.search_period = p('search_period', 16.0).value    # s for one full left-right sweep
        self.search_timeout = p('search_timeout', 40.0).value  # s, out leg: give up -> SURFACE
        self.detect_frames = int(p('detect_frames', 5).value)  # consecutive frames to trust it
        self.target_timeout = p('target_timeout', 0.5).value   # s, older target = not seen
        # align (centre on the gate) / go
        self.sway_kp = p('sway_kp', 0.8).value                 # sway stick per unit of cx
        self.sway_max = p('sway_max', 0.35).value
        self.center_tol = p('center_tol', 0.08).value          # |cx| below this = centred
        self.realign_tol = p('realign_tol', 0.25).value        # |cx| above this in GO -> ALIGN
        self.skew_kp = p('skew_kp', 2.5).value                 # yaw stick per unit of skew
        self.skew_tol = p('skew_tol', 0.03).value              # ~7 deg off square
        self.skew_filter = p('skew_filter', 0.2).value         # 0..1, low-pass on skew (noisy)
        self.align_hold = p('align_hold', 1.0).value           # s centred before GO
        self.align_creep = p('align_creep', 0.15).value        # forward while aligning far away
        self.align_timeout = p('align_timeout', 40.0).value    # s, then go anyway
        self.approach_speed = p('approach_speed', 0.9).value  # forward in GO
        self.near_size = p('near_size', 0.35).value            # gate this wide = close
        self.commit_size = p('commit_size', 0.6).value         # gate this wide = go through
        self.lost_timeout = p('lost_timeout', 3.0).value       # s lost while far -> SEARCH
        self.commit_lost_time = p('commit_lost_time', 0.5).value  # s lost while near -> PASS
        # pass
        self.gate_width = p('gate_width', 1.5).value           # m, outer width of the gate
        # deg, front camera horizontal FOV *in water*. Lens is 130 deg in air; a flat port
        # shrinks it: tan(h_w/2) = tan(h_air/2) / 1.33 -> ~116 deg. Dome port: keep 130.
        self.camera_hfov = p('camera_hfov', 116.0).value
        self.speed_per_stick = p('speed_per_stick', 0.6).value  # m/s at x = 1.0, CALIBRATE
        self.pass_clearance = p('pass_clearance', 2.0).value   # m past the gate before turning
        self.pass_time = p('pass_time', 0.0).value             # s, > 0 = fixed, skip the maths
        self.pass_speed = p('pass_speed', 0.9).value
        self.pass_duration = 0.0
        # turn
        self.turn_angle = p('turn_angle', 180.0).value
        self.turn_speed = p('turn_speed', 0.4).value
        self.turn_lead = p('turn_lead', 15.0).value
        self.settle_time = p('settle_time', 1.5).value
        self.settle_timeout = p('settle_timeout', 4.0).value
        self.heading_kp = p('heading_kp', 0.02).value
        self.heading_tol = p('heading_tol', 3.0).value
        # return
        self.back_search_margin = p('back_search_margin', 5.0).value  # s extra before HOME
        self.home_time = p('home_time', 6.0).value             # s after the second pass
        # end / safety
        self.surface_depth = p('surface_depth', 0.15).value
        self.surface_speed = p('surface_speed', 0.6).value
        self.surface_time = p('surface_time', 10.0).value      # s, no-sensor surface
        self.phase_timeout = p('phase_timeout', 15.0).value    # dive / turn / surface
        self.approach_timeout = p('approach_timeout', 60.0).value  # s in GO
        self.mission_timeout = p('mission_timeout', 150.0).value
        self.start_delay = p('start_delay', 3.0).value
        mode = str(p('mode', 'auto').value)
        if mode in ('', 'auto'):
            mode = 'ALT_HOLD' if self.use_depth_sensor else 'STABILIZE'
        self.mode = mode
        self.disarm_at_end = p('disarm_at_end', True).value
        target_topic = p('target_topic', '/front/gate/target').value

        self.fcu = State()
        self.depth = None
        self.depth_zero = None
        self.heading = None
        self.turned = 0.0
        self.last_heading = None
        self.return_heading = None
        self.search_heading = None  # heading the sweep is centred on

        self.target = Target()
        self.t_target = -1e9
        self.seen_count = 0         # consecutive frames with the gate
        self.t_last_seen = -1e9
        self.max_size = 0.0         # biggest gate seen during this approach
        self.skew = 0.0             # filtered skew
        self.t_centred = None       # when ALIGN became centred

        self.leg = 'out'
        self.out_drive_time = 0.0   # s spent driving forward on the out leg

        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(VfrHud, '/mavros/vfr_hud', self.on_hud, qos_profile_sensor_data)
        self.create_subscription(Target, target_topic, self.on_target, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')

        self.state = 'WAIT_FCU'
        self.t_state = self.now()
        self.t_mission = None
        self.t_request = 0.0
        self.create_timer(DT, self.step)
        self.get_logger().info(f'Gate mission up, gate target on {target_topic}')
        if self.use_depth_sensor:
            self.get_logger().info(f'Depth sensor: {self.mode}, target {self.target_depth} m')
        else:
            self.get_logger().warn(
                f'NO depth sensor: {self.mode}, dive {self.dive_time:.0f} s at '
                f'{self.dive_speed}, hold thrust {self.hold_thrust}, '
                f'surface {self.surface_time:.0f} s')

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def gate_distance(self, size):
        """Metres from the camera to the gate, from its width in the image."""
        return self.gate_width / (2.0 * math.tan(math.radians(self.camera_hfov) / 2.0)
                                  * max(size, 0.05))

    def go(self, state):
        if state == 'PASS':
            if self.pass_time > 0.0:
                self.pass_duration = self.pass_time
            else:
                d = self.gate_distance(self.max_size) + self.pass_clearance
                self.pass_duration = d / max(self.speed_per_stick * self.pass_speed, 0.05)
                self.get_logger().info(
                    f'Gate ~{self.gate_distance(self.max_size):.1f} m ahead, passing '
                    f'{d:.1f} m = {self.pass_duration:.1f} s')
        self.get_logger().info(
            f'[{self.mission_time():5.1f}s] ({self.leg}) {self.state} -> {state}  '
            f'(depth {self.depth_text()}, '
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

    def send(self, x=0.0, z=0.0, yaw=0.0, y=0.0):
        t = Twist()
        t.linear.x = clip(x)
        t.linear.y = clip(y)
        t.linear.z = clip(z)
        t.angular.z = clip(yaw)
        self.pub.publish(t)

    def depth_text(self):
        if not self.use_depth_sensor:
            return 'no sensor'
        return f'{self.depth if self.depth is None else round(self.depth, 2)} m'

    def depth_hold_z(self):
        if not self.use_depth_sensor:
            return self.hold_thrust
        err = self.depth - self.target_depth  # + = too deep
        if abs(err) < self.depth_deadband:
            return 0.0
        return clip(self.depth_kp * err, 0.4)

    def yaw_to(self, heading, lim=0.3):
        """Yaw stick to reach a compass heading. + err = need to go clockwise = ROS negative."""
        err = wrap180(heading - self.heading)
        if abs(err) < self.heading_tol / 2:
            return 0.0
        return -clip(self.heading_kp * err, lim)

    def request(self, client, req, what):
        if self.now() - self.t_request < 1.0:
            return
        self.t_request = self.now()
        if not client.service_is_ready():
            self.get_logger().warn(f'{what}: service not ready', throttle_duration_sec=2.0)
            return
        client.call_async(req)

    def gate_visible(self):
        """Fresh target with both posts in view."""
        return (self.now() - self.t_target < self.target_timeout
                and self.target.found and self.target.label == 'gate')

    def start_search(self):
        self.seen_count = 0
        self.search_heading = self.heading
        self.go('SEARCH')

    def start_align(self):
        self.max_size = self.target.size
        self.skew = self.target.skew
        self.t_centred = None
        self.go('ALIGN')

    def centre_cmd(self):
        """Sway + yaw that put us on the gate's centre line, facing it square."""
        # cx > 0 = gap right of image centre -> sway right = ROS linear.y negative
        y = -clip(self.sway_kp * self.target.cx, self.sway_max)
        # skew > 0 = left post closer = gate faces a bit to our left -> yaw left = ROS +
        yaw = 0.0 if abs(self.skew) < self.skew_tol / 2 else clip(self.skew_kp * self.skew, 0.25)
        return y, yaw

    def step_align_go(self, s, t):
        if not self.gate_visible():
            # Lost it (or only one post): hold still sideways, don't steer onto a post
            lost = self.now() - self.t_last_seen
            near = self.max_size >= self.near_size
            self.send(x=self.approach_speed if (s == 'GO' and near) else 0.0,
                      z=self.depth_hold_z())
            if s == 'GO' and near and lost > self.commit_lost_time:
                self.get_logger().info(f'Gate left the view at size {self.max_size:.2f}')
                self.go('PASS')
            elif lost > self.lost_timeout:
                self.get_logger().warn('Lost the gate -> SEARCH')
                self.start_search()
            return

        cx, size = self.target.cx, self.target.size
        self.max_size = max(self.max_size, size)
        y, yaw = self.centre_cmd()
        self.get_logger().info(f'{s}: cx {cx:+.2f} skew {self.skew:+.3f} size {size:.2f}',
                               throttle_duration_sec=1.0)

        if s == 'ALIGN':
            x = self.align_creep if size < self.near_size else 0.0
            self.send(x=x, y=y, z=self.depth_hold_z(), yaw=yaw)
            centred = abs(cx) < self.center_tol and abs(self.skew) < self.skew_tol
            if not centred:
                self.t_centred = None
            elif self.t_centred is None:
                self.t_centred = self.now()
            if self.t_centred is not None and self.now() - self.t_centred >= self.align_hold:
                self.get_logger().info(f'Centred on the gate (cx {cx:+.2f}) -> GO')
                self.go('GO')
            elif t > self.align_timeout:
                self.get_logger().warn('Could not centre in time, going anyway')
                self.go('GO')
        else:  # GO
            self.send(x=self.approach_speed, y=y, z=self.depth_hold_z(), yaw=yaw)
            if size >= self.commit_size:
                self.go('PASS')
            elif abs(cx) > self.realign_tol:
                self.get_logger().info(f'Off centre (cx {cx:+.2f}) -> ALIGN')
                self.t_centred = None
                self.go('ALIGN')
            elif t > self.approach_timeout:
                self.get_logger().error('Approach took too long -> SURFACE')
                self.go('SURFACE')

    def start_turn(self):
        self.turned = 0.0
        self.return_heading = (self.heading + self.turn_angle) % 360.0
        self.go('TURN')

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
            self.turned += wrap180(h - self.last_heading)
        self.last_heading = h
        self.heading = h

    def on_target(self, msg):
        self.target = msg
        self.t_target = self.now()
        if msg.found and msg.label == 'gate':
            self.seen_count += 1
            self.t_last_seen = self.t_target
            a = self.skew_filter
            self.skew = (1.0 - a) * self.skew + a * msg.skew
        else:
            self.seen_count = 0

    # ---------- state machine ----------
    def step(self):
        s, t = self.state, self.in_state()

        if s in self.RUNNING and s != 'SURFACE' and self.mission_time() > self.mission_timeout:
            self.get_logger().error('Mission timeout -> SURFACE')
            self.go('SURFACE')
            s, t = self.state, 0.0

        if s in ('SEARCH', 'ALIGN', 'GO', 'PASS') and self.leg == 'out':
            self.out_drive_time += DT

        if s == 'WAIT_FCU':
            self.send()
            if t > 5.0:
                self.get_logger().warn(
                    f'Still waiting: FCU connected={self.fcu.connected}, '
                    f'vfr_hud received={self.depth is not None} '
                    '(is SITL running and linked to Gazebo?)', throttle_duration_sec=5.0)
            if self.fcu.connected and self.depth is not None:
                self.depth_zero = None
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
            if not self.use_depth_sensor:
                if t >= self.dive_time:
                    self.go('HOLD')
            elif self.depth >= self.target_depth - self.depth_deadband:
                self.go('HOLD')
            elif t > self.phase_timeout:
                self.get_logger().error('Could not reach depth -> SURFACE')
                self.go('SURFACE')

        elif s == 'HOLD':
            self.send(z=self.depth_hold_z())
            if t >= self.hold_time:
                self.start_search()

        elif s == 'SEARCH':
            if self.leg == 'out':
                goal = (self.search_heading
                        + self.search_sweep * triangle(t / self.search_period)) % 360.0
            else:
                goal = self.return_heading
            self.send(x=self.search_speed if self.leg == 'out' else self.approach_speed,
                      z=self.depth_hold_z(), yaw=self.yaw_to(goal))
            if self.seen_count >= self.detect_frames:
                self.start_align()
            elif self.leg == 'out' and t > self.search_timeout:
                self.get_logger().error('Gate not found -> SURFACE')
                self.go('SURFACE')
            elif self.leg == 'back' and t > self.out_drive_time + self.back_search_margin:
                self.get_logger().warn('Gate not seen on the way back, driving home blind')
                self.go('HOME')

        elif s in ('ALIGN', 'GO'):
            self.step_align_go(s, t)

        elif s == 'PASS':
            self.send(x=self.pass_speed, z=self.depth_hold_z())
            if t >= self.pass_duration:
                if self.leg == 'out':
                    self.start_turn()
                else:
                    self.go('HOME')

        elif s == 'TURN':
            self.send(z=self.depth_hold_z(), yaw=-self.turn_speed)
            if self.turned >= self.turn_angle - self.turn_lead:
                self.go('SETTLE')
            elif t > self.phase_timeout:
                self.get_logger().error('Turn took too long -> SURFACE')
                self.go('SURFACE')

        elif s == 'SETTLE':
            err = wrap180(self.return_heading - self.heading)
            self.send(z=self.depth_hold_z(), yaw=self.yaw_to(self.return_heading))
            if (t >= self.settle_time and abs(err) <= self.heading_tol) or t > self.settle_timeout:
                self.get_logger().info(f'Turned {self.turned:.0f} deg, error {err:.0f} deg')
                self.leg = 'back'
                self.seen_count = 0
                self.go('SEARCH')

        elif s == 'HOME':
            self.send(x=self.pass_speed, z=self.depth_hold_z(),
                      yaw=self.yaw_to(self.return_heading))
            if t >= self.home_time:
                self.go('SURFACE')

        elif s == 'SURFACE':
            self.send(z=self.surface_speed)
            if not self.use_depth_sensor:
                done = t >= self.surface_time
            else:
                done = self.depth <= self.surface_depth or t > self.phase_timeout
            if done:
                self.go('DONE')

        elif s == 'DONE':
            self.send()
            if self.disarm_at_end and self.fcu.armed:
                self.request(self.arm_cli, CommandBool.Request(value=False), 'disarm')

        else:  # ABORTED / FAILED
            self.send()


def main():
    rclpy.init()
    node = MissionGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.send()  # leave the bridge with a zero command
    except ExternalShutdownException:
        pass  # context already gone, the bridge's own timeout stops the thrusters
    node.destroy_node()
    rclpy.try_shutdown()
