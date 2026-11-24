# VinMarine ROV

ROS 2 software for the VinMarine underwater robot, built for SAUVC-style tasks: pass through
a gate, hit a coloured flare, drop into a drum.

The robot runs ArduSub on a Pixhawk. An Orange Pi 5 (RK3588) runs ROS 2 Jazzy, the cameras and
the YOLO model on its NPU. Our nodes decide what to do and send joystick-style commands to
ArduSub through MAVROS. ArduSub handles the motor mixing, depth hold and heading hold.

**Status:** the gate mission (`mission_gate`) works end to end in Gazebo. The flare and drum
detectors publish targets, but no mission uses them yet.

---

## Contents

1. [How the system fits together](#1-how-the-system-fits-together)
2. [Repository layout](#2-repository-layout)
3. [How to read the code](#3-how-to-read-the-code)
4. [Install and build](#4-install-and-build)
5. [Run in simulation (laptop)](#5-run-in-simulation-laptop)
6. [Run on the real robot](#6-run-on-the-real-robot)
7. [Testing before the pool](#7-testing-before-the-pool)
8. [Tuning the gate mission](#8-tuning-the-gate-mission)
9. [Topics and messages](#9-topics-and-messages)
10. [Safety behaviour](#10-safety-behaviour)
11. [Troubleshooting](#11-troubleshooting)

---

## 1. How the system fits together

```
 camera_node ──image_raw──▶ yolo_detector ──detections──▶ gate_detector ──gate/target──┐
 (USB cam / video / image)   (YOLO11n on NPU)              pole_detector  ──pole/target  │
                                                           bucket_detector──bucket/target│
                                                                                         ▼
                        /mavros/state, /mavros/vfr_hud (depth, heading) ──────▶  mission_gate
                                                                                 (state machine)
                                                                                         │ /cmd_vel
                                                                                         ▼
 Pixhawk / ArduSub ◀── MAVLink MANUAL_CONTROL ◀── MAVROS ◀── /mavros/manual_control ◀─ mavros_bridge
 (ALT_HOLD: holds depth + heading, mixes 8 thrusters)
```

Three ideas run through the whole design:

- **`/cmd_vel` acts as a virtual joystick.** Each axis goes from -1 to +1: `linear.x` forward,
  `linear.y` left, `linear.z` up, `angular.z` turn counter-clockwise. `mavros_bridge` turns it
  into ArduSub's `MANUAL_CONTROL` at 20 Hz. Anything that can publish a `Twist` can drive the
  robot: missions, `teleop_twist_keyboard`, or `ros2 topic pub`.
- **ArduSub does the low-level control.** In `ALT_HOLD`, a zero on `z` or yaw means "hold the
  current depth/heading". Missions only send rates and small corrections.
- **Vision is a chain of small nodes.** The camera publishes frames, YOLO finds every object,
  and each task detector picks one `Target` (`cx`, `cy`, `size`, `skew`). The mission only
  reads `Target`. In simulation, `fake_gate_camera` stands in for the camera and YOLO, and
  everything after it is the same code that runs on the robot.

## 2. Repository layout

This folder is the `src/` of a colcon workspace (`~/ros2_ws/src`).

| Package / folder | What it contains |
|---|---|
| `rov_interfaces/` | Custom messages: `Detection`, `DetectionArray`, `Target` (CMake package) |
| `rov_sensors/` | Camera, YOLO, task detectors, the fake gate camera for simulation, the `.rknn` model |
| `rov_control/` | `mavros_bridge`, the missions, the speed calibration |
| `rov_bringup/` | Launch files, Gazebo world (`rov_pool.sdf`) and robot model |
| `rov_hardware/` | `fake_thrusters`: early prototype, not used by any launch file |
| `tools/` | Simulation start scripts, Gazebo installer, robot model generator |

Nodes by package:

| Executable | Package | Purpose |
|---|---|---|
| `camera_node` | rov_sensors | Publishes `image_raw` from a USB camera, video file or single image |
| `yolo_detector` | rov_sensors | YOLO11n (RKNN on the NPU or ONNX on a laptop) → `detections` |
| `gate_detector` | rov_sensors | Two gate posts → one `gate` target, with `skew` (are we facing it square?) |
| `pole_detector` | rov_sensors | Picks the flare to hit (`target_classes` sets colour and priority) |
| `bucket_detector` | rov_sensors | Picks the drum to drop into (down camera) |
| `fake_gate_camera` | rov_sensors | Simulation only: projects the Gazebo gate into fake detections |
| `mavros_bridge` | rov_control | `/cmd_vel` → `/mavros/manual_control/send`, stops if commands go stale |
| `mission_basic` | rov_control | Dive, forward 8 s, turn 180°, back 8 s, surface (no vision) |
| `mission_gate` | rov_control | Find the gate, go through, turn, come back through, surface |
| `calibrate_speed` | rov_control | Simulation only: measures `speed_per_stick` from Gazebo's true pose |
| `calibrate_speed_real.py` | rov_control | Real robot: measures `speed_per_stick` with a tape measure. Work in progress: no entry point or launch file yet |
| `thruster_mixer` | rov_control | Early prototype of our own mixer; ArduSub does this now |

Launch files (`rov_bringup/launch/`):

| Launch file | Use it for |
|---|---|
| `mission_gate.launch.py` | **Main run on the robot:** MAVROS, vision, bridge and gate mission |
| `mission.launch.py` | MAVROS, bridge and `mission_basic` |
| `vision.launch.py` | Front (and optionally down) camera, YOLO and task detectors |
| `sim.launch.py` | MAVROS (SITL on UDP 14551) and bridge only, for teleop |
| `sim_gate.launch.py` | Gate mission in Gazebo with the fake camera |
| `calibrate_speed.launch.py` | Measure `speed_per_stick` in Gazebo |

## 3. How to read the code

Read in this order. Every node starts with a docstring that explains what it does and how to
run it. Read that first.

1. **`rov_interfaces/msg/Target.msg`.** The contract between vision and missions. Learn what
   `cx`, `size` and `skew` mean.
2. **`rov_control/rov_control/mavros_bridge.py`** (about 40 lines). How `/cmd_vel` becomes
   ArduSub stick input, the sign conventions, and the 0.5 s failsafe.
3. **`rov_control/rov_control/mission_basic.py`.** The simplest mission. It shows the pattern
   every mission follows: a state machine run by a 20 Hz timer (`step()`), with states
   `WAIT_FCU → COUNTDOWN → SET_MODE → ARM → … → SURFACE → DONE`, depth from `vfr_hud`, and
   timeouts that end in `SURFACE`.
4. **`rov_control/rov_control/mission_gate.py`.** Same pattern, with vision added. The
   docstring at the top describes every state. Parameters are grouped by phase in
   `__init__`, and `step()` has one `elif` per state.
5. **`rov_sensors/rov_sensors/gate_detector.py`** and **`target_utils.py`.** How detections
   become a `Target`.
6. **`rov_sensors/rov_sensors/yolo_detector.py`** and **`rknn_contract.py`.** Model loading,
   SHA check, letterboxing and output decoding. You only need these when the model changes.
7. **`rov_bringup/launch/mission_gate.launch.py`.** How it is all started. The `TUNABLE` list
   is every parameter you can change from the command line.

Conventions used everywhere:

- Image coordinates: `cx`/`cy` go from -1 (left/top) to +1 (right/bottom), 0 is the centre.
- `depth` is in metres, positive downward, **zeroed when the mission starts** (see §10).
- Heading is in degrees from `vfr_hud`. "Clockwise" turns mean negative `angular.z`.
- Every mission parameter is a ROS parameter. Change it from the launch command, not in code.

## 4. Install and build

### Laptop (Ubuntu 24.04 / WSL2, ROS 2 Jazzy)

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-mavros ros-jazzy-mavros-extras \
    ros-jazzy-cv-bridge ros-jazzy-teleop-twist-keyboard python3-opencv
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh   # MAVROS needs this once
pip install onnxruntime   # only to run YOLO on the laptop
```

Simulation also needs these in your home folder (the scripts expect these paths):

- `~/ardupilot` (ArduSub SITL) and its Python venv `~/venv-ardupilot`
- `~/ardupilot_gazebo` (built plugin) and `~/bluerov2_gz` (models)
- Gazebo Harmonic: `sudo bash ~/ros2_ws/src/tools/install_gazebo.sh`

### Orange Pi 5 (robot)

The same ROS 2 Jazzy and MAVROS packages as above, plus `rknn-toolkit-lite2` (provides
`rknnlite`; the model was converted with toolkit 2.3.2). Add your user to the `dialout` group
so it can open the Pixhawk's USB port:

```bash
sudo usermod -aG dialout $USER   # log out and in again
```

### Build

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash        # in every new terminal
```

Build on the machine that runs the code. Never copy `build/` or `install/` from the laptop
(x86_64) to the Pi (ARM).

## 5. Run in simulation (laptop)

All-in-one scripts open a tmux window with Gazebo, SITL, MAVROS and the chosen task:

```bash
~/ros2_ws/src/tools/start_gazebo_sim.sh            # drive with the keyboard (teleop)
~/ros2_ws/src/tools/start_gazebo_sim.sh mission    # mission_basic
~/ros2_ws/src/tools/start_gazebo_sim.sh gate       # mission_gate with the fake camera
~/ros2_ws/src/tools/start_gazebo_sim.sh calibrate  # prints speed_per_stick at the end
~/ros2_ws/src/tools/start_sim.sh                   # SITL only (no Gazebo), teleop
```

- On WSL, if the Gazebo window is black or crashes: `GZ_RENDER=ogre start_gazebo_sim.sh gate`.
- In teleop mode, the arm command is already typed in the bottom-left pane. Press Enter to arm.
- To quit, close everything with `tmux kill-session -t rov_gz` (or `rov_sim`).

Run the steps yourself, with Gazebo and SITL already running:

```bash
ros2 launch rov_bringup sim_gate.launch.py                    # full gate mission
ros2 launch rov_bringup sim_gate.launch.py mission:=false     # perception only, drive by hand
ros2 launch rov_bringup sim_gate.launch.py dropout:=0.3 max_range:=5.0   # harder camera
```

Test vision on the laptop with a pool video (needs the RKOPT `.onnx` the `.rknn` was built
from):

```bash
ros2 launch rov_bringup vision.launch.py backend:=onnx model_path:=/path/model.onnx \
    front_source:=~/pool.mp4 use_down:=false debug:=true
# view /front/detections/image in rqt_image_view
```

To change the simulated robot, edit `ROBOT` in `tools/gen_rov_model.py`, run it, then
`colcon build --packages-select rov_bringup`.

## 6. Run on the real robot

### Copy the code to the Pi and build it

```bash
# on the laptop
rsync -av --delete --exclude '__pycache__' ~/ros2_ws/src/ <user>@<pi-ip>:~/ros2_ws/src/
# on the Pi
cd ~/ros2_ws && colcon build && source install/setup.bash
```

### Start a mission

**Always start it inside `tmux`.** Wi-Fi doesn't work underwater. If the mission runs in a
plain SSH session and the connection drops, the mission stops with it.

```bash
tmux new -s rov
ros2 launch rov_bringup mission_gate.launch.py fcu_url:=/dev/ttyACM0:115200 front_source:=0
# qualification gate:
ros2 launch rov_bringup mission_gate.launch.py fcu_url:=/dev/ttyACM0:115200 \
    post_class:=qualification_gate_post
```

Detach with `Ctrl-b d` and re-attach with `tmux attach -t rov`.

What happens after launch: MAVROS and vision start. The mission node starts 5 s later and
waits for the Pixhawk. It then counts down `start_delay` (3 s), sets `ALT_HOLD`, **arms**, and
dives. **Hands off the robot once you press Enter.**

Other useful commands on the robot:

```bash
ros2 launch rov_bringup vision.launch.py front_source:=0 down_source:=2 debug:=true
ros2 launch rov_bringup mission.launch.py fcu_url:=/dev/ttyACM0:115200   # no-vision mission
ros2 bag record /cmd_vel /mavros/state /mavros/vfr_hud /front/gate/target   # log every run
```

## 7. Testing before the pool

Do these in order and only move on when a step passes. Full detail and commands for each step:

1. **Simulation:** `start_gazebo_sim.sh gate` reaches `DONE`.
2. **Vision only on the Pi:** `vision.launch.py debug:=true`. `ros2 topic hz /front/image_raw`
   is close to 15. `/front/gate/target` shows `found: true` with a gate photo in view.
3. **Pixhawk link:** `/mavros/state` shows `connected: true`. `/mavros/vfr_hud` heading follows
   the robot when you turn it by hand.
4. **Thruster directions** (robot clamped, short pulses): arm in MANUAL from QGroundControl,
   then `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"` and the
   same for `y`, `z` and `angular.z`. Fix wrong directions in ArduSub's motor setup, not in the
   bridge. Stop publishing and check the thrusters stop within 0.5 s.
5. **Full mission on the stand:** add `target_depth:=0.0 mission_timeout:=40.0
   search_timeout:=15.0`. On land, depth never increases, so without `target_depth:=0.0`
   the robot sits in `DIVE` with thrusters running for 15 s. Check the state transitions in
   the log, then **disarm mid-run** and check you see `ABORTED`.
6. **Leak test:** vacuum test the hull, then submerge it unpowered for 10–15 min.
7. **Water, manual control:** tethered, drive in MANUAL then ALT_HOLD with a joystick.
8. **Water, short mission:** `target_depth:=0.5 mission_timeout:=60.0`, safety line on, one
   person on the kill switch. Then increase depth and timeouts **one change per run**.

## 8. Tuning the gate mission

Every name in `TUNABLE` in `mission_gate.launch.py` can be set on the command line, for
example `target_depth:=1.2 speed_per_stick:=0.4`. The others (such as `dive_speed`,
`gate_width`) are node parameters with defaults in `mission_gate.py`.

| Parameter | Default | Meaning |
|---|---|---|
| `use_depth_sensor` | true | `true`: ALT_HOLD, dive to `target_depth` and hold it. `false`: timed dive (see below) |
| `target_depth` | 1.0 m | Depth to run at. Set it to the gate's mid-height |
| `dive_speed` / `surface_speed` | 0.5 / 0.6 | Down / up stick while diving / surfacing |
| `search_speed` | 0.9 | Forward speed while sweeping for the gate |
| `search_timeout` | 40 s | Out leg: give up and surface if the gate isn't found |
| `sway_kp` / `sway_max` | 0.8 / 0.35 | Sideways correction per unit of `cx`, and its limit |
| `center_tol` | 0.08 | `|cx|` below this counts as centred |
| `skew_kp` | 2.5 | Yaw correction per unit of `skew` (turning square to the gate) |
| `align_hold` | 1.0 s | How long to stay centred and square before going |
| `approach_speed` | 0.9 | Forward speed in `GO` |
| `near_size` / `commit_size` | 0.35 / 0.6 | Gate width (fraction of image) for "close" / "go through now" |
| `speed_per_stick` | 0.6 m/s | Speed at full forward stick. **Calibrate on the real robot** |
| `camera_hfov` | 116° | Front camera horizontal FOV **in water** (130° lens in air, flat port). Used to estimate the distance to the gate |
| `pass_clearance` | 2.0 m | How far past the gate to go before turning |
| `pass_time` | 0 | If > 0, a fixed pass time in seconds, replacing the distance calculation |
| `pass_speed` / `turn_speed` | 0.9 / 0.4 | Forward speed while passing, yaw rate while turning |
| `turn_lead` | 15° | Stop turning this early (the robot keeps turning a little after) |
| `home_time` | 6 s | Drive on after the second pass, then surface |
| `mission_timeout` | 150 s | Hard limit for the whole run, then surface |
| `start_delay` | 3 s | Countdown before arming |

`speed_per_stick` sets how far the robot travels "blind" through the gate. The Gazebo value
(0.46 at command 0.9) comes from `calibrate_speed`. Speed isn't proportional to the command,
so measure it at the `pass_speed` you use. For the real robot, time a straight run at a known
command in the pool and use `speed / command`.

### Depth: how deep it goes

With the depth sensor (default), depth is set **only** by `target_depth`, in metres below the
point where the mission started. The robot dives until it reaches that depth, then ArduSub holds
it. Too deep or too shallow? Change `target_depth`, for example `target_depth:=0.8`. Pick the
depth that puts the robot's centre at the gate's mid-height. In the simulated pool that's 1.0 m
(tested: it holds 1.00–1.02 m for the whole run).

Fallback if the depth sensor fails (`use_depth_sensor:=false`): the mission runs in STABILIZE
and can't measure depth. It dives at `dive_speed` for `dive_time` s (3.0), holds with a constant
`hold_thrust` (-0.1, negative = down) for the rest of the run, and surfaces for `surface_time`
s (10). The hold thrust pushes the whole time, so if it is more than the robot's buoyancy, **the
robot keeps sinking after the dive**. Trim the robot slightly positively buoyant, then tune
`hold_thrust` toward 0 until it stays level, before shortening `dive_time`.

## 9. Topics and messages

| Topic | Type | From → to |
|---|---|---|
| `/front/image_raw`, `/down/image_raw` | `sensor_msgs/Image` | camera_node → yolo_detector |
| `/front/detections`, `/down/detections` | `rov_interfaces/DetectionArray` | yolo_detector → task detectors |
| `/front/detections/image` | `sensor_msgs/Image` | annotated boxes, only with `debug:=true` |
| `/front/gate/target` | `rov_interfaces/Target` | gate_detector → mission_gate |
| `/front/pole/target` | `rov_interfaces/Target` | pole_detector → (no mission yet) |
| `/down/bucket/target` | `rov_interfaces/Target` | bucket_detector → (no mission yet) |
| `/cmd_vel` | `geometry_msgs/Twist` | mission or teleop → mavros_bridge |
| `/mavros/manual_control/send` | `mavros_msgs/ManualControl` | mavros_bridge → ArduSub |
| `/mavros/state`, `/mavros/vfr_hud` | MAVROS | ArduSub → missions (armed/mode, depth/heading) |

`Target` fields: `found`, `label` (`gate`, `gate_post` when only one post is visible, or a
class name), `cx`, `cy`, `size` (box width / image width; bigger means closer), `confidence`,
and `skew` (gate only: 0 = facing it square, + = left post closer).

The model (`rov_sensors/models/`, YOLO11n, 640×640, RK3588) knows 8 classes:
`navigation_gate_post`, `orange_flare`, `red_flare`, `yellow_flare`, `blue_flare`,
`blue_drum`, `red_drum`, `qualification_gate_post`. `MODEL_MANIFEST.json` holds the class
list, thresholds and SHA256. `yolo_detector` refuses a `.rknn` whose hash doesn't match.

## 10. Safety behaviour

| Event | What the software does |
|---|---|
| `/cmd_vel` silent for 0.5 s | `mavros_bridge` sends neutral sticks |
| A phase takes too long (dive, turn, approach…) | Mission goes to `SURFACE` |
| Whole run exceeds `mission_timeout` | Mission goes to `SURFACE` |
| Gate not found on the out leg | Mission goes to `SURFACE` after `search_timeout` |
| Pixhawk disarmed during a run (kill switch / QGC) | Mission goes to `ABORTED` and sends zeros |
| Mission reaches `DONE` | Robot disarms itself (`disarm_at_end`) |
| Ctrl-C | Sends one zero command. **Does not disarm** |

Important:

- **Ctrl-C is not a stop button.** In `ALT_HOLD` the Pixhawk keeps running the thrusters to
  hold depth. To stop the robot, **disarm** from QGroundControl, the joystick or a physical
  kill switch.
- **Depth is zeroed at startup.** The first barometer reading after the Pixhawk connects
  becomes 0 m. Always start with the robot floating at the surface.
- **Only one source on `/cmd_vel`.** Don't run teleop while a mission is running.

## 11. Troubleshooting

| Symptom | Likely cause |
|---|---|
| `Still waiting: FCU connected=False` | Wrong `fcu_url`, USB cable, or no `dialout` permission |
| `vfr_hud received=False` | MAVROS connected but no stream yet; in SITL check that Gazebo is linked |
| `FCU refused mode ALT_HOLD` | ArduSub can't see a working external depth sensor (e.g. Bar30). The Pixhawk's built-in barometer doesn't count. Check the I2C cable and connector, then `BARO_PROBE_EXT` / `BARO_EXT_BUS`, and reboot the Pixhawk. QGroundControl will show a depth sensor error |
| `FCU refused to arm` | Arming checks failed. Read the messages in QGroundControl |
| `Could not reach depth -> SURFACE` | On land: expected (use `target_depth:=0.0`). In water: not enough down thrust or buoyancy too high |
| `RKNNLite could not load the model` / SHA mismatch | Wrong or corrupted `.rknn`, or `rknnlite` not installed |
| Gazebo window black on WSL | `GZ_RENDER=ogre` |
| Robot turns or slides the wrong way | Check the sign conventions in `mavros_bridge.py`, then ArduSub motor directions |
