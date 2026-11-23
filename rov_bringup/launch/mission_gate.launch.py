"""MAVROS + bridge + front vision + gate mission (find gate, through, turn, back, surface).

Real robot (Orange Pi, Pixhawk on USB, front camera 0):
  ros2 launch rov_bringup mission_gate.launch.py fcu_url:=/dev/ttyACM0:115200 front_source:=0
Qualification gate:
  ros2 launch rov_bringup mission_gate.launch.py post_class:=qualification_gate_post
Vision already running elsewhere (or SITL with no camera):
  ros2 launch rov_bringup mission_gate.launch.py use_vision:=false
Tune without editing code, e.g.:
  ros2 launch rov_bringup mission_gate.launch.py target_depth:=1.2 speed_per_stick:=0.4
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, \
    PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Mission parameters exposed as launch arguments (name, default)
TUNABLE = [
    ('target_depth', '1.0'),
    ('search_speed', '0.25'),
    ('search_timeout', '40.0'),
    ('sway_kp', '0.8'),
    ('sway_max', '0.35'),
    ('center_tol', '0.08'),
    ('skew_kp', '2.5'),
    ('align_hold', '1.0'),
    ('approach_speed', '0.35'),
    ('near_size', '0.35'),
    ('commit_size', '0.6'),
    ('speed_per_stick', '0.6'),
    ('pass_clearance', '2.0'),
    ('pass_time', '0.0'),
    ('pass_speed', '0.5'),
    ('turn_speed', '0.4'),
    ('turn_lead', '15.0'),
    ('home_time', '6.0'),
    ('mission_timeout', '150.0'),
    ('start_delay', '3.0'),
]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('fcu_url', default_value='udp://:14551@'),
        DeclareLaunchArgument('use_vision', default_value='true'),
        DeclareLaunchArgument('front_source', default_value='0'),
        DeclareLaunchArgument('backend', default_value='rknn'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('post_class', default_value='navigation_gate_post'),
        DeclareLaunchArgument('debug', default_value='false'),
    ]
    args += [DeclareLaunchArgument(n, default_value=d) for n, d in TUNABLE]

    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(get_package_share_directory('mavros'), 'launch', 'apm.launch')),
        launch_arguments={'fcu_url': LC('fcu_url')}.items(),
    )
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('rov_bringup'), 'launch',
                         'vision.launch.py')),
        launch_arguments={'front_source': LC('front_source'), 'use_down': 'false',
                          'backend': LC('backend'), 'model_path': LC('model_path'),
                          'post_class': LC('post_class'), 'debug': LC('debug')}.items(),
        condition=IfCondition(LC('use_vision')),
    )
    bridge = Node(package='rov_control', executable='mavros_bridge', output='screen')
    mission = Node(
        package='rov_control', executable='mission_gate', output='screen',
        parameters=[{n: ParameterValue(LC(n), value_type=float) for n, _ in TUNABLE}])

    # Give MAVROS + the camera/model a few seconds before the mission starts its countdown
    return LaunchDescription(
        args + [mavros, vision, bridge, TimerAction(period=5.0, actions=[mission])])
