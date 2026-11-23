"""MAVROS + bridge + basic mission (dive 1 m, 8 s out, 180 deg CW, 8 s back, surface).

Sim (SITL already running):
  ros2 launch rov_bringup mission.launch.py
Real robot (Orange Pi, Pixhawk on USB):
  ros2 launch rov_bringup mission.launch.py fcu_url:=/dev/ttyACM0:115200
Tune without editing code, e.g.:
  ros2 launch rov_bringup mission.launch.py forward_time:=6.0 forward_speed:=0.4
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Mission parameters exposed as launch arguments (name, default)
TUNABLE = [
    ('target_depth', '1.0'),
    ('forward_time', '8.0'),
    ('forward_speed', '0.5'),
    ('turn_speed', '0.4'),
    ('turn_lead', '15.0'),
    ('start_delay', '3.0'),
]


def generate_launch_description():
    args = [DeclareLaunchArgument('fcu_url', default_value='udp://:14551@')]
    args += [DeclareLaunchArgument(n, default_value=d) for n, d in TUNABLE]

    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(get_package_share_directory('mavros'), 'launch', 'apm.launch')),
        launch_arguments={'fcu_url': LC('fcu_url')}.items(),
    )
    bridge = Node(package='rov_control', executable='mavros_bridge', output='screen')
    mission = Node(
        package='rov_control', executable='mission_basic', output='screen',
        parameters=[{n: ParameterValue(LC(n), value_type=float) for n, _ in TUNABLE}])

    # Give MAVROS a few seconds to connect before the mission starts its countdown
    return LaunchDescription(args + [mavros, bridge, TimerAction(period=5.0, actions=[mission])])
