"""Measure speed_per_stick in Gazebo (Gazebo + ArduSub SITL already running).

  ros2 launch rov_bringup calibrate_speed.launch.py
  ros2 launch rov_bringup calibrate_speed.launch.py run_time:=15.0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD = 'rov_pool'


def generate_launch_description():
    args = [DeclareLaunchArgument('run_time', default_value='10.0'),
            DeclareLaunchArgument('target_depth', default_value='1.0')]
    share = get_package_share_directory('rov_bringup')
    mavros_and_bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')))
    gz_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gz_pose_bridge',
        arguments=[f'/world/{WORLD}/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        remappings=[(f'/world/{WORLD}/dynamic_pose/info', '/gz/poses')])
    calib = Node(
        package='rov_control', executable='calibrate_speed', output='screen',
        parameters=[{'run_time': ParameterValue(LC('run_time'), value_type=float),
                     'target_depth': ParameterValue(LC('target_depth'), value_type=float)}])
    return LaunchDescription(
        args + [mavros_and_bridge, gz_bridge, TimerAction(period=5.0, actions=[calib])])
