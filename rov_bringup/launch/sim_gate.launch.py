"""Gate mission in Gazebo: fake front camera from true pose -> real gate_detector -> mission_gate.

Needs Gazebo (rov_pool.sdf, has the gate) + ArduSub SITL already running, e.g.
  tools/start_gazebo_sim.sh gate        (does everything, incl. this launch)
or by hand:
  ros2 launch rov_bringup sim_gate.launch.py
Perception only (drive with teleop and watch /front/gate/target):
  ros2 launch rov_bringup sim_gate.launch.py mission:=false
Any mission_gate.launch.py argument passes through, e.g.  pass_time:=5.0 commit_size:=0.5
Harder camera:  dropout:=0.3 max_range:=5.0
Depth: like the real robot (depth sensor, ALT_HOLD, dive to target_depth and hold it).
  Gate centre is 1.0 m below the robot's start depth, so the default target_depth:=1.0 fits.
  Timed dive without the sensor:  use_depth_sensor:=false dive_time:=2.0
  The true depth is on /mavros/vfr_hud/altitude either way.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue

WORLD = 'rov_pool'


def generate_launch_description():
    args = [
        DeclareLaunchArgument('mission', default_value='true',
                              description='false = perception + MAVROS/bridge only'),
        DeclareLaunchArgument('dropout', default_value='0.1'),
        DeclareLaunchArgument('max_range', default_value='8.0'),
        DeclareLaunchArgument('hfov_deg', default_value='116.0',
                              description='deg in water: 130 deg lens behind a flat port'),
        # Measured in Gazebo with calibrate_speed: command 0.90 -> 0.418 m/s = 0.46
        # (command 0.50 -> 0.59: not proportional, so use the value at pass_speed 0.9).
        # Gazebo only; the real robot needs its own value.
        DeclareLaunchArgument('speed_per_stick', default_value='0.46'),
        DeclareLaunchArgument('use_depth_sensor', default_value='true',
                              description='false = timed dive (no depth sensor)'),
        DeclareLaunchArgument('dive_time', default_value='3.0',
                              description='s of timed dive when use_depth_sensor is false'),
    ]

    gz_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gz_pose_bridge',
        arguments=[f'/world/{WORLD}/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        remappings=[(f'/world/{WORLD}/dynamic_pose/info', '/gz/poses')],
        output='screen')

    front = GroupAction([
        PushRosNamespace('front'),
        Node(package='rov_sensors', executable='fake_gate_camera', name='camera',
             output='screen',
             parameters=[{n: ParameterValue(LC(n), value_type=float)
                          for n in ('dropout', 'max_range', 'hfov_deg')}],
             remappings=[('poses', '/gz/poses')]),
        Node(package='rov_sensors', executable='gate_detector', name='gate', output='screen',
             remappings=[('target', 'gate/target')]),
    ])

    share = get_package_share_directory('rov_bringup')
    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mission_gate.launch.py')),
        launch_arguments={'use_vision': 'false',
                          'use_depth_sensor': LC('use_depth_sensor'),
                          'dive_time': LC('dive_time'),
                          'speed_per_stick': LC('speed_per_stick'),
                          'camera_hfov': LC('hfov_deg')}.items(),
        condition=IfCondition(LC('mission')))
    no_mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        condition=UnlessCondition(LC('mission')))

    return LaunchDescription(args + [gz_bridge, front, mission, no_mission])
