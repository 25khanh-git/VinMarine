import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # MAVROS, listening to SITL on UDP port 14551
    mavros = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(get_package_share_directory('mavros'), 'launch', 'apm.launch')),
        launch_arguments={'fcu_url': 'udp://:14551@'}.items(),
    )

    # Our bridge: /cmd_vel -> ArduSub
    bridge = Node(package='rov_control', executable='mavros_bridge', output='screen')

    return LaunchDescription([mavros, bridge])