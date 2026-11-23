"""Cameras + YOLO + task detectors.

Topics (front shown, down is the same under /down):
  /front/image_raw          camera frames
  /front/detections         every YOLO box (rov_interfaces/DetectionArray)
  /front/detections/image   annotated frames (debug:=true)
  /front/gate/target        gate centre   (rov_interfaces/Target)
  /front/pole/target        flare to hit
  /down/bucket/target       drum to drop into

On the Orange Pi:
  ros2 launch rov_bringup vision.launch.py front_source:=0 down_source:=2
On the laptop with a pool video (needs onnxruntime + the RKOPT .onnx):
  ros2 launch rov_bringup vision.launch.py backend:=onnx model_path:=/path/model.onnx \
      front_source:=~/pool.mp4 use_down:=false debug:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue


def camera_group(ns, source, npu_core, task_nodes, condition=None):
    nodes = [
        PushRosNamespace(ns),
        Node(package='rov_sensors', executable='camera_node', name='camera', output='screen',
             parameters=[{'source': ParameterValue(source, value_type=str),
                          'fps': ParameterValue(LC('fps'), value_type=float),
                          'frame_id': f'{ns}_camera'}]),
        Node(package='rov_sensors', executable='yolo_detector', name='yolo', output='screen',
             parameters=[{'backend': LC('backend'),
                          'model_path': ParameterValue(LC('model_path'), value_type=str),
                          'debug': LC('debug'), 'npu_core': npu_core}]),
    ]
    nodes += task_nodes
    return GroupAction(nodes, condition=condition)


def generate_launch_description():
    args = [
        DeclareLaunchArgument('front_source', default_value='0',
                              description='camera index, /dev/videoX, video or image file'),
        DeclareLaunchArgument('down_source', default_value='2'),
        DeclareLaunchArgument('use_down', default_value='true'),
        DeclareLaunchArgument('backend', default_value='rknn',
                              description='rknn (Pi) or onnx (laptop)'),
        DeclareLaunchArgument('model_path', default_value='',
                              description='empty = packaged .rknn'),
        DeclareLaunchArgument('debug', default_value='false',
                              description='publish annotated detections/image'),
        DeclareLaunchArgument('fps', default_value='15.0'),
        DeclareLaunchArgument('post_class', default_value='navigation_gate_post',
                              description='or qualification_gate_post'),
    ]

    front = camera_group('front', LC('front_source'), 1, [
        Node(package='rov_sensors', executable='gate_detector', name='gate', output='screen',
             parameters=[{'post_class': LC('post_class')}],
             remappings=[('target', 'gate/target')]),
        Node(package='rov_sensors', executable='pole_detector', name='pole', output='screen',
             remappings=[('target', 'pole/target')]),
    ])
    down = camera_group('down', LC('down_source'), 2, [
        Node(package='rov_sensors', executable='bucket_detector', name='bucket', output='screen',
             remappings=[('target', 'bucket/target')]),
    ], condition=IfCondition(LC('use_down')))

    return LaunchDescription(args + [front, down])
