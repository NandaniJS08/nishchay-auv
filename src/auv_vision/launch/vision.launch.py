"""Starts the USB camera and the YOLO detector together.

Usage:
  ros2 launch auv_vision vision.launch.py
  ros2 launch auv_vision vision.launch.py model:=gate_v2_ncnn_model conf:=0.4
  ros2 launch auv_vision vision.launch.py video_device:=/dev/video2
  ros2 launch auv_vision vision.launch.py record:=true      # save the overlay video
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    model = LaunchConfiguration('model')
    conf = LaunchConfiguration('conf')
    imgsz = LaunchConfiguration('imgsz')
    video_device = LaunchConfiguration('video_device')
    record = LaunchConfiguration('record')

    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='gate_v2_480x640_ncnn_model'),
        DeclareLaunchArgument('conf', default_value='0.5'),
        DeclareLaunchArgument('imgsz', default_value='480'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('record', default_value='false'),

        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='camera',
            parameters=[{'video_device': video_device}],
            remappings=[('image_raw', '/camera/image_raw')],
            output='screen',
        ),

        Node(
            package='auv_vision',
            executable='gate_detector',
            name='vision_detector',
            parameters=[{
                'model': model,
                'conf': ParameterValue(conf, value_type=float),
                'imgsz': ParameterValue(imgsz, value_type=int),
                'record': ParameterValue(record, value_type=bool),
            }],
            output='screen',
        ),
    ])