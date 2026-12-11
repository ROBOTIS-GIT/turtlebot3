"""Launch the TurtleBot3 ELP stereo camera with its calibration.

    ros2 launch turtlebot3_vision stereo_camera.launch.py
    ros2 launch turtlebot3_vision stereo_camera.launch.py fps:=15

The calibration in config/ is only valid for 1280x480 (640x480 per eye).
If you change width/height, recalibrate and replace left.yaml / right.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('turtlebot3_vision'), 'config')

    video_device = LaunchConfiguration('video_device')
    fps = LaunchConfiguration('fps')

    return LaunchDescription([
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('fps', default_value='30'),

        Node(
            package='turtlebot3_vision',
            executable='stereo_camera_node',
            name='stereo_camera_node',
            output='screen',
            parameters=[{
                'video_device': video_device,
                'width': 1280,           # must match the calibration
                'height': 480,
                'fps': fps,
                'left_info_file': os.path.join(config_dir, 'left.yaml'),
                'right_info_file': os.path.join(config_dir, 'right.yaml'),
            }],
        ),
    ])