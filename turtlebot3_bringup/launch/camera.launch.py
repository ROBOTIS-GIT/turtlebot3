# Camera preview for viewing only: left lens of the ELP stereo camera,
# 320x240 compressed JPEG at 10 Hz on /camera/preview/compressed.
# View on the desktop with:  ros2 run rqt_image_view rqt_image_view

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    video_device_arg = DeclareLaunchArgument(
        'video_device', default_value='/dev/video0',
        description='Stereo camera device')
    fps_arg = DeclareLaunchArgument(
        'fps', default_value='10.0',
        description='Preview publish rate')

    camera_preview = Node(
        package='turtlebot3_vision',
        executable='camera_preview_node',
        name='camera_preview',
        parameters=[{
            'video_device': LaunchConfiguration('video_device'),
            'fps': LaunchConfiguration('fps'),
            'width': 640,
            'height': 240,
            'jpeg_quality': 70,
            'frame_id': 'camera_link',
        }],
        output='screen',
    )

    return LaunchDescription([
        video_device_arg,
        fps_arg,
        camera_preview,
    ])