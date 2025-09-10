from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='tracking_package',
            executable='object_tracker',
            name='object_tracker',
            output='screen',
            parameters=[
                {'camera_info_path': 'config/camera_info.yaml'},
                {'target_color_low': [0, 100, 100]},
                {'target_color_high': [10, 255, 255]}
            ]
        )
    ])