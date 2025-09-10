from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rm_armor_detector',
            executable='detector_node',
            name='detector_node'
        )
    ])
