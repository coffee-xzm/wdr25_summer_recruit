from launch import LaunchDescription
from launch.actions import ExecutePythonAction
import os

def generate_launch_description():
    # 假设rosbag文件在项目根目录下
    rosbag_path = os.path.expanduser('~/test.tar.gz')
    
    return LaunchDescription([
        ExecutePythonAction(
            script=['ros2', 'bag', 'play', rosbag_path, '--loop']
        )
    ])