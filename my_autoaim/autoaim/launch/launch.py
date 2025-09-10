from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='autoaim',
            executable='autoaim_node',
            name='autoaim_node',
            output='screen',
            # 在这里可以添加参数，例如相机配置文件路径
            parameters=[
                # {'config_file_path': '/path/to/your/camera_config.yaml'},
                # {'debug': True}
            ],
            # 如果需要重映射话题，可以在这里配置
            remappings=[
                # ('/image_raw', '/your_camera/image_raw'),
                # ('/target_pose', '/autoaim/target_pose')
            ]
        )
    ])