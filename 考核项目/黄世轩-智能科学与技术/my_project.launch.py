import launch
import launch_ros

def generate_launch_description():
    project_img_basic_deal=launch_ros.actions.Node(
        package='auto_aim',
        executable='img_basic_deal',
        output='screen'
    )
    project_target_get=launch_ros.actions.Node(
        package='auto_aim',
        executable='target_get',
        output='screen'
    )
    project_ipredit_aim=launch_ros.actions.Node(
        package='auto_aim',
        executable='predit_aim',
        output='screen'
    )
    return launch.LaunchDescription([
        project_ipredit_aim,
        project_target_get,
        project_img_basic_deal
    ])