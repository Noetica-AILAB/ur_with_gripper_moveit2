import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # 配置文件路径
    config_file_path = os.path.join(os.environ['HOME'], 'ur_with_gripper_moveit2/src/dex_grasp/configs/config.yaml')

    return LaunchDescription([
        Node(
            package='dex_grasp',
            executable='dex_grasp',
            name='auto_grasp_node',
            output='screen',
            parameters=[config_file_path]
        )
    ])