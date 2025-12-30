import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    config_path = os.path.join(os.environ['HOME'], "ur_with_gripper_moveit2/src/graspness_bridge/configs/bridge_config.yaml")

    return LaunchDescription([
        Node(
            package='graspness_bridge',
            executable='graspness_bridge',
            name='graspness_bridge',
            output='screen',
            parameters=[config_path]
        )
    ])