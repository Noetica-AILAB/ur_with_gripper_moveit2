import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # 配置文件路径
    config_file_path = os.path.join(os.environ['HOME'], 'ur_with_gripper_moveit2/src/ur_with_gripper_handeye_calibration/configs/config.yaml')

    return LaunchDescription([
        Node(
            package='ur_with_gripper_handeye_calibration',
            executable='aruco_tf',
            name='aruco_tf_node',
            output='screen',
            parameters=[config_file_path]
        )
    ])