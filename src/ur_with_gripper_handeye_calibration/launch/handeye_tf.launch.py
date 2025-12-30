import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    
    # 获取参数文件的绝对路径
    config_file_path = os.path.join(os.environ['HOME'], 'ur_with_gripper_moveit2/src/ur_with_gripper_handeye_calibration/configs/config.yaml')

    # 定义节点
    rs_node = Node(
        package='ur_with_gripper_handeye_calibration',
        executable='handeye_tf_publisher',
        name='handeye_tf_publisher_node',
        output='screen',
        emulate_tty=True,
        parameters=[config_file_path] # 加载参数文件
    )

    return LaunchDescription([
        rs_node
    ])