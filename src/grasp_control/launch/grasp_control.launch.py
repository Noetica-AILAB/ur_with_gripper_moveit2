from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():

    # 加载 MoveIt 配置
    moveit_config = MoveItConfigsBuilder("ur_with_gripper", package_name="ur_with_gripper_moveit_config").to_moveit_configs()

    grasp_control_node = Node(
        package="grasp_control",
        executable="moveit_6_dof_control_node",
        name="ur_with_gripper_bridge_node",
        output="screen",
        parameters=[
            moveit_config.robot_description,           # 传入 URDF
            moveit_config.robot_description_semantic,  # 传入 SRDF
            moveit_config.robot_description_kinematics,# 传入 IK 配置
            {"use_sim_time": False},
        ],
    )

    return LaunchDescription([
        grasp_control_node
    ])