# 基于Graspness的无序3D场景抓取
  
## 介绍
使用Graspness推理获取6-Dof抓取姿态，发送给moveit2使用PTP规划，trac_ik解算
  
---
  
## 依赖
* graspness推理服务 https://github.com/Noetica-AILAB/graspness_rebuild.git
* moveit2
* ur_driver
* realsense_ros2_sdk
* trac_ik
  
---
  
## 功能
* dex_grasp
> 决策层，收集感知（graspness推理信息）信息，决策后发给moveit运动，抓取。
  
* graspness_bridge
> 将ROS格式的点云筛选，裁剪后通过ZMQ发给graspness服务推理
  
* grasp_control
> movegroup客户端，负责给movegroup发送命令
  
* ur_with_gripper_description
> 安装Robotiq_2f_140夹爪后的UR5描述文件
  
* ur_with_gripper_handeye_calibration
> easy_hand2手眼标定包，内有launch负责发布标定好的cam->base的TF
  
* ur_with_gripper_moveit_config
> 安装Robotiq_2f_140夹爪后的UR5的moveit2配置