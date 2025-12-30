#include <string>
#include <memory>
#include <thread>
#include <atomic>

#include <geometry_msgs/msg/pose.hpp>
#include "rclcpp/rclcpp.hpp"
#include <moveit/move_group_interface/move_group_interface.h>
#include "grasp_control_interface/srv/grasp_move_planer.hpp"
#include "grasp_control_interface/srv/grasp_gripper_control.hpp"

// 类型别称
using GraspMovePlaner = grasp_control_interface::srv::GraspMovePlaner; // 末端姿态规划
using GraspGripperControl = grasp_control_interface::srv::GraspGripperControl; // 夹爪闭合控制

class GraspControl : public rclcpp::Node {
public:
    static const int MODE_PLAN_ONLY = 0;
    static const int MODE_EXECUTE_ONLY = 1;
    static const int MODE_PLAN_AND_EXECUTE = 2;

    GraspControl(const std::string& nodeName) : Node(nodeName) {
        RCLCPP_INFO(this->get_logger(), "Node %s started.", nodeName.c_str());

        // 机械臂控制服务
        arm_service_ = this->create_service<GraspMovePlaner>(
            "/grasp_move_service", 
            std::bind(&GraspControl::handle_arm_service, this, std::placeholders::_1, std::placeholders::_2)
        );

        // 夹爪控制服务
        gripper_service_ = this->create_service<GraspGripperControl>(
            "/grasp_gripper_service", 
            std::bind(&GraspControl::handle_gripper_service, this, std::placeholders::_1, std::placeholders::_2)
        );

        RCLCPP_INFO(this->get_logger(), "Services initialized.");
    }

    void initMoveGroupInterfaces() {
        // 初始化机械臂组
        armGroup = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "ur_manipulator");
        armGroup->setMaxVelocityScalingFactor(0.2);
        armGroup->setMaxAccelerationScalingFactor(0.2);

        // 初始化夹爪组
        gripperGroup = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "gripper");
        gripperGroup->setMaxVelocityScalingFactor(1.0);
        gripperGroup->setMaxAccelerationScalingFactor(1.0);
        
        moveGroupStatus = true;
        RCLCPP_INFO(this->get_logger(), "MoveGroups initialized.");
    }

private:
    const double pi = 3.1415926535;
    
    // 规划组指针
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> armGroup;
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> gripperGroup;
    bool moveGroupStatus = false;
    
    // 机械臂末端规划缓存
    moveit::planning_interface::MoveGroupInterface::Plan saved_plan_;
    bool has_saved_plan_ = false;

    // 服务对象
    rclcpp::Service<GraspMovePlaner>::SharedPtr arm_service_;
    rclcpp::Service<GraspGripperControl>::SharedPtr gripper_service_;

    // 夹爪控制回调
    void handle_gripper_service(const std::shared_ptr<GraspGripperControl::Request> request,
                                std::shared_ptr<GraspGripperControl::Response> response) {
        
        if (!moveGroupStatus) {
            response->success = false;
            response->message = "Gripper Group not ready!";
            return;
        }

        // 转换弧度
        double target_rad = request->target_value * 40 * pi / 180.0;

        RCLCPP_INFO(this->get_logger(), "Gripper Req: Target %.2lf", target_rad);
        
        bool within_bounds = gripperGroup->setJointValueTarget("finger_joint", target_rad);

        if (!within_bounds) {
            response->success = false;
            response->message = "Target value out of bounds!";
            RCLCPP_WARN(this->get_logger(), "Gripper target out of bounds.");
            return;
        }

        // 直接规划并执行
        auto err = gripperGroup->move();

        if (err == moveit::core::MoveItErrorCode::SUCCESS) {
            response->success = true;
            response->message = "Gripper Moved.";
            RCLCPP_INFO(this->get_logger(), "Gripper Success.");
        } else {
            response->success = false;
            response->message = "Gripper Failed.";
            RCLCPP_WARN(this->get_logger(), "Gripper Error: %d", err.val);
        }
    }

    // 机械臂控制回调
    void handle_arm_service(const std::shared_ptr<GraspMovePlaner::Request> request,
                            std::shared_ptr<GraspMovePlaner::Response> response) {
        
        if (!moveGroupStatus) {
            response->success = false; response->message = "Arm Group not ready!"; return;
        }

        RCLCPP_INFO(this->get_logger(), "Arm Req Mode: %d", request->mode);

        // Twist -> Pose
        geometry_msgs::msg::Pose goal_pose = request->target_pose;

        // 更换规划器
        armGroup->setPlanningPipelineId("pilz_industrial_motion_planner");
        armGroup->setPlannerId("PTP");

        armGroup->setGoalOrientationTolerance(0.1); // 末端误差容忍

        switch (request->mode) {
            case MODE_PLAN_ONLY: {
                armGroup->setPoseTarget(goal_pose);
                auto err = armGroup->plan(saved_plan_);
                if (err == moveit::core::MoveItErrorCode::SUCCESS) {
                    has_saved_plan_ = true; response->success = true; response->message = "Plan Saved.";
                    RCLCPP_INFO(this->get_logger(), "Arm Plan Succeeded.");
                } else {
                    has_saved_plan_ = false; response->success = false; response->message = "Plan Failed.";
                }
                break;
            }
            case MODE_EXECUTE_ONLY: {
                if (!has_saved_plan_) {
                    response->success = false; response->message = "No Plan Found."; return;
                }
                auto err = armGroup->execute(saved_plan_);
                if (err == moveit::core::MoveItErrorCode::SUCCESS) {
                    response->success = true; response->message = "Execution Done."; has_saved_plan_ = false;
                } else {
                    response->success = false; response->message = "Execution Failed.";
                }
                break;
            }
            case MODE_PLAN_AND_EXECUTE: {
                armGroup->setPoseTarget(goal_pose);
                auto err = armGroup->move();
                if (err == moveit::core::MoveItErrorCode::SUCCESS) {
                    response->success = true; response->message = "Move Done.";
                } else {
                    response->success = false; response->message = "Move Failed.";
                }
                break;
            }
            default:
                response->success = false; response->message = "Invalid Mode."; break;
        }
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<GraspControl>("ur_with_gripper_bridge_node"); 
    
    /*  
    初始化规划组 
    arm: ur_manipulator
    gripper: gripper
    */
    node->initMoveGroupInterfaces(); 

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}