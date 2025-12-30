import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
import json
import numpy as np
import time
import threading
from scipy.spatial.transform import Rotation as R

from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import Pose
from grasp_control_interface.srv import GraspMovePlaner, GraspGripperControl

from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_pose

class AutoGraspNode(Node):
    def __init__(self):
        super().__init__('auto_grasp_node')
        self.init_params()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 客户端与订阅
        self.percep_cli = self.create_client(Trigger, self.srv_percep_name)
        self.arm_cli = self.create_client(GraspMovePlaner, self.srv_arm_name)
        self.grip_cli = self.create_client(GraspGripperControl, self.srv_grip_name)
        self.sub_grasp = self.create_subscription(String, self.topic_grasp, self.cb_grasp_data, 1)

        self.latest_data = None
        self.new_data_flag = False

        # 检查服务连接
        self.get_logger().info("Checking services...")
        if not self.percep_cli.wait_for_service(5.0):
            self.get_logger().error(f"Offline: {self.srv_percep_name}")
        if not self.arm_cli.wait_for_service(5.0):
            self.get_logger().error(f"Offline: {self.srv_arm_name}")
        if not self.grip_cli.wait_for_service(5.0):
            self.get_logger().error(f"Offline: {self.srv_grip_name}")
        self.get_logger().info(">>> System Ready. Auto-Loop Starting... <<<")

    def init_params(self):
        self.declare_parameter('srv_percep', '/pointcloud_capture')
        self.declare_parameter('srv_arm', '/grasp_move_service')
        self.declare_parameter('srv_grip', '/grasp_gripper_service')
        self.declare_parameter('topic_grasp', '/grasp_bridge/grasp_data')
        self.declare_parameter('frame_base', 'base_link')
        self.declare_parameter('frame_cam', 'camera_color_optical_frame')
        
        # 动作参数
        self.declare_parameter('pose_wait')
        self.declare_parameter('pose_drop')
        self.declare_parameter('dist_approach', 0.10)
        self.declare_parameter('dist_tcp_offset', 0.16)
        self.declare_parameter('dist_lift', 0.15)
        self.declare_parameter('manual_offset_x', 0.0)
        self.declare_parameter('manual_offset_y', 0.0)
        self.declare_parameter('manual_offset_z', 0.0)
        self.declare_parameter('max_gripper_width', 0.14)
        self.declare_parameter('val_grip_open', 0.0)

        self.srv_percep_name = self.get_parameter('srv_percep').value
        self.srv_arm_name = self.get_parameter('srv_arm').value
        self.srv_grip_name = self.get_parameter('srv_grip').value
        self.topic_grasp = self.get_parameter('topic_grasp').value
        self.frame_base = self.get_parameter('frame_base').value
        self.frame_cam = self.get_parameter('frame_cam').value
        self.pose_wait = self.get_parameter('pose_wait').value
        self.pose_drop = self.get_parameter('pose_drop').value
        self.dist_appr = self.get_parameter('dist_approach').value
        self.dist_offset = self.get_parameter('dist_tcp_offset').value
        self.dist_lift = self.get_parameter('dist_lift').value
        self.off_x = self.get_parameter('manual_offset_x').value
        self.off_y = self.get_parameter('manual_offset_y').value
        self.off_z = self.get_parameter('manual_offset_z').value
        self.max_width = self.get_parameter('max_gripper_width').value
        self.grip_open = self.get_parameter('val_grip_open').value

    def cb_grasp_data(self, msg):
        try:
            self.latest_data = json.loads(msg.data)
            self.new_data_flag = True
        except: pass

    def move_arm(self, pose_7d, mode=2):
        req = GraspMovePlaner.Request()
        req.mode = mode
        
        req.target_pose.position.x = float(pose_7d[0])
        req.target_pose.position.y = float(pose_7d[1])
        req.target_pose.position.z = float(pose_7d[2])
        req.target_pose.orientation.x = float(pose_7d[3])
        req.target_pose.orientation.y = float(pose_7d[4])
        req.target_pose.orientation.z = float(pose_7d[5])
        req.target_pose.orientation.w = float(pose_7d[6])
        
        try: return self.arm_cli.call(req).success
        except: return False

    def move_gripper(self, val):
        req = GraspGripperControl.Request()
        req.target_value = float(np.clip(val, 0.0, 1.0))
        try: return self.grip_cli.call(req).success
        except: return False

    def trigger_perception(self):
        self.new_data_flag = False
        if not self.percep_cli.call(Trigger.Request()).success: return None
        for _ in range(30):
            if self.new_data_flag: return self.latest_data
            time.sleep(0.1)
        return None

    def transform_pose(self, pos, quat):
        try:
            trans = self.tf_buffer.lookup_transform(self.frame_base, self.frame_cam, rclpy.time.Time())
            p_src = Pose()
            p_src.position.x, p_src.position.y, p_src.position.z = float(pos[0]), float(pos[1]), float(pos[2])
            p_src.orientation.x, p_src.orientation.y, p_src.orientation.z, p_src.orientation.w = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
            p_dst = do_transform_pose(p_src, trans)
            return [p_dst.position.x, p_dst.position.y, p_dst.position.z,
                    p_dst.orientation.x, p_dst.orientation.y, p_dst.orientation.z, p_dst.orientation.w]
        except: return None

    def apply_offset(self, pose_7d, dist_backward=0.0):
        pos = np.array(pose_7d[:3])
        quat = pose_7d[3:]
        # 1. TCP/Approach 后退
        if dist_backward > 0:
            vec_z = R.from_quat(quat).as_matrix()[:, 2]
            pos = pos - (vec_z * dist_backward)
        # 2. 手动补偿
        pos[0] += self.off_x; pos[1] += self.off_y; pos[2] += self.off_z
        return list(pos) + list(quat)

    def run_loop(self):
        while rclpy.ok():
            print("\n" + "="*30)
            self.get_logger().info("Starting new grasp cycle...")

            # 回等待位
            if not self.move_arm(self.pose_wait): 
                time.sleep(1.0); continue

            # 感知
            self.get_logger().info("Detecting...")
            data = self.trigger_perception()
            if not data or not data.get('score'): 
                self.get_logger().warn("No grasp found, retrying...")
                time.sleep(1.0); continue
            
            best_pos, best_rot = data['translation'][0], data['rotation'][0]
            best_width = data['width'][0]
            
            # 计算闭合值
            grip_target = 1.0 - (best_width / self.max_width)
            grip_target = float(np.clip(grip_target + 0.1, 0.0, 1.0))

            # 坐标计算
            pose_tip = self.transform_pose(best_pos, best_rot)
            if not pose_tip: continue
            
            pose_flange = self.apply_offset(pose_tip, dist_backward=self.dist_offset)
            pose_pre = self.apply_offset(pose_flange, dist_backward=self.dist_appr)

            # 执行序列
            self.move_gripper(self.grip_open)
            if not self.move_arm(pose_pre): continue
            if not self.move_arm(pose_flange): continue
            
            self.move_gripper(grip_target)
            time.sleep(0.8)

            pose_lift = list(pose_flange); pose_lift[2] += self.dist_lift
            if not self.move_arm(pose_lift): continue

            if not self.move_arm(self.pose_drop): continue
            self.move_gripper(self.grip_open)
            
            self.get_logger().info("Cycle Done. Waiting 1s...")
            time.sleep(1.0) # 循环间隔

def main(args=None):
    rclpy.init(args=args)
    node = AutoGraspNode()
    
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    # 后台线程跑Spin
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    
    try:
        node.run_loop() # 主线程跑循环
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()