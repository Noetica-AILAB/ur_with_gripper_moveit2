import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation as R

class ArucoTfNode(Node):
    def __init__(self):
        super().__init__('aruco_tf_node')

        self._init_params()
        
        # 工具初始化
        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)

        # --- ArUco 初始化 ---
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
        self.aruco_params = cv2.aruco.DetectorParameters()
        
        # 创建 Detector 对象
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        # 订阅 RGB
        self.sub_img = self.create_subscription(Image, self.rgb_topic, self.image_callback, 10)
        
        # 发布 可视化图像
        self.pub_vis = self.create_publisher(Image, self.vis_topic, 10)

        self.get_logger().info(f"ArUco Node Started. Target ID: {self.target_id}, Size: {self.marker_size_m}m")

    def _init_params(self):
        # 声明参数
        self.declare_parameter('rgb_topic', '/realsense/rgb/image_raw')
        self.declare_parameter('vis_topic', '/realsense/rgb/aruco_visual')
        self.declare_parameter('marker_id', 0)
        self.declare_parameter('marker_size_mm', 100.0)
        self.declare_parameter('camera_frame', 'realsense_frame')
        self.declare_parameter('marker_frame', 'marker_frame')
        self.declare_parameter('intrinsics', [1.0]*9)
        self.declare_parameter('distortion', [0.0]*5)

        # 读取参数
        self.rgb_topic = self.get_parameter('rgb_topic').value
        self.vis_topic = self.get_parameter('vis_topic').value
        self.target_id = self.get_parameter('marker_id').value
        
        # 毫米转米
        self.marker_size_m = self.get_parameter('marker_size_mm').value / 1000.0 
        
        self.parent_frame = self.get_parameter('camera_frame').value
        self.child_frame = self.get_parameter('marker_frame').value

        # 处理内参矩阵
        intr_flat = self.get_parameter('intrinsics').value
        self.camera_matrix = np.array(intr_flat, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(self.get_parameter('distortion').value, dtype=np.float64)

        # 定义 Marker 的 3D 坐标
        # 顺序: 左上, 右上, 右下, 左下
        half_size = self.marker_size_m / 2.0
        self.marker_points = np.array([
            [-half_size,  half_size, 0],
            [ half_size,  half_size, 0],
            [ half_size, -half_size, 0],
            [-half_size, -half_size, 0]
        ], dtype=np.float32)

    def image_callback(self, msg):
        try:
            # 转换图像 ROS -> OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # 检测 ArUco
            corners, ids, rejected = self.detector.detectMarkers(cv_image)

            detected = False
            if ids is not None and self.target_id in ids:
                # 找到目标 ID 的索引
                idx = np.where(ids == self.target_id)[0][0]
                target_corners = corners[idx] # shape: (1, 4, 2)
                
                # PnP 姿态解算
                # target_corners 需要 reshape 成 (4, 2)
                image_points = target_corners.reshape(4, 2)
                
                success, rvec, tvec = cv2.solvePnP(
                    self.marker_points, 
                    image_points, 
                    self.camera_matrix, 
                    self.dist_coeffs,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE
                )
                
                if success:
                    # 发布 TF
                    self.publish_tf(rvec, tvec, msg.header.stamp)

                    # 绘制可视化
                    # drawDetectedMarkers 需要 corners 是 list 格式
                    cv2.aruco.drawDetectedMarkers(cv_image, corners) 
                    # 绘制坐标轴
                    cv2.drawFrameAxes(cv_image, self.camera_matrix, self.dist_coeffs, rvec, tvec, self.marker_size_m * 0.5)
                    
                    detected = True

            # 发布可视化结果
            vis_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
            vis_msg.header = msg.header
            self.pub_vis.publish(vis_msg)

        except Exception as e:
            self.get_logger().error(f"Processing Error: {e}")

    def publish_tf(self, rvec, tvec, timestamp):
        t = TransformStamped()
        
        t.header.stamp = timestamp
        t.header.frame_id = self.parent_frame
        t.child_frame_id = self.child_frame

        t.transform.translation.x = float(tvec[0])
        t.transform.translation.y = float(tvec[1])
        t.transform.translation.z = float(tvec[2])

        # 旋转转换
        rot_mat, _ = cv2.Rodrigues(rvec)
        r = R.from_matrix(rot_mat)
        q = r.as_quat() # x, y, z, w

        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]

        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = ArucoTfNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()