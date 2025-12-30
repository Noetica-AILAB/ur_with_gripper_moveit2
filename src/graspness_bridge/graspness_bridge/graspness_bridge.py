import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import numpy as np
import json
import zmq
import pickle
from scipy.spatial.transform import Rotation as R

from std_msgs.msg import String, ColorRGBA
from std_srvs.srv import Trigger
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Vector3, Quaternion

from graspness_bridge.utils.pointcloud_reprocess import invalid_points_filter, pointcloud_sample, workspace_mask

class GraspnessBridge(Node):
    def __init__(self):
        super().__init__('graspness_bridge')
        self._init_params()
        self._load_workspace()
        self._init_zmq()
        self._init_ros()
        
        self.latest_cloud = None
        self.latest_result = None
        self.create_timer(0.5, self.timer_cb) # 2Hz 持续广播
        
        self.get_logger().info("Graspness Bridge Ready")

    def _init_params(self):
        self.declare_parameter('raw_pointcloud_topic', '/camera/depth/color/points')
        self.declare_parameter('zmq_addr', 'ipc:///tmp/graspnet_service')
        self.declare_parameter('mask_path', '') 
        self.declare_parameter('points_nums', 15000)
        self.declare_parameter('zmq_timeout', 5000)
        self.declare_parameter('display_markers', True)
        self.declare_parameter('vis_topic', '/grasp_bridge/grasp_view')
        self.declare_parameter('marker_frame', 'camera_depth_optical_frame')

        self.topic_pc = self.get_parameter('raw_pointcloud_topic').value
        self.zmq_addr = self.get_parameter('zmq_addr').value
        self.mask_path = self.get_parameter('mask_path').value
        self.target_points = self.get_parameter('points_nums').value
        self.timeout = self.get_parameter('zmq_timeout').value
        self.enable_vis = self.get_parameter('display_markers').value
        self.topic_vis = self.get_parameter('vis_topic').value
        self.frame_id = self.get_parameter('marker_frame').value

    def _load_workspace(self):
        try: self.ws_bounds = np.load(self.mask_path)
        except: self.ws_bounds = np.array([-0.5, 0.5, -0.5, 0.5, 0.0, 1.0])

    def _init_zmq(self):
        self.ctx = zmq.Context()
        self.socket = self.ctx.socket(zmq.REQ)
        self.socket.connect(self.zmq_addr)

    def _init_ros(self):
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.sub_pc = self.create_subscription(PointCloud2, self.topic_pc, self.pc_cb, qos)
        self.srv_trigger = self.create_service(Trigger, '/pointcloud_capture', self.handle_trigger)
        self.pub_json = self.create_publisher(String, '/grasp_bridge/grasp_data', 1)
        if self.enable_vis:
            self.pub_markers = self.create_publisher(MarkerArray, self.topic_vis, 1)

    def pc_cb(self, msg):
        self.latest_cloud = msg

    def handle_trigger(self, req, resp):
        if self.latest_cloud is None:
            resp.success = False; resp.message = "No Cloud"; return resp

        try:
            # 解析与预处理
            points = self.process_pc(self.latest_cloud)
            if points is None or len(points) < 100:
                resp.success = False; resp.message = "Empty Cloud"; return resp

            # ZMQ 发送
            self.socket.send(pickle.dumps({'points': points}))
            
            # ZMQ 接收
            if self.socket.poll(self.timeout):
                res = pickle.loads(self.socket.recv())
                if 'error' in res: raise RuntimeError(res['error'])
                
                num = len(res['score'])
                if num == 0:
                    resp.success = False; resp.message = "0 Grasps"; return resp

                # 更新缓存
                self.latest_result = {
                    'translation': res['translation'],
                    'rotation': R.from_matrix(res['rotation']).as_quat().tolist(),
                    'width': res['width'],
                    'score': res['score']
                }
                resp.success = True; resp.message = f"Found {num}"
            else:
                self.socket.close(); self.socket = self.ctx.socket(zmq.REQ); self.socket.connect(self.zmq_addr)
                resp.success = False; resp.message = "ZMQ Timeout"

        except Exception as e:
            resp.success = False; resp.message = str(e)
            self.get_logger().error(str(e))

        return resp

    def timer_cb(self):
        if self.latest_result:
            self.pub_json.publish(String(data=json.dumps(self.latest_result)))
            if self.enable_vis: self.publish_markers(self.latest_result)

    def process_pc(self, msg):
        # 读取生成器
        gen = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        raw_arr = np.array(list(gen))
        
        if len(raw_arr) == 0: return None

        # 转为 Float32 矩阵 (N, 3)
        try:
            points = np.column_stack((raw_arr['x'], raw_arr['y'], raw_arr['z'])).astype(np.float32)
        except: return None

        # 过滤与裁剪
        points = points[invalid_points_filter(points)]
        points = points[workspace_mask(points, self.ws_bounds)]
        
        if len(points) == 0: return None
        return points[pointcloud_sample(points, self.target_points)]

    def publish_markers(self, data):
        ma = MarkerArray()
        limit = min(len(data['score']), 20)
        
        for i in range(limit):
            m = Marker(action=Marker.ADD, type=Marker.ARROW)
            m.header.frame_id = self.frame_id
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns, m.id = "grasp", i
            
            pos, rot, score = data['translation'][i], data['rotation'][i], data['score'][i]
            m.pose.position = Point(x=pos[0], y=pos[1], z=pos[2])
            m.pose.orientation = Quaternion(x=rot[0], y=rot[1], z=rot[2], w=rot[3])
            m.scale = Vector3(x=0.05, y=0.005, z=0.005)
            m.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=float(score)) # 绿，透明度=分数
            
            ma.markers.append(m)

        self.pub_markers.publish(ma)

def main(args=None):
    rclpy.init(args=args)
    node = GraspnessBridge()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()