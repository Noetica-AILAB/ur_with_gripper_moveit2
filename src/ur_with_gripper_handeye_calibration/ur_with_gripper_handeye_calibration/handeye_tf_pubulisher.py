import sys
import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

class HandeyeTfPublisher(Node):
    def __init__(self):
        super().__init__('handeye_tf_publisher')

        # 声明并获取参数
        self.declare_parameter('handeye_calib', '')
        self.calib_file_path = self.get_parameter('handeye_calib').value

        # 检查参数是否为空
        if not self.calib_file_path:
            self.get_logger().info("Parameter 'handeye_calib' is empty. Skipping TF publishing.")
            raise ValueError("EmptyFilePath")

        # 初始化静态广播器
        self.tf_broadcaster = StaticTransformBroadcaster(self)

        # 加载文件并发布
        try:
            self.publish_from_yaml(self.calib_file_path)
        except Exception as e:
            self.get_logger().error(f"Failed to load calibration file: {e}")
            raise e

    def publish_from_yaml(self, path):
        self.get_logger().info(f"Loading calibration from: {path}")
        
        # 读取 YAML
        with open(path, 'r') as f:
            data = yaml.safe_load(f)

        # 获取坐标系名称
        params = data['parameters']
        parent_frame = params['parent']
        child_frame = params['child']

        # 获取变换数据
        transform_data = data.get('transform', {})
        trans = transform_data.get('translation', {})
        rot = transform_data.get('rotation', {})

        # 构建 TF 消息
        t = TransformStamped()
        
        # 时间戳
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent_frame
        t.child_frame_id = child_frame

        # 填充平移
        t.transform.translation.x = float(trans['x'])
        t.transform.translation.y = float(trans['y'])
        t.transform.translation.z = float(trans['z'])

        # 填充旋转
        t.transform.rotation.x = float(rot['x'])
        t.transform.rotation.y = float(rot['y'])
        t.transform.rotation.z = float(rot['z'])
        t.transform.rotation.w = float(rot['w'])

        # 发布
        self.tf_broadcaster.sendTransform(t)
        
        self.get_logger().info(f"Successfully published static TF: {parent_frame} -> {child_frame}")
        self.get_logger().info(f"Translation: [{t.transform.translation.x:.4f}, {t.transform.translation.y:.4f}, {t.transform.translation.z:.4f}]")

def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = HandeyeTfPublisher()
        rclpy.spin(node)
        node.destroy_node()
    except ValueError as e:
        if str(e) == "EmptyFilePath":
            # 如果是空路径，直接退出
            pass
    except Exception as e:
        print(f"Node Error: {e}")
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
