import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped


class OdomToTfNode(Node):
    def __init__(self):
        super().__init__('odom2tf')
        # 创建订阅者，订阅"odom"话题
        self.odom_subscriber = self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            2
        )
        self.odom_subscriber  # 防止未使用变量警告
        
        # 创建TF广播器
        self.tf_broadcaster = TransformBroadcaster(self)
        self.last_odom = None  # 存储最新的里程计数据
        
        # 初始日志，确认节点启动
        self.get_logger().info("odom2tf节点已启动，等待接收/odom话题数据...")

    def odom_callback(self, msg):
        # 接收到数据时立即更新并打印日志
        self.last_odom = msg
        
        # 打印接收到的里程计信息（确保回调被触发时一定会输出）
        self.get_logger().info(
            f"收到里程计数据: x={msg.pose.pose.position.x:.6f}, "
            f"y={msg.pose.pose.position.y:.6f}, "
            f"z={msg.pose.pose.position.z:.6f}"
        )

    def publish_tf(self):
        if self.last_odom is None:
            # 如果还没有收到里程计数据，打印提示信息
            self.get_logger().debug("尚未收到里程计数据，暂不发布TF")
            return
        
        # 创建变换消息
        transform = TransformStamped()
        # 使用里程计消息的时间戳，而非当前时间，确保时间同步
        transform.header.stamp = self.last_odom.header.stamp
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_footprint"
        
        
        # 设置平移信息
        transform.transform.translation.x = self.last_odom.pose.pose.position.x
        transform.transform.translation.y = self.last_odom.pose.pose.position.y
        transform.transform.translation.z = self.last_odom.pose.pose.position.z
        
        # 设置旋转信息
        transform.transform.rotation = self.last_odom.pose.pose.orientation
        
        # 广播TF变换
        self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToTfNode()
    
    try:
        # 使用更简洁的spin方式，结合定时器发布TF
        timer = node.create_timer(0.05, node.publish_tf)  # 20Hz定时器
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("用户中断，退出节点")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()