import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, Point, Quaternion, Twist
from sensor_msgs.msg import Imu
import math

class OdomNode(Node):
    def __init__(self):
        super().__init__('odom_twowheel')
        
        # 可修改参数
        self.wheel_diameter = 0.087
        self.wheel_base = 0.225
        
        # 里程计状态
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_time = self.get_clock().now()
        
        # IMU 数据
        self.latest_quat = [0.0, 0.0, 0.0, 1.0]  # 输入的IMU四元数
        
        # 订阅与发布
        self.imu_sub = self.create_subscription(Imu, '/imu_orientation', self.imu_callback, 10)
        self.vel_sub = self.create_subscription(Twist, '/matroscar/get_vel', self.vel_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        
        self.get_logger().info("3模式偏航角里程计已启动")

    # ===================== 工具函数 =====================
    def quat2yaw(self, q):
        """四元数转偏航角"""
        x, y, z, w = q
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def yaw2quat(self, yaw):
        """偏航角（yaw）转四元数（仅绕Z轴旋转）"""
        q = Quaternion()
        q.w = math.cos(yaw / 2)
        q.z = math.sin(yaw / 2)
        q.x = 0.0
        q.y = 0.0
        return q

    # ===================== 回调函数 =====================
    def imu_callback(self, msg):
        self.latest_quat = [msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w]

    def vel_callback(self, msg):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt <= 0:
            return

        linear_vel = msg.linear.x
        angular_vel = msg.angular.z
        output_quat = Quaternion()  # 最终要发布的四元数

        # ==============================================
        # 【模式 1】角速度积分 → 偏航角 → 输出新四元数（完全自己计算）
        self.theta += angular_vel * dt
        self.theta = (self.theta + math.pi) % (2 * math.pi) - math.pi
        output_quat = self.yaw2quat(self.theta)

        # 【模式 2】输入IMU四元数 → 偏航角 → 输出 = 输入四元数
        # self.theta = self.quat2yaw(self.latest_quat)
        # output_quat = Quaternion(x=self.latest_quat[0], y=self.latest_quat[1],
        #                          z=self.latest_quat[2], w=self.latest_quat[3])

        # 【模式 3】角速度积分 → 偏航角 → 输出 = 输入IMU四元数
        # self.theta += angular_vel * dt
        # self.theta = (self.theta + math.pi) % (2 * math.pi) - math.pi
        # output_quat = Quaternion(x=self.latest_quat[0], y=self.latest_quat[1],
        #                          z=self.latest_quat[2], w=self.latest_quat[3])
        # ==============================================

        # 位置更新
        delta_x = -linear_vel * math.cos(self.theta) * dt
        delta_y = -linear_vel * math.sin(self.theta) * dt
        self.x += delta_x
        self.y += delta_y

        # 日志
        self.get_logger().info(
            f"定位：x={self.x:.3f} y={self.y:.3f} "
            f"航向={math.degrees(self.theta):.2f}°"
        )

        # 发布里程计
        odom_msg = Odometry()
        odom_msg.header.stamp = current_time.to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'
        odom_msg.pose.pose.position = Point(x=self.x, y=self.y, z=0.0)
        odom_msg.pose.pose.orientation = output_quat
        odom_msg.twist.twist = msg
        self.odom_pub.publish(odom_msg)

        self.last_time = current_time

def main(args=None):
    rclpy.init(args=args)
    node = OdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("节点关闭")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()