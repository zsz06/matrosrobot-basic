import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, Point, Quaternion, Twist
from sensor_msgs.msg import Imu
import math

class OdomNode(Node):
    def __init__(self):
        super().__init__('odom_twowheel')
        
        # 可修改的参数：车轮直径（单位：米）和车轮轴距（单位：米）
        self.wheel_diameter = 0.087
        self.wheel_base = 0.225
        
        # 初始化里程计相关变量
        self.x = 0.0       # x坐标
        self.y = 0.0       # y坐标
        self.theta = 0.0   # 偏航角（完全由轮速计算）
        self.last_time = self.get_clock().now()
        
        # 存储最新的IMU四元数（仅用于姿态表示）
        self.latest_quat = [0.0, 0.0, 0.0, 1.0]
        
        # 订阅IMU四元数话题（仅用于姿态）
        self.quat_sub = self.create_subscription(
            Imu,
            '/imu_orientation',
            self.quat_callback,
            10
        )
        
        # 订阅轮速话题
        self.vel_sub = self.create_subscription(
            Twist,
            '/matroscar/get_vel',
            self.vel_callback,
            10
        )
        
        # 发布里程计话题（类型改为nav_msgs/msg/Odometry）
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        
        self.get_logger().info("里程计节点已启动，开始计算并输出结果...")
        
    def quat_callback(self, msg):
        # 仅保存IMU的四元数用于姿态表示，不参与位置计算
        self.latest_quat = [
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w
        ]
        # 可选：打印IMU四元数信息
        # self.get_logger().debug(f"收到IMU四元数: x={self.latest_quat[0]:.4f}, y={self.latest_quat[1]:.4f}, z={self.latest_quat[2]:.4f}, w={self.latest_quat[3]:.4f}")
        
    def vel_callback(self, msg):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9  # 时间差（秒）
        
        if dt > 0:
            # 获取轮速数据（线速度m/s，角速度rad/s）
            linearx_vel = msg.linear.x    # 前进线速度
            lineary_vel = msg.linear.y
            angular_vel = msg.angular.z  # 偏航角速度
            
            # 完全基于轮速计算位置和偏航角
            # 1. 更新偏航角（角速度积分）
            self.theta += angular_vel * dt
            # 归一化偏航角到[-π, π]
            self.theta = (self.theta + math.pi) % (2 * math.pi) - math.pi
            
            # 2. 更新x和y坐标（线速度在当前方向上的积分）
            delta_x = (linearx_vel * math.cos(self.theta) - lineary_vel * math.sin(self.theta))* dt
            delta_y = (linearx_vel * math.sin(self.theta) + lineary_vel * math.cos(self.theta)) * dt
            self.x += delta_x
            self.y += delta_y
            
            # 打印计算结果（使用info级别日志输出）
            self.get_logger().info(
                f"里程计更新: "
                f"x={self.x:.4f}m, y={self.y:.4f}m, "
                f"偏航角={math.degrees(self.theta):.2f}°, "
                f"线速度={linearx_vel:.4f}m/s, "
                f"角速度={math.degrees(angular_vel):.2f}°/s, "
                f"时间差={dt:.6f}s"
            )
            
            # 构建nav_msgs/msg/Odometry消息
            odom_msg = Odometry()
            odom_msg.header.stamp = current_time.to_msg()
            odom_msg.header.frame_id = 'odom'
            odom_msg.child_frame_id = 'base_link'  
            odom_msg.pose.pose.position = Point(x=self.x, y=self.y, z=0.0)
            odom_msg.pose.pose.orientation = Quaternion(
                x=self.latest_quat[0],
                y=self.latest_quat[1],
                z=self.latest_quat[2],
                w=self.latest_quat[3]
            )
            odom_msg.twist.twist.linear = msg.linear
            odom_msg.twist.twist.angular = msg.angular
            
            self.odom_pub.publish(odom_msg)
            self.last_time = current_time

def main(args=None):
    rclpy.init(args=args)
    odom_node = OdomNode()
    try:
        rclpy.spin(odom_node)
    except KeyboardInterrupt:
        odom_node.get_logger().info("用户中断，关闭节点...")
    finally:
        odom_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()