import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3
import numpy as np
from scipy.spatial.transform import Rotation

class ImuZAxisFilter(Node):
    def __init__(self):
        super().__init__('imu_zaxis_filter')
        self.get_logger().info('IMU Z轴滤波器节点已启动，仅使用Z轴角速度计算姿态...')
        
        # 保持订阅和发布的话题名称与原代码一致
        self.imu_sub = self.create_subscription(
            Imu,
            'matroscar/imu_raw',
            self.imu_callback,
            10
        )
        self.imu_quat_pub = self.create_publisher(Imu, '/imu_orientation', 10)
        self.imu_euler_pub = self.create_publisher(Vector3, '/imu_eulerangle', 10)
        
        # 初始化姿态参数 (仅跟踪yaw角，roll和pitch默认为0)
        self.current_yaw = 0.0  # 初始偏航角(弧度)
        self.last_timestamp = None
        self.msg_count = 0

    def imu_callback(self, imu_msg):
        self.msg_count += 1
        if self.msg_count % 20 == 0:
            self.get_logger().info(f'已接收 {self.msg_count} 条IMU数据')

        # 计算时间步长
        current_timestamp = imu_msg.header.stamp
        dt = 0.01  # 默认时间步长（假设100Hz）
        if self.last_timestamp is not None:
            dt_sec = current_timestamp.sec - self.last_timestamp.sec
            dt_nsec = (current_timestamp.nanosec - self.last_timestamp.nanosec) / 1e9
            dt = dt_sec + dt_nsec
        self.last_timestamp = current_timestamp

        # 处理无效时间步长
        if dt <= 0 or dt > 0.1:
            self.get_logger().warn(f'时间步长异常: {dt:.6f}s，使用默认值0.01s')
            dt = 0.01

        # 仅提取Z轴角速度，其他轴角速度忽略
        z_angular_vel = imu_msg.angular_velocity.z  # rad/s

        # 积分计算yaw角（偏航角），roll和pitch保持为0
        self.current_yaw += z_angular_vel * dt
        # 归一化到[-π, π]范围
        self.current_yaw = (self.current_yaw + np.pi) % (2 * np.pi) - np.pi

        # 构建欧拉角 (roll=0, pitch=0, yaw=current_yaw)
        euler_rad = np.array([0.0, 0.0, self.current_yaw])
        euler_deg = np.rad2deg(euler_rad)

        # 转换欧拉角到四元数
        try:
            rot = Rotation.from_euler('xyz', euler_rad, degrees=False)
            quat = rot.as_quat()  # (x, y, z, w)
        except Exception as e:
            self.get_logger().error(f'四元数转换失败: {e}')
            return

        # 发布四元数消息
        fused_imu = Imu()
        fused_imu.header = imu_msg.header  # 保持时间戳一致
        fused_imu.orientation.x = quat[0]
        fused_imu.orientation.y = quat[1]
        fused_imu.orientation.z = quat[2]
        fused_imu.orientation.w = quat[3]
        # 其他字段保持默认值（0）
        self.imu_quat_pub.publish(fused_imu)

        # 发布欧拉角消息
        euler_msg = Vector3()
        euler_msg.x = euler_deg[0]  # roll (始终为0)
        euler_msg.y = euler_deg[1]  # pitch (始终为0)
        euler_msg.z = euler_deg[2]  # yaw (从Z轴角速度积分得到)
        self.imu_euler_pub.publish(euler_msg)

        # 定期打印信息
        if self.msg_count % 20 == 0:
            self.get_logger().info(
                f"欧拉角 (度): roll={euler_deg[0]:.2f}, pitch={euler_deg[1]:.2f}, yaw={euler_deg[2]:.2f}"
            )

def main(args=None):
    rclpy.init(args=args)
    imu_filter_node = ImuZAxisFilter()
    try:
        rclpy.spin(imu_filter_node)
    except KeyboardInterrupt:
        imu_filter_node.get_logger().info('用户中断，关闭节点')
    finally:
        imu_filter_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()