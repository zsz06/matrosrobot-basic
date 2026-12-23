import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose
import math

# 机械臂DH参数（全局常量，方便修改）
D_1 = 66.5
D_2 = 180
D_3 = 180
D_4 = 128
# 关节名称
JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
PUBLISH_FREQ = 20  # 20Hz持续发布/joint_states
# 关节限位（弧度，原逻辑保留）
JOINT_LIMITS = [
    [-2.356, 2.356],       # joint1
    [-0.2358, 1.5708],     # joint2
    [-1.815, 1.815],       # joint3
    [-1.5708, 1.5708],     # joint4
    [-math.pi, math.pi],    # joint5
    [-math.pi, math.pi]     # joint6
]

class MatrosarmCaculate(Node):
    def __init__(self):
        super().__init__('matrosarm_caculate')
        self.get_logger().info('Matrosarm Caculate Node Initialized! (Pose msg)')        
        
        # 发布/joint_states话题（机械臂关节状态，原逻辑保留）
        self.joint_states_pub = self.create_publisher(
            JointState, 
            '/joint_states', 
            10  
        )

        # 核心：订阅arm_pose话题，使用ROS2内置Pose消息
        self.arm_pose_sub = self.create_subscription(
            Pose,                
            '/arm_pose',          
            self.arm_pose_callback,  
            10                   
        )
        self.arm_pose_sub  

        self.latest_joint_rads = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # 初始关节角度
        
        # 定时器：20Hz持续发布关节状态（原逻辑保留）
        self.create_timer(1.0 / PUBLISH_FREQ, self.publish_joint_state)
        
        self.get_logger().info(f"已启动{PUBLISH_FREQ}Hz持续发布/joint_states！")
        self.get_logger().info(f"等待订阅【arm_pose】话题（Pose格式）：")
        self.get_logger().info(f"  position.x/y/z → 机械臂xyz(mm) | orientation.x → d(爪姿) | orientation.y → o(爪夹)")

    def check_joint_limits(self, joint_rads):
        if len(joint_rads) != len(JOINT_LIMITS):
            self.get_logger().error("角度校验失败：关节数量与限位数量不匹配")
            return False
        
        is_valid = True
        for i in range(len(joint_rads)):
            min_rad, max_rad = JOINT_LIMITS[i]
            joint_angle = joint_rads[i]
            if not (min_rad - 1e-6 <= joint_angle <= max_rad + 1e-6):
                is_valid = False
                min_deg = math.degrees(min_rad)
                max_deg = math.degrees(max_rad)
                current_deg = math.degrees(joint_angle)
                self.get_logger().error(
                    f"关节{JOINT_NAMES[i]}角度超限！允许[{min_deg:.1f}, {max_deg:.1f}]°，当前{current_deg:.1f}°"
                )
        return is_valid

    def calculate_joint_angles(self, x, y, z, d, o):
        try:
            r = math.sqrt(x ** 2 + y ** 2)  # x-y平面径向长度
            beta = math.sqrt((r - D_1) ** 2 + z ** 2)  # 大臂小臂运动平面合长度

            if beta < 1e-6:
                self.get_logger().error("错误：机械臂处于奇异位形，末端在底座中心正上方！")
                return None
            # 校验机械臂工作空间，避免超出可达范围
            min_reach = abs(D_2 - D_3)
            max_reach = D_2 + D_3
            if beta < min_reach or beta > max_reach:
                self.get_logger().error(
                    f"错误：末端超出工作空间！可达[{min_reach:.2f}, {max_reach:.2f}]mm，当前beta={beta:.2f}mm"
                )
                return None

            theta1 = -math.atan2(y, x)
            theta3 = math.pi - math.acos((D_2**2 + D_3**2 - beta**2) / (2 * D_2 * D_3))
            theta2 = math.pi/2 - math.acos((beta**2 + D_2**2 - D_3**2) / (2 * D_2 * beta)) - math.atan2(z, r - D_1)
            theta4 = math.pi/2 - (2*math.pi - (math.pi - theta3) - (math.pi - theta2)) + math.radians(d)

            if o == 0:
                theta5 = 0.0
                theta6 = 0.0
            else:    
                theta5 = -0.007
                theta6 = -0.007

            joint_rads = [theta1, theta2, theta3, theta4, theta5, theta6]
            if not self.check_joint_limits(joint_rads):
                self.get_logger().error("解算角度超出物理限位，放弃更新关节角度！")
                return None

            # 打印逆解结果，带单位更直观
            self.get_logger().info(
                f"逆解成功 | xyzdo=({x:.2f},{y:.2f},{z:.2f},{d:.2f},{o:.2f}) | "
                f"关节角度(°)：t1={math.degrees(theta1):.2f}, t2={math.degrees(theta2):.2f}, "
                f"t3={math.degrees(theta3):.2f}, t4={math.degrees(theta4):.2f}, "
                f"t5={math.degrees(theta5):.2f}, t6={math.degrees(theta6):.2f}"
            )
            return joint_rads

        except Exception as e:
            self.get_logger().error(f"逆解计算失败：{str(e)}")
            return None

    def publish_joint_state(self):
        joint_msg = JointState()
        joint_msg.header.stamp = self.get_clock().now().to_msg()
        joint_msg.header.frame_id = "base_link"  
        joint_msg.name = JOINT_NAMES            
        joint_msg.position = self.latest_joint_rads  
        joint_msg.velocity = []  
        joint_msg.effort = []    
        self.joint_states_pub.publish(joint_msg)

    def arm_pose_callback(self, msg):
        # 从Pose消息中解析xyzdo（按约定映射）
        x = msg.position.x    # 机械臂x坐标
        y = msg.position.y    # 机械臂y坐标
        z = msg.position.z    # 机械臂z坐标
        d = msg.orientation.x # 爪夹姿态d
        o = msg.orientation.y # 爪夹开合o
        self.get_logger().info(f"接收到arm_pose话题 | xyzdo=({x:.2f},{y:.2f},{z:.2f},{d:.2f},{o:.2f}) (mm)")
        
        # 调用逆解函数计算关节角度
        joint_rads = self.calculate_joint_angles(x, y, z, d, o)
        # 逆解成功则更新最新关节角度，失败保留上一状态（保证发布不中断）
        if joint_rads is not None:
            self.latest_joint_rads = joint_rads
        else:
            self.get_logger().warn("逆解失败，将继续发布上一次的关节角度！")


def main():
    rclpy.init(args=None)
    node = MatrosarmCaculate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("接收到键盘中断，节点即将关闭...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()