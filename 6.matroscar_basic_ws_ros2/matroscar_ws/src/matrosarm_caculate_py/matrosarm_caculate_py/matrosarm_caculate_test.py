import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
import select
import sys

# 机械臂DH参数（全局常量，方便修改）
D_1 = 66.5
D_2 = 180
D_3 = 180
D_4 = 128
# 关节名称
JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
PUBLISH_FREQ = 20  # 20Hz发布
INPUT_CHECK_FREQ = 0.5  # 0.5秒检测一次终端输入

JOINT_LIMITS = [
    [-2.356, 2.356],       
    [-0.2358, 1.5708],  
    [-1.815, 1.815],    
    [-1.5708, 1.5708],   
    [-math.pi, math.pi],      
    [-math.pi, math.pi]        
]

class MatrosarmCaculate(Node):
    def __init__(self):
        super().__init__('matrosarm_caculate')
        self.get_logger().info('Matrosarm Caculate Node Initialized!')        
        
        self.joint_states_pub = self.create_publisher(
            JointState, 
            '/joint_states', 
            10  
        )

        self.latest_joint_rads = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        
        # 定时器1：处理终端输入（低频率）
        self.create_timer(INPUT_CHECK_FREQ, self.read_terminal_goal)
        # 定时器2：持续发布JointState（高频率，核心改造）
        self.create_timer(1.0 / PUBLISH_FREQ, self.publish_joint_state)
        
        self.get_logger().info(f"已启动持续发布（{PUBLISH_FREQ}Hz），请输入目标点位（x y z 爪夹姿态 爪夹开合（如200 0 0 1 1），输入q退出）：")

    def check_joint_limits(self, joint_rads):
        if len(joint_rads) != len(JOINT_LIMITS):
            self.get_logger().error("角度校验失败：关节数量与限位数量不匹配")
            return False
        
        is_valid = True
        for i in range(len(joint_rads)):
            min_rad, max_rad = JOINT_LIMITS[i]
            joint_angle = joint_rads[i]
            # 校验是否超出限位
            if not (min_rad - 1e-6 <= joint_angle <= max_rad + 1e-6):  # 浮点误差容错
                is_valid = False
                # 转角度打印，更直观
                min_deg = math.degrees(min_rad)
                max_deg = math.degrees(max_rad)
                current_deg = math.degrees(joint_angle)
                self.get_logger().error(
                    f"关节{JOINT_NAMES[i]}角度超限！允许范围[{min_deg:.1f}, {max_deg:.1f}]°，当前{current_deg:.1f}°"
                )
        return is_valid

    def calculate_joint_angles(self, x, y, z, d, o):
        try:
            r = math.sqrt(x ** 2 + y ** 2)  # x-y平面径向长度
            beta = math.sqrt((r - D_1) ** 2 + z ** 2)  # 大臂小臂运动平面合长度

            if beta < 1e-6:
                self.get_logger().error("错误：机械臂处于奇异位形，末端在底座中心正上方！")
                return None
            min_reach = abs(D_2 - D_3)
            max_reach = D_2 + D_3
            if beta < min_reach or beta > max_reach:
                self.get_logger().error(
                    f"错误：末端超出工作空间！可达范围[{min_reach:.2f}, {max_reach:.2f}]mm，当前beta={beta:.2f}mm"
                )
                return None

            theta1 = -math.atan2(y, x)
            theta3 = math.pi - math.acos((D_2**2 + D_3**2 - beta**2) / (2 * D_2 * D_3))
            theta2 = math.pi/2 - math.acos((beta**2 + D_2**2 - D_3**2) / (2 * D_2 * beta)) - math.atan2(z, r - D_1)
            theta4 = math.pi/2 - (2*math.pi - (math.pi - theta3) - (math.pi - theta2)) + math.radians(d)
            
            if o == 0:
                theta5 = 0
                theta6 = 0
            else:    
                theta5 = -0.006
                theta6 = -0.006


            joint_rads = [theta1, theta2, theta3, theta4, theta5, theta6]

            if not self.check_joint_limits(joint_rads):
                self.get_logger().error("解算角度超出物理限位，放弃更新关节角度！")
                return None

            self.get_logger().info(
                f"解算成功 | 角度(°)：theta1={math.degrees(theta1):.2f}, theta2={math.degrees(theta2):.2f}, "
                f"theta3={math.degrees(theta3):.2f}, theta4={math.degrees(theta4):.2f}"
            )
            return joint_rads

        except Exception as e:
            self.get_logger().error(f"解算失败：{str(e)}")
            return None

    def publish_joint_state(self):
        joint_msg = JointState()
        joint_msg.header.stamp = self.get_clock().now().to_msg()
        joint_msg.header.frame_id = "base_link"          # 基坐标系（和机器人模型一致）
        joint_msg.name = JOINT_NAMES                     # 关节名称
        joint_msg.position = self.latest_joint_rads      # 使用最新关节角度
        joint_msg.velocity = []                          # 速度暂不设置
        joint_msg.effort = []                            # 力矩暂不设置
        # 持续发布
        self.joint_states_pub.publish(joint_msg)


    def read_terminal_goal(self):
        if sys.stdin in select.select([sys.stdin], [], [], 0)[0]:
            input_str = sys.stdin.readline().strip()
            if not input_str:
                return
            if input_str.lower() in ["q", "quit", "exit"]:
                self.get_logger().info("接收到退出指令，节点即将关闭...")
                rclpy.shutdown()
                return
            try:
                x, y, z, d, o = map(float, input_str.split())
                self.get_logger().info(f"接收到目标点位：x={x:.2f}, y={y:.2f}, z={z:.2f} (mm) 爪夹姿态={d:.2f} 爪夹开合={o:.2f}")
                joint_rads = self.calculate_joint_angles(x, y, z, d, o)
                if joint_rads is not None:
                    self.latest_joint_rads = joint_rads
            except ValueError:
                self.get_logger().warn("输入格式错误！请输入：x y z 爪夹姿态 爪夹开合（如200 0 0 1 1），单位mm，输入q退出")


def main():
    rclpy.init(args=None)
    node = MatrosarmCaculate()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("接收到键盘中断，节点关闭...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()