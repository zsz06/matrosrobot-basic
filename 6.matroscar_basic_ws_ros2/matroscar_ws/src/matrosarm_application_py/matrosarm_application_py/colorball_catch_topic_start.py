import rclpy
from rclpy.node import Node
import time
from collections import deque
from geometry_msgs.msg import Pose
from std_msgs.msg import Bool

# 机械臂初始位姿（xyzdo）：X300 Y0 Z170 d0 o0
INIT_X = 300.0
INIT_Y = 0.0
INIT_Z = 170.0
INIT_D = 90.0
INIT_O = 0.0
UP_D = 0.0
CLAMP_O = 1.0            # 爪夹闭合时的o值

# 目标稳定性检测配置
STABLE_DURATION = 3.0    # 目标稳定持续时间（秒）
POS_TOLERANCE = 5.0      # xy允许浮动范围（mm）
POSE_QUEUE_MAXLEN = 30   # 缓存的位姿数量（按10Hz订阅，30个对应3秒）

# 抓取流程参数
Z_DOWN_DIST = 180.0       # 抓取时z轴下降距离（mm）
Z_UP_DIST = 80.0         # 抓取后z轴抬升距离（mm）
X_PLACE_POSE = 0.0
Y_PLACE_POSE = 300.0
STEP_DELAY = 3.5        # 各抓取步骤间的延迟（秒，给机械臂运动时间）

class GrabState:
    INIT = 0          # 初始化：等待信号
    WAIT_OBJECT = 1   # 等待目标：订阅/object_pose，检测稳定性
    EXECUTE_GRAB = 2  # 执行抓取：按步骤发布位姿指令
    GRAB_DONE = 3     # 抓取完成：复位到等待状态

class VisionGrabNode(Node):
    def __init__(self):
        super().__init__('vision_grab_node')
        self.get_logger().info('视觉抓取控制节点已启动！')
        
        # 初始化状态机、位姿缓存、目标标志
        self.current_state = GrabState.INIT
        self.object_pose_queue = deque(maxlen=POSE_QUEUE_MAXLEN)
        self.target_pose = None
        
        # 允许运行标志：默认不运行
        self.allow_run = False
        # 新增：标记是否已经完成过机械臂初始化
        self.arm_initialized = False
        
        # 1. 订阅启动信号 /vision_back_bool (Bool)
        self.vision_back_bool_sub = self.create_subscription(
            Bool,
            '/vision_back_bool',
            self.vision_back_bool_callback,
            10
        )
        
        # 2. 订阅目标物体位姿
        self.object_pose_sub = self.create_subscription(
            Pose,
            '/object_pose',
            self.object_pose_callback,
            10
        )
        
        # 3. 发布机械臂控制指令
        self.arm_pose_pub = self.create_publisher(
            Pose,
            '/arm_pose',
            10
        )
        
        # 【重要修改】启动时不发布初始位姿，只等待信号
        self.get_logger().info('===== 节点已就绪，等待 /vision_back_bool = True 信号启动 =====')

    def vision_back_bool_callback(self, msg: Bool):
        # 收到 False：强制停止
        if not msg.data:
            self.get_logger().info('收到停止信号 False，暂停所有抓取流程！')
            self.allow_run = False
            self.current_state = GrabState.INIT
            # 停止时回到初始位姿
            self.publish_arm_pose(INIT_X, INIT_Y, INIT_Z, INIT_D, INIT_O)
            return

        # 收到 True：启动流程
        self.get_logger().info('收到启动信号 True，开始初始化机械臂...')
        self.allow_run = True
        
        # 只在第一次收到True时发布初始位姿（避免重复运动）
        if not self.arm_initialized:
            self.publish_arm_pose(INIT_X, INIT_Y, INIT_Z, INIT_D, INIT_O)
            self.get_logger().info(f"已发布初始位姿：xyzdo=({INIT_X},{INIT_Y},{INIT_Z},{INIT_D},{INIT_O})")
            time.sleep(STEP_DELAY)
            self.arm_initialized = True
        
        # 进入等待目标状态
        self.current_state = GrabState.WAIT_OBJECT
        self.get_logger().info('✅ 机械臂初始化完成，开始等待目标物体...')

    def publish_arm_pose(self, x, y, z, d, o):
        pose_msg = Pose()
        pose_msg.position.x = x
        pose_msg.position.y = y
        pose_msg.position.z = z
        pose_msg.orientation.x = d
        pose_msg.orientation.y = o
        pose_msg.orientation.z = 0.0
        pose_msg.orientation.w = 0.0
        self.arm_pose_pub.publish(pose_msg)
        self.get_logger().info(f"发布/arm_pose指令：xyzdo=({x:.1f},{y:.1f},{z:.1f},{d:.1f},{o:.1f})")

    def is_object_stable(self):
        if len(self.object_pose_queue) < POSE_QUEUE_MAXLEN:
            return False
        
        # 提取XY
        x_list = [p.position.x for p in self.object_pose_queue]
        y_list = [p.position.y for p in self.object_pose_queue]
        
        x_range = max(x_list) - min(x_list)
        y_range = max(y_list) - min(y_list)
        
        # 判断XY稳定
        is_stable = (x_range <= POS_TOLERANCE) and (y_range <= POS_TOLERANCE)
        if is_stable:
            self.target_pose = Pose()
            self.target_pose.position.y = -(350 - (sum(x_list) / len(x_list))) /(64.0/25.0)
            self.target_pose.position.x = (330 - (sum(y_list) / len(y_list))) /(64.0/25.0)
        
            self.get_logger().info(
                f"检测到目标稳定！xy浮动：x={x_range:.1f}, y={y_range:.1f} ≤ {POS_TOLERANCE}mm"
            )
            self.get_logger().info(f"目标位姿（平均）：x={self.target_pose.position.x:.1f}, y={self.target_pose.position.y:.1f}")
        return is_stable

    def object_pose_callback(self, msg):
        # 未允许运行 或 不是等待目标状态 → 直接返回
        if not self.allow_run or self.current_state != GrabState.WAIT_OBJECT:
            return
        
        self.object_pose_queue.append(msg)
        
        if self.is_object_stable():
            self.current_state = GrabState.EXECUTE_GRAB
            self.execute_grab_process()

    def execute_grab_process(self):
        if self.target_pose is None:
            self.get_logger().error("目标位姿为空，无法执行抓取！")
            self.current_state = GrabState.WAIT_OBJECT
            return
        
        try:
            target_x = self.target_pose.position.x + INIT_X 
            target_y = self.target_pose.position.y + INIT_Y 
            self.publish_arm_pose(target_x, target_y, INIT_Z, INIT_D, INIT_O)
            time.sleep(STEP_DELAY)

            z_down = INIT_Z - Z_DOWN_DIST
            self.publish_arm_pose(target_x, target_y, z_down, INIT_D, INIT_O)
            time.sleep(STEP_DELAY)

            self.publish_arm_pose(target_x, target_y, z_down, INIT_D, CLAMP_O)
            self.get_logger().info("爪夹已闭合，完成抓取！")
            time.sleep(STEP_DELAY)

            z_up = z_down + Z_UP_DIST
            self.publish_arm_pose(target_x, target_y, z_up, INIT_D, CLAMP_O)
            time.sleep(STEP_DELAY)

            self.publish_arm_pose(X_PLACE_POSE, Y_PLACE_POSE, z_up, INIT_D, CLAMP_O)
            time.sleep(STEP_DELAY)           
            self.publish_arm_pose(X_PLACE_POSE, Y_PLACE_POSE, z_down, INIT_D, CLAMP_O)
            time.sleep(STEP_DELAY) 
            self.publish_arm_pose(X_PLACE_POSE, Y_PLACE_POSE, z_down, INIT_D, INIT_O)
            time.sleep(STEP_DELAY) 
            self.publish_arm_pose(X_PLACE_POSE, Y_PLACE_POSE, z_up, INIT_D, INIT_O)
            time.sleep(STEP_DELAY)          

            self.publish_arm_pose(INIT_X, INIT_Y, INIT_Z, INIT_D, INIT_O)
            self.get_logger().info("抓取流程执行完毕！已回到初始位姿，等待下一次目标...")

        except Exception as e:
            self.get_logger().error(f"抓取流程执行失败：{str(e)}，已复位到初始位姿！")
            self.publish_arm_pose(INIT_X, INIT_Y, INIT_Z, INIT_D, INIT_O)
        finally:
            self.object_pose_queue.clear()
            self.target_pose = None
            self.current_state = GrabState.WAIT_OBJECT

def main(args=None):
    rclpy.init(args=args)
    node = VisionGrabNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("接收到键盘中断，节点即将关闭！机械臂回到初始位姿...")
        node.publish_arm_pose(INIT_X, INIT_Y, INIT_Z, INIT_D, INIT_O)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()