#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Pose
from std_msgs.msg import Bool
import time

class VisionFollowNode(Node):
    """
    严格流程：
    1. 机械臂初始化
    2. 第一次稳定识别小球 → 对准 X325±10 → 对准后等待
    3. 等待后自动前进
    4. 识别不到小球 → 调整机械臂
    5. 机械臂调整完 ≥1s 后，再次稳定识别小球 → 停车
    """

    def __init__(self):
        super().__init__('Vision_follow')

        # ================= 核心参数 =================
        self.target_x = 325.0
        self.x_tolerance = 10.0
        self.turn_speed = 0.1
        self.forward_speed = 0.2

        # 三个阈值 分开独立设置
        self.detect1_threshold = 4      # 第一次识别阈值
        self.detect2_threshold = 4     # 第二次识别阈值
        self.lost_threshold    = 5      # 小球消失阈值

        self.arm_wait_seconds = 1.0     # 机械臂动作完至少等1秒才允许停车

        # ================= 状态 =================
        self.object_detected     = False
        self.arm_command_sent    = False
        self.function_active     = True

        self.first_detect_done   = False    # 第一次识别完成
        self.align_done         = False    # 对准完成
        self.arm_done_time       = 0.0      # 机械臂调整完成时间

        self.detect1_count = 0
        self.detect2_count = 0
        self.lost_count    = 0

        self.last_detected_x = self.target_x

        # ================= 发布订阅 =================
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm_pose_pub = self.create_publisher(Pose, '/arm_pose', 10)
        self.vision_back_bool_pub = self.create_publisher(Bool, '/vision_back_bool', 10)

        self.object_pose_sub = self.create_subscription(
            Pose, '/object_pose', self.object_pose_callback, 10
        )

        self.set_arm_initial_pose()
        self.stop_car()
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info("视觉跟踪节点已启动")

    def set_arm_initial_pose(self):
        arm_pose = Pose()
        arm_pose.position.x = 180.0
        arm_pose.position.y = 0.0
        arm_pose.position.z = 280.0
        arm_pose.orientation.x = 0.0
        arm_pose.orientation.y = 0.0
        self.arm_pose_pub.publish(arm_pose)
        self.get_logger().info("机械臂已设初始姿态")

    def object_pose_callback(self, msg):
        if not self.function_active:
            return
        self.object_detected = True
        self.last_detected_x = msg.position.x

    def timer_callback(self):
        if not self.function_active:
            self.object_detected = False
            return

        # ========== 阶段1：第一次稳定识别 ==========
        if not self.first_detect_done:
            if self.object_detected:
                self.detect1_count += 1
                if self.detect1_count >= self.detect1_threshold:
                    self.first_detect_done = True
                    self.get_logger().info("第一次稳定识别到小球，开始对准")
            else:
                self.detect1_count = 0
                self.stop_car()

        # ========== 阶段2：对准 & 前进 ==========
        else:
            if self.object_detected:
                self.lost_count = 0

                # --- 二次识别停车（必须等机械臂完1s）---
                if self.arm_command_sent:
                    now = time.time()
                    if now - self.arm_done_time >= self.arm_wait_seconds:
                        self.detect2_count += 1
                        if self.detect2_count >= self.detect2_threshold:
                            self.stop_car()
                            self.function_active = False
                            self.arm_command_sent = False
                            self.vision_back_bool_pub.publish(Bool(data=True))
                            self.get_logger().info("二次识别到小球，已停车")
                    else:
                        self.detect2_count = 0

                # --- 还没发机械臂：对准 & 前进 ---
                else:
                    self.detect2_count = 0
                    if not self.align_done:
                        cmd = Twist()
                        if abs(self.last_detected_x - self.target_x) > self.x_tolerance:
                            cmd.angular.z = -self.turn_speed if self.last_detected_x > self.target_x else self.turn_speed
                            self.cmd_vel_pub.publish(cmd)
                        else:
                            self.stop_car()
                            self.align_done = True
                            self.get_logger().info("已对准，等待前进")
                    else:
                        cmd = Twist()
                        cmd.linear.x = self.forward_speed
                        self.cmd_vel_pub.publish(cmd)

            # ========== 没检测到小球 ==========
            else:
                self.detect1_count = 0
                self.detect2_count = 0
                self.lost_count += 1

                if self.lost_count >= self.lost_threshold and not self.arm_command_sent:
                    self.send_arm_command()
                    self.arm_command_sent = True
                    self.arm_done_time = time.time()
                    self.get_logger().info("小球消失，已调整机械臂")

                # 继续前进
                cmd = Twist()
                cmd.linear.x = self.forward_speed
                self.cmd_vel_pub.publish(cmd)

        self.object_detected = False

    def send_arm_command(self):
        arm_pose = Pose()
        arm_pose.position.x = 300.0
        arm_pose.position.y = 0.0
        arm_pose.position.z = 170.0
        arm_pose.orientation.x = 90.0
        arm_pose.orientation.y = 0.0
        self.arm_pose_pub.publish(arm_pose)
        self.get_logger().info("已发送机械臂目标姿态")

    def stop_car(self):
        self.cmd_vel_pub.publish(Twist())

    def reset_function(self):
        self.function_active = True
        self.arm_command_sent = False
        self.first_detect_done = False
        self.align_done = False
        self.detect1_count = 0
        self.detect2_count = 0
        self.lost_count = 0
        self.arm_done_time = 0.0
        self.stop_car()
        self.get_logger().info("已重置所有状态")

def main(args=None):
    rclpy.init(args=args)
    node = VisionFollowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_car()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()