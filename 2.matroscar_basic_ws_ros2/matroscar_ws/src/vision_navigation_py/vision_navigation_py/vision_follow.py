#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Pose
import time

class VisionFollowNode(Node):
    def __init__(self):
        super().__init__('Vision_follow')

        # ================= 核心参数 =================
        self.target_x = 325.0          # 目标中心X
        self.x_tolerance = 10.0        # X方向允许误差
        self.turn_speed = 0.12         # 转向速度
        self.forward_speed = 0.22      # 前进速度
        self.backward_speed = -0.15    # 后退速度（负值）

        self.detect_threshold = 6      # 稳定识别阈值（防抖）
        self.size_scale_min = 0.95     # 小于初始值的95% → 前进
        self.size_scale_max = 1.05     # 大于初始值的105% → 后退

        # ================= 状态 =================
        self.object_detected = False
        self.last_detected_x = self.target_x
        self.last_detected_size = 0.0  # 小球当前大小
        self.initial_size = 0.0        # 初始大小（第一次稳定识别后赋值）
        self.detect_count = 0          # 连续识别计数
        self.first_detect_done = False # 第一次稳定识别完成

        # ================= 发布订阅 =================
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm_pose_pub = self.create_publisher(Pose, '/arm_pose', 10)

        self.object_pose_sub = self.create_subscription(
            Pose, '/object_pose', self.object_pose_callback, 10
        )

        # 机械臂只执行一次初始化
        self.set_arm_initial_pose()
        self.stop_car()

        # 50ms 循环控制
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info("视觉跟随节点已启动（居中+大小跟随）")

    def set_arm_initial_pose(self):
        #机械臂只初始化
        arm_pose = Pose()
        arm_pose.position.x = 180.0
        arm_pose.position.y = 0.0
        arm_pose.position.z = 280.0
        arm_pose.orientation.x = 1.0
        arm_pose.orientation.y = 0.0
        self.arm_pose_pub.publish(arm_pose)
        self.get_logger().info("机械臂已完成初始化")

    def object_pose_callback(self, msg):
        """接收视觉识别的小球 X 和 大小（position.z 作为大小）"""
        self.object_detected = True
        self.last_detected_x = msg.position.x
        self.last_detected_size = msg.position.z  # 假设大小在 z 字段

    def timer_callback(self):
        twist = Twist()

        # 没有检测到小球 → 直接停车
        if not self.object_detected:
            self.detect_count = 0
            self.stop_car()
            self.object_detected = False
            return

        # 稳定识别计数
        self.detect_count += 1

        # ============== 第一次稳定识别：记录初始大小 ==============
        if not self.first_detect_done:
            if self.detect_count >= self.detect_threshold:
                self.initial_size = self.last_detected_size
                self.first_detect_done = True
                self.get_logger().info(f"首次稳定识别，初始大小：{self.initial_size:.2f}")

        # ============== 已完成初始化：执行转向 + 前后跟随 ==============
        else:
            # ---------------- 1. 转向控制（保持居中） ----------------
            if abs(self.last_detected_x - self.target_x) > self.x_tolerance:
                # 偏右 → 左转；偏左 → 右转
                twist.angular.z = -self.turn_speed if self.last_detected_x > self.target_x else self.turn_speed
            else:
                twist.angular.z = 0.0

            # ---------------- 2. 前后控制（根据大小） ----------------
            current_size = self.last_detected_size
            if current_size > 0 and self.initial_size > 0:
                scale = current_size / self.initial_size

                if scale < self.size_scale_min:
                    # 小球变小 → 距离远 → 前进
                    twist.linear.x = self.forward_speed
                elif scale > self.size_scale_max:
                    # 小球变大 → 距离近 → 后退
                    twist.linear.x = self.backward_speed
                else:
                    # 大小合适 → 停止前后
                    twist.linear.x = 0.0

            self.cmd_vel_pub.publish(twist)

        # 重置检测标志，等待下一帧
        self.object_detected = False

    def stop_car(self):
        self.cmd_vel_pub.publish(Twist())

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