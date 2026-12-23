import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from sensor_msgs.msg import Image
from geometry_msgs.msg import Pose
from cv_bridge import CvBridge, CvBridgeError

WHITE_LOWER = np.array([15, 80, 80])   # HSV黄色低阈值
WHITE_UPPER = np.array([35, 255, 255])# HSV黄色高阈值
GAUSS_KERNEL = (5, 5)                 # 高斯模糊核
MORPH_KERNEL = np.ones((5, 5), np.uint8) # 形态学操作核
MIN_AREA = 100                        # 最小轮廓面积
MAX_AREA = 10000                      # 最大轮廓面积
CIRCULARITY_THRESH = 0.7              # 圆形度阈值

class WhiteBallDetectNode(Node):
    def __init__(self):
        super().__init__('white_ball_detect_node')
        self.get_logger().info('白色小球识别节点已启动！')
        
        # 初始化CvBridge：实现ROS Image <-> OpenCV Mat互转
        self.bridge = CvBridge()
        
        # 1. 订阅摄像头图像话题 /camera/image_raw
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,  # 图像回调函数（核心处理）
            10  # 消息队列大小
        )
        
        # 2. 发布识别结果可视化图像（可选，用于调试）
        self.result_img_pub = self.create_publisher(
            Image,
            '/object_detect/result_image',
            10
        )
        
        # 3. 发布小球坐标位置（x=像素x, y=像素y, z=面积）
        self.object_pose_pub = self.create_publisher(
            Pose,
            '/object_pose',
            10
        )

    def detect_white_ball(self, image):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        blur = cv2.GaussianBlur(hsv, GAUSS_KERNEL, 0)
        mask = cv2.inRange(blur, WHITE_LOWER, WHITE_UPPER)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, MORPH_KERNEL)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        ball_centers = []
        ball_areas = []   # 新增：存储每个小球的面积
        result = image.copy()
        
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if not (MIN_AREA < area < MAX_AREA):
                continue
            perimeter = cv2.arcLength(cnt, True)
            if perimeter == 0:
                continue
            circularity = 4 * np.pi * area / (perimeter ** 2)
            if circularity < CIRCULARITY_THRESH:
                continue
            
            M = cv2.moments(cnt)
            if M["m00"] == 0:
                continue
            cX = int(M["m10"] / M["m00"])
            cY = int(M["m01"] / M["m00"])
            
            # 保存坐标和对应面积
            ball_centers.append((cX, cY))
            ball_areas.append(area)
            
            # 可视化绘制
            cv2.drawContours(result, [cnt], -1, (0, 255, 0), 2)
            cv2.circle(result, (cX, cY), 5, (0, 0, 255), -1)
            cv2.putText(result, f"({cX},{cY}) Area:{area:.1f}", (cX-60, cY-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
        
        return result, ball_centers, ball_areas

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f"ROS图像转OpenCV失败：{e}")
            return
        
        # 调用小球识别函数，获取标注结果、坐标、面积
        result_image, ball_centers, ball_areas = self.detect_white_ball(cv_image)
        
        # 发布识别结果可视化图像
        try:
            ros_result_img = self.bridge.cv2_to_imgmsg(result_image, "bgr8")
            self.result_img_pub.publish(ros_result_img)
        except CvBridgeError as e:
            self.get_logger().error(f"OpenCV图像转ROS发布失败：{e}")
        
        # 处理小球坐标+面积，发布/object_pose话题
        if ball_centers:
            cX, cY = ball_centers[0]
            area = ball_areas[0]  # 取出对应小球面积
            
            self.get_logger().info(f"检测到白色小球 | 像素坐标：({cX},{cY}) | 面积：{area:.2f}")
            
            # 构造Pose消息：x=像素x, y=像素y, z=面积
            pose_msg = Pose()
            pose_msg.position.x = float(cX)
            pose_msg.position.y = float(cY)
            pose_msg.position.z = float(area)  # 面积存入z轴
            
            self.object_pose_pub.publish(pose_msg)
            self.get_logger().info(f"已发布目标位姿：x={cX}, y={cY}, z(面积)={area:.2f}")
        else:
            self.get_logger().warn("未检测到白色小球，暂不发布/object_pose话题！")

def main(args=None):
    rclpy.init(args=args)
    node = WhiteBallDetectNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("接收到键盘中断，节点即将关闭...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()