#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np

class WhiteSquareAnalyzer(Node):
    def __init__(self):
        super().__init__('white_square_analyzer')
        
        # 创建CV桥接器
        self.bridge = CvBridge()
        
        # 订阅图像话题（ROS2 订阅方式）
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10  # QoS队列深度
        )
        
        # 初始化统计变量
        self.total_width = 0
        self.total_height = 0
        self.square_count = 0
        
        self.get_logger().info("White square analyzer node started!")

    def image_callback(self, data):
        try:
            # ROS2图像转OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(data, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f"CV Bridge Error: {e}")
            return
        
        # ---------------------- 图像预处理 ----------------------
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        _, binary = cv2.threshold(gray, 240, 255, cv2.THRESH_BINARY)
        
        kernel = np.ones((3, 3), np.uint8)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        
        # ---------------------- 轮廓检测 ----------------------
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        # 重置统计
        self.total_width = 0
        self.total_height = 0
        self.square_count = 0
        
        for contour in contours:
            x, y, w, h = cv2.boundingRect(contour)
            if w > 5 and h > 5:
                self.total_width += w
                self.total_height += h
                self.square_count += 1
                
                # 绘制矩形
                cv2.rectangle(cv_image, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.putText(cv_image, f"{w}x{h}", (x, y - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        
        # ---------------------- 计算平均值 ----------------------
        if self.square_count > 0:
            avg_width = self.total_width / self.square_count
            avg_height = self.total_height / self.square_count
            
            self.get_logger().info(f"检测到 {self.square_count} 个白色方块")
            self.get_logger().info(f"平均宽度 (x方向像素): {avg_width:.2f}")
            self.get_logger().info(f"平均高度 (y方向像素): {avg_height:.2f}")
        else:
            self.get_logger().warn("未检测到有效白色方块")
        
        # 显示图像
        cv2.imshow("White Squares Detection", cv_image)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = WhiteSquareAnalyzer()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("节点被中断")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()