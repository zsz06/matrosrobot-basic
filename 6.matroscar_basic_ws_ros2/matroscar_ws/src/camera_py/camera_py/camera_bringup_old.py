# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import argparse

class CameraPublisher(Node):
    def __init__(self, video_index=0):
        super().__init__('camera_bringup')
        
        # 初始化参数
        self.video_index = video_index
        self.bridge = CvBridge()  
        
        # 创建图像发布者（话题名：/camera/image_raw，标准图像话题）
        self.img_publisher = self.create_publisher(
            Image, 
            '/camera/image_raw',  # RViz2默认订阅此话题名
            10  # QoS深度（视频流建议10）
        )
        
        # 初始化摄像头
        self.cap = cv2.VideoCapture(self.video_index)
        if not self.cap.isOpened():
            self.get_logger().fatal(f"无法打开摄像头（索引：{video_index}）！请检查摄像头是否连接/未被占用")
            raise Exception('Camera open failed')
        self.get_logger().info(f"成功打开摄像头（索引：{video_index})")
        self.get_logger().info("发布话题：/camera/image_raw(可在RViz2中查看)")
        
        # 定时器1：30Hz读取并发布图像（视频流标准帧率）
        self.timer_pub = self.create_timer(1.0/30, self.camera_callback)
        
        # 定时器2：每5秒清理摄像头缓存（核心新增逻辑）
        self.timer_clean = self.create_timer(5.0, self.clean_camera_buffer)
        self.get_logger().info("已启用每5秒清理摄像头缓存功能")

    def camera_callback(self):
        """定时器回调：读取摄像头帧并发布ROS2图像话题"""
        ret, frame = self.cap.read()  # 读取帧
        if ret:
            # 将OpenCV图像（BGR格式）转换为ROS2 Image消息
            ros_img = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            # 设置时间戳和帧ID（RViz2显示需要）
            ros_img.header.stamp = self.get_clock().now().to_msg()
            ros_img.header.frame_id = "base_link"
            # 发布图像消息
            self.img_publisher.publish(ros_img)
        else:
            self.get_logger().warn("读取摄像头帧失败！")

    def clean_camera_buffer(self):
        """每5秒清理摄像头缓存：连续读取多帧并丢弃，清空缓冲区"""
        self.get_logger().info("开始清理摄像头缓存...")
        # 连续读取10帧并丢弃（确保清空缓冲区）
        for _ in range(10):
            self.cap.read()
        self.get_logger().info("摄像头缓存清理完成")

    def destroy_node(self):
        """节点销毁时释放摄像头资源"""
        self.cap.release()
        cv2.destroyAllWindows()
        self.get_logger().info("摄像头资源已释放")
        super().destroy_node()

def main(args=None):
    # 1. 解析命令行参数
    parser = argparse.ArgumentParser(description='ROS2 Camera Publisher Node')
    parser.add_argument('-i', '--id', type=int, default=0, help='摄像头索引（默认：0）')
    
    # 2. 初始化ROS2上下文
    rclpy.init(args=args)
    parsed_args = parser.parse_args(args=args)
    video_index = parsed_args.id

    # 3. 创建并运行节点
    try:
        camera_node = CameraPublisher(video_index=video_index)
        rclpy.spin(camera_node)  # 自旋节点保持运行
    except Exception as e:
        print(f"节点启动失败：{e}")
    finally:
        # 4. 销毁节点+关闭ROS2
        if 'camera_node' in locals():
            camera_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()