import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np

class CameraPublisher(Node):
    def __init__(self):
        super().__init__('camera_bringup')
        
        self.video_index = 0          # 摄像头索引
        self.frame_rate = 30          # 发布帧率
        self.qos_depth = 10           # QoS深度
        self.raw_img_topic = '/camera/image_raw'  # 矫正后图像的话题名
        self.frame_id = 'camera_link' # 坐标系ID
        self.encoding = 'bgr8'        # 图像编码（OpenCV默认bgr8）
        self.width = 640              # 设定分辨率宽
        self.height = 480             # 设定分辨率高
        # 你的摄像头内参矩阵K（3x3）
        self.K = [574.00474628 , 0., 354.82626548,
                  0., 574.59452506, 229.83641088,
                  0.,           0.,           1. 
                    ]
        # 你的摄像头畸变系数D（1x5）
        self.D = [-0.49483014, 0.39019183, -0.00057052,  -0.00075019,  -0.21720001]
      
        # 固定旋转矩阵R（单位矩阵）、投影矩阵P（基于内参，ROS视觉标准）
        self.R = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self.P = self.K + [0.0]
        self.bridge = CvBridge()  # CV-Bridge转换工具

        # 转换内参/畸变系数为numpy数组（用于cv2.undistort矫正）
        self.K_np = np.array(self.K, dtype=np.float32).reshape(3, 3)
        self.D_np = np.array(self.D, dtype=np.float32)

        self.raw_img_pub = self.create_publisher(Image, self.raw_img_topic, self.qos_depth)
        self.info_pub = self.create_publisher(CameraInfo, f"{self.raw_img_topic}/camera_info", self.qos_depth)

        # 初始化摄像头并设置分辨率
        self.cap = cv2.VideoCapture(self.video_index)
        if not self.cap.isOpened():
            self.get_logger().fatal(f"无法打开摄像头（索引：{self.video_index}）！请检查连接/是否被占用")
            raise Exception('Camera open failed')
        # 设置分辨率（部分摄像头不支持会自动适配）
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        # 获取实际生效的分辨率，打印适配提示
        self.actual_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.actual_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        if (self.actual_w, self.actual_h) != (self.width, self.height):
            self.get_logger().warn(f"摄像头分辨率适配：指定{self.width}x{self.height} → 实际{self.actual_w}x{self.actual_h}")

        # 预生成CameraInfo消息（只需初始化1次，后续仅更新时间戳）
        self.camera_info_msg = self._create_camera_info_msg()

        # 定时器：按设定帧率读取并发布（同步图像+内参，统一时间戳）
        self.timer = self.create_timer(1.0/self.frame_rate, self.camera_callback)

        # 启动成功日志
        self.get_logger().info("="*50)
        self.get_logger().info(f"摄像头节点启动成功！索引：{self.video_index}")
        self.get_logger().info(f"矫正后图像话题：{self.raw_img_topic}")
        self.get_logger().info(f"摄像头内参话题：{self.raw_img_topic}/camera_info")
        self.get_logger().info(f"实际分辨率：{self.actual_w}x{self.actual_h} | 发布帧率：{self.frame_rate}Hz")
        self.get_logger().info("按Ctrl+C退出节点")
        self.get_logger().info("="*50)

    def _create_camera_info_msg(self):
        """封装CameraInfo消息，ROS视觉标准格式"""
        info_msg = CameraInfo()
        info_msg.header.frame_id = self.frame_id
        info_msg.width = self.actual_w
        info_msg.height = self.actual_h
        info_msg.k = self.K
        info_msg.d = self.D
        info_msg.r = self.R
        info_msg.p = self.P
        info_msg.distortion_model = "plumb_bob"
        return info_msg

    def camera_callback(self):
        """定时器回调：读取摄像头→畸变矫正→同步发布矫正后图像+内参"""
        ret, frame = self.cap.read()
        if ret:
            # 获取统一时间戳（图像+内参保持同步，避免时间差）
            current_stamp = self.get_clock().now().to_msg()

            # 核心：图像畸变实时矫正
            undistorted_frame = cv2.undistort(
                frame,                  # 摄像头原始畸变帧
                self.K_np,              # 标定内参矩阵（numpy）
                self.D_np,              # 标定畸变系数（numpy）
                None,                   # 不使用新内参矩阵
                self.K_np               # 输出图像沿用原内参
            )

            # 转换矫正后图像为ROS Image消息
            raw_ros_img = self.bridge.cv2_to_imgmsg(undistorted_frame, encoding=self.encoding)
            raw_ros_img.header.stamp = current_stamp
            raw_ros_img.header.frame_id = self.frame_id
            self.raw_img_pub.publish(raw_ros_img)

            # 发布内参消息（仅更新时间戳，参数不变）
            self.camera_info_msg.header.stamp = current_stamp
            self.info_pub.publish(self.camera_info_msg)
        else:
            self.get_logger().warn("读取摄像头帧失败！请检查摄像头连接/是否被其他程序占用")

    def destroy_node(self):
        """节点销毁：优雅释放摄像头资源"""
        self.cap.release()
        cv2.destroyAllWindows()
        self.get_logger().info("摄像头资源已释放，节点正常退出")
        super().destroy_node()

def main(args=None):
    # ROS2初始化 + 运行节点 + 自旋
    rclpy.init(args=args)
    try:
        camera_node = CameraPublisher()
        rclpy.spin(camera_node)
    except Exception as e:
        print(f"节点启动失败：{str(e)}")
    finally:
        # 确保节点正常销毁+ROS2资源释放
        if 'camera_node' in locals():
            camera_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()