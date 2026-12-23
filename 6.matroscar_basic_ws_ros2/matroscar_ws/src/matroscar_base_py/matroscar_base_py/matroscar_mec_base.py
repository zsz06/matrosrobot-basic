import rclpy
from rclpy.node import Node
from rclpy.clock import Clock
from geometry_msgs.msg import Twist 
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import Imu
import serial
import struct
import threading
import time

class MatroscarBase(Node):
    def __init__(self):
        super().__init__('matroscar_base')
        
        self.get_logger().info('matroscar_base node initialized')

        # 数据缓冲区
        self.data_buffer = bytearray()
        # 帧头定义
        self.FRAME_HEADER = [0x5C, 0x6E]
        self.FRAME_TRAILER = 0x0D
        self.FRAME_LENGTH = 23
        self.msg_count = 0

        # 串口连接
        self.ser = None
        self.connect_ser()
        
        # 订阅速度指令
        self.vel_sub = self.create_subscription(Twist, '/cmd_vel', self.send_data_callback, 10)
        
        # 创建发布者
        self.vel_pub = self.create_publisher(Twist, '/matroscar/get_vel', 10)
        self.imu_quat_pub = self.create_publisher(Imu, '/imu_orientation', 10)
        self.imu_euler_pub = self.create_publisher(Vector3, '/imu_eulerangle', 10)
        
        # 启动接收数据线程
        self.receive_thread = threading.Thread(target=self.receive_data, daemon=True)
        self.receive_thread.start()

    def connect_ser(self):
        """连接到串口"""
        try:
            self.ser = serial.Serial(
                #port='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',
                port='/dev/ttyUSB0',
                baudrate=115200,
                timeout=0.1,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS
            )
            self.get_logger().info(f"Serial port opened: {self.ser.is_open}")
        except Exception as e:
            self.get_logger().error(f"Failed to open serial port: {e}")
            self.ser = None


    def find_frame_header(self):
        """在缓冲区中查找帧头位置"""
        for i in range(len(self.data_buffer) - 1):
            if (self.data_buffer[i] == self.FRAME_HEADER[0] and 
                self.data_buffer[i+1] == self.FRAME_HEADER[1]):
                return i
        return -1


    def receive_data(self):
        """接收并解析串口数据"""
        while rclpy.ok() and self.ser and self.ser.is_open:
            try:
                # 读取所有可用数据
                n = self.ser.in_waiting
                if n > 0:
                    self.data_buffer += self.ser.read(n)
                
                # 处理缓冲区中的数据
                while len(self.data_buffer) >= self.FRAME_LENGTH:
                    # 查找帧头
                    header_pos = self.find_frame_header()
                    
                    if header_pos == -1:
                        # 未找到帧头，清除缓冲区
                        self.data_buffer.clear()
                        self.get_logger().warn("No frame header found, clearing buffer")
                        break
                    
                    if header_pos > 0:
                        # 移除帧头前的无效数据
                        self.data_buffer = self.data_buffer[header_pos:]
                        self.get_logger().debug(f"Removed {header_pos} invalid bytes before header")
                    
                    # 检查是否有完整的帧
                    if len(self.data_buffer) < self.FRAME_LENGTH:
                        break
                    
                    # 检查帧尾
                    if self.data_buffer[self.FRAME_LENGTH - 1] != self.FRAME_TRAILER:
                        # 帧尾不正确，移除当前帧头继续查找
                        self.data_buffer = self.data_buffer[1:]
                        self.get_logger().warn("Invalid frame trailer, continuing search")
                        continue
                    
                    # 提取完整帧并解析
                    frame = self.data_buffer[:self.FRAME_LENGTH]
                    self.parse_data(frame)
                    
                    # 移除已处理的帧
                    self.data_buffer = self.data_buffer[self.FRAME_LENGTH:]
                
                time.sleep(0.001)  # 短暂休眠，降低CPU占用
            
            except Exception as e:
                self.get_logger().error(f"Error receiving data: {e}")
                # 发生错误时清空缓冲区，避免错误累积
                self.data_buffer.clear()
                time.sleep(0.1)


    def parse_data(self, data):
        """解析20字节的数据"""
        try:
            # 解析IMU数据
            euler_x = struct.unpack('h', data[2:4])[0]
            euler_y = struct.unpack('h', data[4:6])[0]
            euler_z = struct.unpack('h', data[6:8])[0]
        
            orientation_w = struct.unpack('h', data[8:10])[0]
            orientation_x = struct.unpack('h', data[10:12])[0]
            orientation_y = struct.unpack('h', data[12:14])[0]
            orientation_z = struct.unpack('h', data[14:16])[0]
        
            # 解析速度数据
            vx = struct.unpack('h', data[16:18])[0]
            vy = struct.unpack('h', data[18:20])[0]
            ang = struct.unpack('h', data[20:22])[0]

            # 发布速度信息
            twist = Twist()
            twist.linear.x = vx / 100.0
            twist.linear.y = vy / 100.0
            twist.angular.z = ang / 100.0
            self.vel_pub.publish(twist)
        
            # 发布IMU信息
            timestamp = Clock().now()   
        
            # 发布IMU四元数消息
            fused_imu = Imu()
            fused_imu.header.stamp = timestamp.to_msg()# 保持时间戳一致
            fused_imu.header.frame_id = "imu_link"
            fused_imu.orientation.x = orientation_x / 100.0
            fused_imu.orientation.y = orientation_y / 100.0
            fused_imu.orientation.z = orientation_z / 100.0
            fused_imu.orientation.w = orientation_w / 100.0
            self.imu_quat_pub.publish(fused_imu)

            # 发布IMU欧拉角消息
            euler_msg = Vector3()
            euler_msg.x = float(euler_x)  # roll 转float
            euler_msg.y = float(euler_y)  # pitch 转float
            euler_msg.z = float(euler_z)  # yaw 转float
            self.imu_euler_pub.publish(euler_msg)
            
            if self.msg_count % 50 == 0:
                self.get_logger().info(
                    f"欧拉角 (度): roll={euler_x:.2f}, pitch={euler_y:.2f}, yaw={euler_z:.2f}"
                )
            
        except Exception as e:
            self.get_logger().error(f"Error parsing data: {e}")


    def send_data_callback(self, msg):
        """发送速度指令到串口"""
        if not self.ser or not self.ser.is_open:
            return
            
        try:
            x_vel = msg.linear.x
            y_vel = msg.linear.y
            ang = msg.angular.z
            
            # 限制速度范围，防止溢出
            x_vel_clamped = max(min(x_vel, 327.67), -327.68)
            y_vel_clamped = max(min(y_vel, 327.67), -327.68)
            ang_clamped = max(min(ang, 327.67), -327.68)
            
            # 转换为整数并打包
            x_speed = bytearray(struct.pack('h', int(x_vel_clamped * 100)))
            y_speed = bytearray(struct.pack('h', int(y_vel_clamped * 100)))
            angular = bytearray(struct.pack('h', int(ang_clamped * 100)))
            
            # 创建命令
            cmd = bytearray()
            # 帧头
            cmd.append(0x5A)
            cmd.append(0x5B)
            # 线速度
            cmd.extend(x_speed)
            cmd.extend(y_speed)
            # 角速度
            cmd.extend(angular)
            # 帧尾
            cmd.append(0x0D)
            cmd.append(0x0A)
            
            # 发送命令
            self.ser.write(cmd)
            
        except Exception as e:
            self.get_logger().error(f"Error sending data: {e}")


    def destroy_node(self):
        """关闭节点和串口"""
        self.get_logger().info('Destroying matroscar_base node')
        if self.ser and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = MatroscarBase()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()