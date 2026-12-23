import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial
import time
import math

joint1_adjust = 0
joint2_adjust = 0
joint3_adjust = 0
joint4_adjust = 40
joint5_adjust = 0

class MatrosarmBase(Node):
    def __init__(self):
        super().__init__('matrosarm_base')
        #订阅/joint_states话题
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.send_data_callback,
            10)

        # 串口连接
        self.ser = None
        self.connect_ser()
        # 数据缓冲区
        self.data_buffer = bytearray()

    def connect_ser(self):
        # 2. 初始化串口（根据你的硬件修改端口、波特率）
        try:
            self.ser = serial.Serial(
                #port='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',
                port='/dev/ttyUSB1',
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


    def send_data_callback(self, msg):
        if not self.ser or not self.ser.is_open:
            return
            
        try:
        # 仅处理包含6个关节位置的消息
            #if len(msg.position) >= 6:
                # 提取前6个关节的position（保留3位小数，简化数据）
                joint_pos = [round(p, 3) for p in msg.position[:6]]
                # 格式化数据（示例："joint:1.104,-0.739,-0.756,0.357,-0.100,-0.100;\n"）
                data_str = f"joint:{joint_pos[0]},{joint_pos[1]},{joint_pos[2]},{joint_pos[3]},{joint_pos[4]},{joint_pos[5]};\n"
                self.get_logger().info(f"发送数据: {data_str.strip()}")
                joint1_degree = 1500+int(joint_pos[0]*(180/math.pi)*7.7) + joint1_adjust
                joint2_degree = 1500-int(joint_pos[1]*(180/math.pi)*7.7) + joint2_adjust
                joint3_degree = 1500+int(joint_pos[2]*(180/math.pi)*7.7) + joint3_adjust
                joint4_degree = 1500-int(joint_pos[3]*(180/math.pi)*7.7) + joint4_adjust
                joint5_degree = 1500-int(joint_pos[4]*100000) + joint5_adjust
                joint_speed = 1000
                self.get_logger().info(f'1')       
                # 帧头
                cmd_head = '{'
                #电机指令
                cmd1 = ('#001P'+str(max(0, min(joint1_degree, 3000)))+'T'+str(joint_speed)+'!')
                cmd2 = ('#002P'+str(max(850, min(joint2_degree, 1550)))+'T'+str(joint_speed)+'!')
                cmd3 = ('#003P'+str(max(700, min(joint3_degree, 2300)))+'T'+str(joint_speed)+'!')
                cmd4 = ('#004P'+str(max(800, min(joint4_degree, 2200)))+'T'+str(joint_speed)+'!')
                cmd5 = ('#005P'+str(max(500, min(joint5_degree, 3000)))+'T'+str(joint_speed)+'!')
                # 帧尾
                cmd_end = '}'
                # 组合命令
                cmd_all = (cmd_head+cmd1+cmd2+cmd3+cmd4+cmd5+cmd_end)
                # 创建命令
                cmd = bytearray(cmd_all.encode('utf-8'))
                # 发送命令
                self.ser.write(cmd)
            
        except Exception as e:
            self.get_logger().error(f"Error sending data: {e}")


def main():
    rclpy.init()
    node = MatrosarmBase()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()