import rclpy
from rclpy.node import Node
#from geometry_msgs.msg import Twist
#from sensor_msgs.msg import Imu
#from std_msgs.msg import Header
import serial


class Stm32TestNode(Node):
    def __init__(self,node_name='stm32_test_node'):
        super().__init__('stm32_test_node')
        
        self.get_logger().info('stm32_test_node node initialized')
        
        
        # 串口连接
        self.ser = None
        self.connect_ser()
        
        
    def connect_ser(self):
        """连接到串口"""
        try:
            self.ser = serial.Serial(port='/dev/ttyCH343USB0', baudrate=115200, timeout=0.1)
            self.get_logger().info(f"Serial port opened: {self.ser.is_open}")
        except Exception as e:
            self.get_logger().error(f"Failed to open serial port: {e}")
            self.ser = None
            
    
    
    def send_data_callback(self, msg):
        """发送速度指令到串口"""
        if not self.ser or not self.ser.is_open:
            return
            
        try:
            
            # 创建命令
            cmd = bytearray()
            
            cmd.append(0x02)
            cmd.append(0x00)
            #角速度
            cmd.append(0x00)
            cmd.append(0x00)
            
            # 发送命令
            self.ser.write(cmd)
        except Exception as e:
            self.get_logger().error(f"Error sending data: {e}")
    
    def destroy_node(self):
        """关闭节点和串口"""
        self.get_logger().info('Destroying stm32_test_node node')
        if self.ser and self.ser.is_open:
            self.ser.close()
        super().destroy_node()

def main():
    rclpy.init()
    node = None
    try:
        # 实例化时传入节点名
        node = Stm32TestNode(node_name="stm32_test_node")
        # 节点的主要逻辑
        rclpy.spin(node)
    except Exception as e:
        print(f"Error: {e}")
    finally:
        # 仅当 node 存在且为有效节点时，销毁节点
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()