from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from sensor_msgs.msg import Image
from cv_bridge import CvBridge  # 用于ROS图像和OpenCV图像转换
import rclpy
from rclpy.duration import Duration
import cv2
import os
import time
import subprocess  
import sys

# 全局变量（用于图像回调）
latest_image = None
bridge = CvBridge()

def image_callback(msg):
    """图像订阅回调函数，保存最新图像"""
    global latest_image
    try:
        # 将ROS Image消息转换为OpenCV格式（BGR）
        latest_image = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
    except Exception as e:
        print(f"图像转换失败: {e}")

def capture_and_save_image(waypoint_num, save_dir="/home/zsz/matroscar_ws/src/matroscar_inspection_py/image"):
    global latest_image
    # 创建保存目录
    if not os.path.exists(save_dir):
        os.makedirs(save_dir)
    
    # 等待图像数据（最多5秒）
    timeout = 5.0
    start_time = time.time()
    while latest_image is None and (time.time() - start_time) < timeout:
        rclpy.spin_once(navigator, timeout_sec=0.1)  # 处理回调
        print("等待图像数据...")
    
    if latest_image is None:
        print(f"警告：航点{waypoint_num}未获取到图像，跳过保存")
        return
    
    # 保存图像
    img_path = os.path.join(save_dir, f"waypoint_{waypoint_num}.jpg")
    cv2.imwrite(img_path, latest_image)
    print(f"航点{waypoint_num}图像已保存至: {img_path}")
    
    # 重置图像缓存（可选）
    latest_image = None

def run_ai_test_script():
    ws_path = os.path.expanduser("~/matroscar_ws")
    script_path = os.path.join("/home/zsz/matroscar_ws/src/matroscar_inspection_py/matroscar_inspection_py/image_safety_evaluation.py")
    
    # 检查脚本是否存在
    if not os.path.exists(script_path):
        print(f"错误：找不到脚本文件 {script_path}")
        return False
    
    try:
        cmd = [
            "bash", "-c",
            f"source {ws_path}/install/setup.bash && python3 {script_path}"
        ]
        print(f"执行命令: {' '.join(cmd)}")
        
        # 运行脚本并捕获输出
        result = subprocess.run(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=300  # 设置超时时间（5分钟），可根据需要调整
        )
        
        # 打印脚本输出
        print("\nia_test.py 输出:")
        print("标准输出:")
        print(result.stdout)
        
        if result.stderr:
            print("标准错误:")
            print(result.stderr)
        
        if result.returncode == 0:
            print("\nia_test.py 程序运行成功完成！")
            return True
        else:
            print(f"\n错误：ia_test.py 运行失败，返回码: {result.returncode}")
            return False
            
    except subprocess.TimeoutExpired:
        print(f"\n错误：ia_test.py 运行超时（超过300秒）")
        return False
    except Exception as e:
        print(f"\n错误：运行ia_test.py时发生异常: {str(e)}")
        return False

def main():
    global navigator
    rclpy.init()
    navigator = BasicNavigator()
    navigator.waitUntilNav2Active()

    # 订阅图像话题
    image_sub = navigator.create_subscription(
        Image,
        "/camera/image_raw", 
        image_callback,
        10  # 队列大小
    )

    # 创建点集
    goal_poses = []
    # 航点1: (-2.0, -7.0)
    goal_pose1 = PoseStamped()
    goal_pose1.header.frame_id = 'map'
    goal_pose1.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose1.pose.position.x = -2.0
    goal_pose1.pose.position.y = -7.0
    goal_pose1.pose.orientation.w = -1.0
    goal_poses.append(goal_pose1)

    # 航点2: (-1.0, -7.0)
    goal_pose2 = PoseStamped()
    goal_pose2.header.frame_id = 'map'
    goal_pose2.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose2.pose.position.x = -1.8
    goal_pose2.pose.position.y = -7.0
    goal_pose2.pose.orientation.w = 0.0
    goal_poses.append(goal_pose2)

    # 航点3: (0.0, 0.0)
    goal_pose3 = PoseStamped()
    goal_pose3.header.frame_id = 'map'
    goal_pose3.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose3.pose.position.x = 0.0
    goal_pose3.pose.position.y = 0.0
    goal_pose3.pose.orientation.w = 0.0
    goal_poses.append(goal_pose3)
    
    # 航点4: (4.0, 0.0)
    goal_pose4 = PoseStamped()
    goal_pose4.header.frame_id = 'map'
    goal_pose4.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose4.pose.position.x = 3.5
    goal_pose4.pose.position.y = 0.0
    goal_pose4.pose.orientation.w = 0.0
    goal_poses.append(goal_pose4)

    # 航点5: (0.0, 0.0)
    goal_pose5 = PoseStamped()
    goal_pose5.header.frame_id = 'map'
    goal_pose5.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose5.pose.position.x = 0.0
    goal_pose5.pose.position.y = 0.0
    goal_pose5.pose.orientation.w = 0.0
    goal_poses.append(goal_pose5) 

    # 逐个导航到航点，每个航点到达后拍摄图片
    for idx, goal_pose in enumerate(goal_poses, start=1):
        print(f"\n开始导航到航点{idx}")
        # 发送单个航点目标
        navigator.goToPose(goal_pose)
        
        # 等待导航完成
        while not navigator.isTaskComplete():
            feedback = navigator.getFeedback()
            if feedback:
                navigator.get_logger().info(f'前往航点{idx}中，剩余距离: {feedback.distance_remaining:.2f}米')
            #rclpy.spin_once(navigator, timeout_sec=0.1)  # 处理图像回调
        
        # 检查导航结果
        result = navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            navigator.get_logger().info(f'到达航点{idx}')
            # 到达航点后拍摄并保存图片
            rclpy.spin_once(navigator, timeout_sec=0.1)  # 处理图像回调
            capture_and_save_image(idx)
        elif result == TaskResult.CANCELED:
            navigator.get_logger().warn(f'航点{idx}导航被取消，跳过拍摄')
            break
        elif result == TaskResult.FAILED:
            navigator.get_logger().error(f'航点{idx}导航失败，跳过拍摄')
            break
        else:
            navigator.get_logger().error(f'航点{idx}导航状态无效，跳过拍摄')
            break

    # 最终结果汇总
    navigator.get_logger().info('所有航点导航完成（或中途终止）')

    # 清理资源
    navigator.destroy_subscription(image_sub)
    navigator.destroy_node()

    # 运行ia_test.py
    run_ai_test_script()

    rclpy.shutdown()

if __name__ == '__main__':
    main()