import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # 获取功能包的路径（确保功能包已正确安装或在工作空间中）
    matroscar_description_path = get_package_share_directory('matroscar_description')
    # 拼接URDF文件的完整路径（包含文件名）
    urdf_file_name = 'matroscar_twowheel_arm.urdf'  # 替换为你的URDF文件名
    matroscar_model_path = os.path.join(matroscar_description_path, 'urdf', urdf_file_name)
    
    # 声明URDF路径参数
    declare_model_path_arg = launch.actions.DeclareLaunchArgument(
        name='model', 
        default_value=str(matroscar_model_path),
        description='matrosarm机器人URDF文件的绝对路径'
    )
    
    # 从URDF文件生成机器人描述参数
    robot_description = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.Command(['cat ', launch.substitutions.LaunchConfiguration('model')]),
        value_type=str
    )
    
    # 机器人状态发布节点
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )
    
    # 关节状态发布节点
    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher_gui',  # 替换为带GUI的包
        executable='joint_state_publisher_gui',  # 对应可执行文件
        name='joint_state_publisher_gui',  # 显式命名节点
        output='screen'
    )
    
    return launch.LaunchDescription([
        declare_model_path_arg,
        joint_state_publisher_node,
        robot_state_publisher_node,
    ])