from launch import LaunchDescription
import launch
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    laser = get_package_share_directory('ldlidar')
    description = get_package_share_directory('matroscar_description')
    slam_map = get_package_share_directory('slam_toolbox')

    action_node_matrosarm_base = Node(
        package='matrosarm_base_py',
        executable='matrosarm_base',
        output='screen'
        )
    
    action_node_matrosarm_calculate = Node(
        package='matrosarm_caculate_py',
        executable='matrosarm_caculate',
        output='screen'
        )
    
    action_node_camera_bringup = Node(
        package='camera_py',
        executable='camera_bringup',
        output='screen'
        )    
    
    action_node_ball_detect = Node(
        package='camera_application_py',
        executable='colorball_detect',
        output='screen'
        )

    action_node_description = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [ description, '/launch','/matroscar_description.launch.py'
        ])
    )

    return LaunchDescription([
        #actions动作
        action_node_description,
        action_node_camera_bringup,
        action_node_matrosarm_calculate,
        action_node_matrosarm_base,
        action_node_ball_detect
    ])
