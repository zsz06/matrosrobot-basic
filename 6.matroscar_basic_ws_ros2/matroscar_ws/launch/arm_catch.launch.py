from launch import LaunchDescription
import launch
from launch_ros.actions import Node
from launch.actions import TimerAction
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    description = get_package_share_directory('matroscar_description')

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
    
    action_node_arm_catch = TimerAction(
        period=4.0,  
        actions=[  
            Node(
                package='matrosarm_application_py',
                executable='colorball_catch',
                output='screen'
            )
        ]
    )   

    action_node_description = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [ description, '/launch','/matroscar_description.launch.py'
        ]),
        launch_arguments={'gui': 'False'}.items()
    )
    

    return LaunchDescription([
        #actions动作
        action_node_matrosarm_base,
        action_node_description,
        action_node_matrosarm_calculate,
        action_node_arm_catch, 
        action_node_camera_bringup,
        action_node_ball_detect
    ])
