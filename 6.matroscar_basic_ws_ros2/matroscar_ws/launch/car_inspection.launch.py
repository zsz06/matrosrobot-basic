from launch import LaunchDescription
import launch
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import TimerAction

def generate_launch_description():
    laser = get_package_share_directory('ldlidar')
    description = get_package_share_directory('matroscar_description')
    navigation = get_package_share_directory('matroscar_navigation2')

    action_node_matroscar_base = Node(
        package='matroscar_base_py',
        executable='matroscar_diff_base',
        output='log'
        )
    
    action_node_imu_filter = Node(
        package='imu_filter_py',
        executable='imu_filter',
        output='log'
        )
    
    action_node_odometry = Node(
        package='odometry_py',
        executable='odom_twowheel',
        output='log'
        )
    
    action_node_odom2tf = Node(
        package='odometry_py',
        executable='odom2tf',
        output='log'
    )

    action_node_inspection = TimerAction(
        period=8.0,  # 延迟5秒
        actions=[
            Node(
                package='matroscar_inspection_py',
                #executable='matroscar_inspection',
                executable='inspection_car',
                output='screen'
            )
        ]
    )

    action_node_camera = TimerAction(
        period=5.0,  # 延迟3秒
        actions=[
            Node(
                package='camera_py',
                executable='camera_bringup',
                output='log'
            )
        ]
    )


    action_node_description = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [ description, '/launch','/matroscar_description.launch.py'
        ])
    )
    
    action_node_laser = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [ laser, '/launch','/ld14p.launch.py'
        ])
    )

    action_node_navigation = TimerAction(
        period=5.0,  # 延迟5秒
        actions=[
            launch.actions.IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [navigation, '/launch', '/navigation2.launch.py']
                )
            )
        ]
    )        

    return LaunchDescription([
        #actions动作
        action_node_matroscar_base,
        action_node_imu_filter,
        action_node_odometry,
        action_node_odom2tf,
        action_node_laser,
        action_node_description,
        action_node_navigation,
        action_node_inspection,
        action_node_camera
    ])
