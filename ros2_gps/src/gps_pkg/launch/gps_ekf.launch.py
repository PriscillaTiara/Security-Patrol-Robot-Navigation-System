#gps_ekf.launch.py
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition  

def static_tf(child):
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=f'tf_base_to_{child}',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--yaw', '0', '--pitch', '0', '--roll', '0',
                   '--frame-id', 'base_link',
                   '--child-frame-id', child],
    )

def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('gps_pkg'), 'config', 'ekf.yaml')

    params_file = LaunchConfiguration('params_file')
    use_dummy = LaunchConfiguration('use_dummy')  

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_dummy', default_value='false'),  
        static_tf('imu_link'),
        static_tf('gps_link'),
        static_tf('compass_link'),

        Node(
            package='gps_pkg',
            executable='readserial',
            name='sensor_bridge_node',
            output='screen',
            parameters=[{'port': '/dev/ttyACM0', 'baudrate': 115200}],
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[params_file],
        ),

        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform',
            output='screen',
            parameters=[params_file],
            remappings=[
                ('imu', '/imu/data_raw'),
                ('gps/fix', '/gps/fix'),
                ('odometry/filtered', '/odometry/filtered'),
            ]  
        ),     

        Node(
            package='gps_pkg',
            executable='odomdummy',
            name='odomdummy',
            output='screen',
            parameters=[{
                'distance+': 600.0,
                'v_max': 0.3,
                'auto_start': 15.0,
            }],
            
            condition=IfCondition(use_dummy),
        ),

        Node(
            package='gps_pkg',
            executable='mappp',
            name='GPSNode',
            output='screen',
        ),
        
    ])
