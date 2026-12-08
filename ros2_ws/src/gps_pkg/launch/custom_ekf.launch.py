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
    use_dummy = LaunchConfiguration('use_dummy')
    pos_var   = LaunchConfiguration('pos_var')

    return LaunchDescription([
        DeclareLaunchArgument('use_dummy', default_value='false',
                              description='Aktifkan node odomdummy (true/false)'),
        DeclareLaunchArgument('pos_var', default_value='16.0',
                              description='Kovariansi GPS pos_var (misal 4.0, 16.0, 36.0)'),

        # TF static
        static_tf('imu_link'),
        static_tf('gps_link'),
        static_tf('compass_link'),

        # 1. Driver Serial Sensor (Arduino -> ROS 2)
        Node(
            package='gps_pkg',
            executable='readserial',
            name='sensor_bridge_node',
            output='screen',
            parameters=[{'port': '/dev/ttyACM0', 'baudrate': 115200}],
        ),

        # 2. Node EKF Kustom Buatan Sendiri (Murni Python, Tanpa robot_localization / Nav2)
        Node(
            package='gps_pkg',
            executable='custom_ekf',
            name='custom_ekf_node',
            output='screen',
            parameters=[{
                'pos_var': pos_var,
                'yaw_var': 0.03,
                'predict_rate': 20.0,
            }],
        ),

        # 3. Odometri Dummy (Opsi jika use_dummy:=true)
        Node(
            package='gps_pkg',
            executable='odomdummy',
            name='odomdummy',
            output='screen',
            parameters=[{
                'distance': 900.0,
                'v_max': 1.1,
                'auto_start': 15.0,
            }],
            condition=IfCondition(use_dummy),
        ),

        # 4. GUI Peta
        Node(
            package='gps_pkg',
            executable='mappp',
            name='GPSNode',
            output='screen',
        ),
    ])
