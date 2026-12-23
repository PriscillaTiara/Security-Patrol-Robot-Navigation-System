# custom_ekf.launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
    # use_dummy = LaunchConfiguration('use_dummy')
    pos_var   = LaunchConfiguration('pos_var')

    return LaunchDescription([
        # DeclareLaunchArgument('use_dummy', default_value='false',
        #                       description='Aktifkan node odomdummy (true/false)'),
        DeclareLaunchArgument('pos_var', default_value='16.0',
                              description='Kovariansi GPS pos_var (misal 4.0, 16.0, 36.0)'),

        # TF static
        static_tf('imu_link'),
        static_tf('gps_link'),
        static_tf('compass_link'),

        # 1. Driver sensor (STM32/Arduino -> ROS 2), offset yaw dipasang di sumber
        Node(
            package='gps_pkg',
            executable='readserial',
            name='sensor_bridge_node',
            output='screen',
            parameters=[{
                'stm_ip': '192.168.0.50',
                'wheel_radius': 0.1365,   #
                'track_width': 0.53,      #
                'enc_cpr': 537.6,
                'odom_scale': 1.55,
                'yaw_sign': 1.0,
                'yaw_offset_deg': 90.0,
                'mag_yaw_sign': 1.0,
                'mag_yaw_offset_deg': 0.0,
            }],
        ),

        # 1b. Joystick -> /joy (dipakai readserial untuk menyetir robot)
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            parameters=[{
                'device_id': 0,
                'autorepeat_rate': 20.0,   # WAJIB: agar stick yang ditahan tetap dianggap aktif
            }],
        ),

        Node(
            package='gps_pkg',
            executable='custom_ekf',
            name='custom_ekf_node',
            output='screen',
            parameters=[{
                'pos_var': pos_var,
                'pos_cov_scale': 1.0,
                'yaw_var': 0.015,
                'predict_rate': 20.0,
                'q_xy_rate': 0.8,
                'q_yaw_rate': 0.1,
                'odom_scale': 1.0,
                'use_odom': True,
            }],
        ),

        Node(
            package='gps_pkg',
            executable='quaternion',
            name='heading_truth_node',
            output='screen',
        ),

        # 4. Odometri dummy (hanya kalau use_dummy:=true)
        # Node(
        #     package='gps_pkg',
        #     executable='odomdummy',
        #     name='odomdummy',
        #     output='screen',
        #     parameters=[{
        #         'distance': 900.0,
        #         'v_max': 1.1,
        #         'auto_start': 15.0,
        #     }],
        #     condition=IfCondition(use_dummy),
        # ),

        # 5. GUI peta
        Node(
            package='gps_pkg',
            executable='mappp',
            name='GPSNode',
            output='screen',
        ),
    ])