#launch hanya gps
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    pkg = 'gps_pkg'

    return LaunchDescription([

        Node(
            package=pkg,
            executable='wiliserial',
            name='SensorBridgeNode',
            output='screen',
        ),

        # 2. Moving average filter → subscribe /gps/fix, publish /gps/filtered
        Node(
            package=pkg,
            
            executable='wilifilter',
            name='wilifilter',
            output='screen',
            parameters=[{
                'window_size': 10,
                'motion_threshold': 0.5,
            }],
        ),

        # 3. GUI dual map → subscribe /gps/filtered + /compass/heading
        Node(
            package=pkg,
            executable='wilimap',
            name='GPSNode',
            output='screen',
        ),

        # Node buat quaternion, untuk upload heading khusus derajat :
        Node(
            package=pkg,
            executable='wiliquaternion',
            name='QuatToHeadingNode',
            output='screen',
            parameters=[{
                'dead_band': 0.5,  # derajat minimum untuk update
            }]
        ),

        Node(
            package='imu_complementary_filter',
            executable='complementary_filter_node',
            name='ComplementaryFilterROS',
            output='screen',
            parameters=[{
                'use_mag': True,
                'publish_tf': False,
                'gain_acc':           0.2,
                'gain_mag':           0.2,
                'do_adaptive_gain':   False,
                'do_bias_estimation': True,
            }],
        ),
    ])