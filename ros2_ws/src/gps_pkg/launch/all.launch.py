#launch dengan wili : 
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    pkg = 'gps_pkg'

    return LaunchDescription([

        # 0. Splitter: buka port fisik SEKALI, share ke virtual port
        #    /tmp/ttyGPS_ros (buat readserial) & /tmp/ttyGPS_gui (buat full.py)
        ExecuteProcess(
            cmd=['ros2', 'run', pkg, 'wilisplitter'],
            output='screen',
        ),

        # 1. Baca serial (via virtual port) → publish /gps/fix, /imu/mag, /compass/heading
        #    Nunggu 2 detik biar splitter sempat bikin virtual port dulu
        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package=pkg,
                    executable='wiliserial',
                    name='SensorBridgeNode',
                    output='screen',
                    parameters=[{
                        'port': '/tmp/ttyGPS_ros',
                        'baudrate': 115200,
                    }],
                ),
            ],
        ),

        # 1b. GUI dashboard full.py (baca virtual port satunya lagi)
        TimerAction(
            period=2.5,
            actions=[
                ExecuteProcess(
                    cmd=['ros2', 'run', pkg, 'wilifull'],
                    output='screen',
                ),
            ],
        ),

        # 2. Moving average filter → subscribe /gps/fix, publish /gps/filtered
        Node(
            package=pkg,
            executable='wilifilter',
            name='GpsMovingAverageNode',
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
