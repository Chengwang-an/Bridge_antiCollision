from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    pkg_name = 'tanwaylidar_view'

    config_path = get_package_share_directory(pkg_name)

    return LaunchDescription([

        # ================= 雷达1 =================
        Node(
            package='tanwaylidar_view',
            namespace='lidar1',
            executable='TanwayLidar_MainNode',
            name='TanwayLidar_MainNode',
            parameters=[{
                'LidarType': 20,
                'ConnectType': 'on-line',
                'topic': '/lidar1/pointcloud',
                'imu_topic': '/lidar1/imu',
                'LocalHost': '192.168.1.100',
                'LocalPointloudPort': 5600,
                'LocalDIFPort': 5700,
                'LocalIMUPort': 5700,
                'LidarHost': '192.168.1.51',
                'AlgoTablePath': os.path.join(config_path, 'config', 'algo_table.json'),
                'SerialRingTypeConfigPath': os.path.join(config_path, 'config', 'serial_ring_type_config.json'),
                'CoreHorAngleOffsetL': 0.0,
                'CoreHorAngleOffsetR': 0.0,
                'CoreVerAngleOffsetL': 0.0,
                'CoreVerAngleOffsetR': 0.0,
                'MirrorVerAngleOffsetA': 0.0,
                'MirrorVerAngleOffsetB': 0.0,
                'MirrorVerAngleOffsetC': 0.0,
                'MirrorHorAngleOffsetA': 0.0,
                'MirrorHorAngleOffsetB': 0.0,
                'MirrorHorAngleOffsetC': 0.0,
                'FrameTimeStampType': "last_point",
                'UseLidarClock': True,
                'CycleCountFrameSplit': False,
                'UseTimeWindow': False,
                'DistanceMin' : 0.0,
                'DistanceMax' : 200.0                
            }],
            output='screen'
        ),

        # ================= 雷达2 =================
        Node(
            package='tanwaylidar_view',
            namespace='lidar2',
            executable='TanwayLidar_MainNode',
            name='TanwayLidar_MainNode',
            parameters=[{
                'LidarType': 20,
                'ConnectType': 'on-line',
                'topic': '/lidar2/pointcloud',
                'imu_topic': '/lidar2/imu',
                'LocalHost': '192.168.1.100',
                'LocalPointloudPort': 6600,
                'LocalDIFPort': 6700,
                'LocalIMUPort': 6700,
                'LidarHost': '192.168.1.52',
                'AlgoTablePath': os.path.join(config_path, 'config', 'algo_table.json'),
                'SerialRingTypeConfigPath': os.path.join(config_path, 'config', 'serial_ring_type_config.json'),
                'CoreHorAngleOffsetL': 0.0,
                'CoreHorAngleOffsetR': 0.0,
                'CoreVerAngleOffsetL': 0.0,
                'CoreVerAngleOffsetR': 0.0,
                'MirrorVerAngleOffsetA': 0.0,
                'MirrorVerAngleOffsetB': 0.0,
                'MirrorVerAngleOffsetC': 0.0,
                'MirrorHorAngleOffsetA': 0.0,
                'MirrorHorAngleOffsetB': 0.0,
                'MirrorHorAngleOffsetC': 0.0,
                'FrameTimeStampType': "last_point",
                'UseLidarClock': True,
                'CycleCountFrameSplit': False,
                'UseTimeWindow': False,
                'DistanceMin' : 0.0,
                'DistanceMax' : 200.0  
            }],
            output='screen'
        ),

        # ================= 雷达3 =================
        Node(
            package='tanwaylidar_view',
            namespace='lidar3',
            executable='TanwayLidar_MainNode',
            name='TanwayLidar_MainNode',
            parameters=[{
                'LidarType': 20,
                'ConnectType': 'on-line',
                'topic': '/lidar3/pointcloud',
                'imu_topic': '/lidar3/imu',
                'LocalHost': '192.168.1.100',
                'LocalPointloudPort': 7600,
                'LocalDIFPort': 7700,
                'LocalIMUPort': 7700,
                'LidarHost': '192.168.1.53',
                'AlgoTablePath': os.path.join(config_path, 'config', 'algo_table.json'),
                'SerialRingTypeConfigPath': os.path.join(config_path, 'config', 'serial_ring_type_config.json'),
                'CoreHorAngleOffsetL': 0.0,
                'CoreHorAngleOffsetR': 0.0,
                'CoreVerAngleOffsetL': 0.0,
                'CoreVerAngleOffsetR': 0.0,
                'MirrorVerAngleOffsetA': 0.0,
                'MirrorVerAngleOffsetB': 0.0,
                'MirrorVerAngleOffsetC': 0.0,
                'MirrorHorAngleOffsetA': 0.0,
                'MirrorHorAngleOffsetB': 0.0,
                'MirrorHorAngleOffsetC': 0.0,
                'FrameTimeStampType': "last_point",
                'UseLidarClock': True,
                'CycleCountFrameSplit': False,
                'UseTimeWindow': False,
                'DistanceMin' : 0.0,
                'DistanceMax' : 200.0  
            }],
            output='screen'
        ),

        # ================= RViz =================
        Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2',
            arguments=[
                '-d',
                os.path.join(config_path, 'rviz', 'show.rviz')
            ]
        ),

    ])
