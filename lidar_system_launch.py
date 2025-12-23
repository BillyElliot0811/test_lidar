from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 1. Khai báo launch của RPLidar A1
    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rplidar_ros'),
                'launch',
                'rplidar_a1_launch.py'
            )
        )
    )

    # 2. Khai báo node lidar_reader của bạn
    reader_node = Node(
        package='lidar_reader',
        executable='lidar_reader_node',
        name='lidar_reader',
        output='screen'
    )

    return LaunchDescription([
        rplidar_launch,
        reader_node
    ])