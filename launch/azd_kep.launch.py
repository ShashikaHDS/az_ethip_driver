import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg = get_package_share_directory('az_ethip_driver')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(pkg, 'config', 'azd_kep.yaml')),
        DeclareLaunchArgument('ip_address', default_value='192.168.1.242'),
        Node(
            package='az_ethip_driver',
            executable='azd_kep_node.py',
            name='azd_kep_node',
            output='screen',
            parameters=[
                LaunchConfiguration('config'),
                {'ip_address': LaunchConfiguration('ip_address')},
            ],
        ),
    ])
