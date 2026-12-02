import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(get_package_share_directory('mapping'), 'rviz', 'map.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        # Gazebo topics -> ROS topics ("[" means one way, from Gazebo to ROS)
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/depth_camera@sensor_msgs/msg/Image[gz.msgs.Image',
                        '/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']),
        Node(package='mapping', executable='mapping_node', output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
