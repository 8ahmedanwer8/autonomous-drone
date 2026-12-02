from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Mapping (with RViz) plus the planner. Click "2D Goal Pose" in RViz to send the drone.
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('mapping'), 'launch', 'mapping.launch.py']))),
        Node(package='planning', executable='planner_node', output='screen'),
    ])
