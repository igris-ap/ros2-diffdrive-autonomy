"""Sim + EKF + slam_toolbox (online async mapping) + RViz showing the map.

    ros2 launch diffbot_navigation mapping.launch.py
    ros2 launch diffbot_navigation mapping.launch.py gui:=false rviz:=false   # headless

TF: map -> odom (slam_toolbox) -> base_footprint (ekf_node) -> robot links.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav = get_package_share_directory('diffbot_navigation')
    desc = get_package_share_directory('diffbot_description')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    # The sim's own RViz is off: its fixed frame is odom and it has no map display.
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc, 'launch', 'sim.launch.py')),
        launch_arguments={'gui': gui, 'rviz': 'false'}.items(),
    )

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[os.path.join(nav, 'config', 'slam_toolbox.yaml'), {'use_sim_time': True}],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(nav, 'rviz', 'mapping.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo client'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        sim,
        slam,
        rviz_node,
    ])
