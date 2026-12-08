"""Mapping stack + A* planner + pure-pursuit controller. Click "2D Goal Pose" in RViz to drive there.

    ros2 launch diffbot_navigation navigation.launch.py
    ros2 launch diffbot_navigation navigation.launch.py gui:=false rviz:=false   # headless

Plans on the live slam_toolbox map, so goals must be in explored space (unknown = blocked).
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
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'mapping.launch.py')),
        launch_arguments={'gui': gui, 'rviz': 'false'}.items(),
    )

    planner = Node(
        package='diffbot_navigation',
        executable='planner_node',
        parameters=[os.path.join(nav, 'config', 'planner.yaml'), {'use_sim_time': True}],
        output='screen',
    )

    controller = Node(
        package='diffbot_navigation',
        executable='controller_node',
        parameters=[os.path.join(nav, 'config', 'controller.yaml'), {'use_sim_time': True}],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(nav, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo client'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        mapping,
        planner,
        controller,
        rviz_node,
    ])
