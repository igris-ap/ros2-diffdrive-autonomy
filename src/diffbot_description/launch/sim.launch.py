"""Start Gazebo with the room world, spawn diffbot, run the EKF, and optionally open RViz.

    ros2 launch diffbot_description sim.launch.py            # Gazebo GUI + RViz
    ros2 launch diffbot_description sim.launch.py gui:=false rviz:=false   # headless
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('diffbot_description')
    xacro_file = os.path.join(pkg, 'urdf', 'diffbot.urdf.xacro')
    world_file = os.path.join(pkg, 'worlds', 'room.world')
    rviz_file = os.path.join(pkg, 'rviz', 'diffbot.rviz')

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world_file, 'gui': gui}.items(),
    )

    # use_sim_time: every node must follow Gazebo's /clock, or TF lookups fail with
    # "extrapolation into the future" errors.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'diffbot', '-z', '0.02'],
        output='screen',
    )

    # Fuses wheel speeds + gyro; publishes /ekf/odom and the odom -> base_footprint TF.
    ekf = Node(
        package='diffbot_estimation',
        executable='ekf_node',
        parameters=[
            os.path.join(get_package_share_directory('diffbot_estimation'), 'config', 'ekf.yaml'),
            {'use_sim_time': True},
        ],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo client'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        gazebo,
        robot_state_publisher,
        spawn,
        ekf,
        rviz_node,
    ])
