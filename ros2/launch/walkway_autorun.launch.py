"""Autonomous run on the simulated walkway with the real robot's nodes.

Same nodes and parameters as keep_going_arcanain process_2 (hardware:=false).
Only the map, the path and the initial pose differ. decision_control_node reads
the keyboard, so start it in its own terminal as on the real robot:

    ros2 run decision_controller decision_control_node
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROS2_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_launch_description():
    emcl_dir = get_package_share_directory('emcl2')
    rviz_config = os.path.join(emcl_dir, 'rviz', 'nav2_default_view.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(ROS2_DIR, 'maps', 'walkway_50m.yaml')),
        DeclareLaunchArgument(
            'path_file', default_value=os.path.join(ROS2_DIR, 'paths', 'walkway_50m.csv')),

        # odom -> base_link and base_link -> laser
        IncludeLaunchDescription(AnyLaunchDescriptionSource(
            os.path.join(ROS2_DIR, 'launch', 'arcanain_robot_tf.launch.xml'))),

        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[{'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': ['map_server']}]),
        # The map frame starts at the robot, so the initial pose is zero.
        Node(package='emcl2', executable='emcl2_node', name='emcl2', output='screen',
             parameters=[os.path.join(emcl_dir, 'config', 'emcl2.param.yaml'),
                         {'initial_pose_x': 0.0, 'initial_pose_y': 0.0, 'initial_pose_a': 0.0}]),

        Node(package='sllidar_ros2', executable='perception_obstacle',
             name='perception_obstacle', output='screen'),
        Node(package='arcanain_simulator', executable='emcl_odom_pub', output='screen'),
        Node(package='path_smoother', executable='path_publisher', output='screen',
             parameters=[{'path_file': LaunchConfiguration('path_file')}]),
        Node(package='pure_pursuit_planner', executable='pure_pursuit_planner',
             output='screen', remappings=[('goal_status', 'emcl_gnss_1')]),

        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', rviz_config], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
