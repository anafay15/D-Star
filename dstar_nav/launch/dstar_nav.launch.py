from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    robot_base_frame = LaunchConfiguration('robot_base_frame')
    inflation_radius = LaunchConfiguration('inflation_radius')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robot_base_frame', default_value='base_footprint'),
        DeclareLaunchArgument('inflation_radius', default_value='0.25'),

        Node(
            package='dstar_nav',
            executable='dstar_planner',
            name='dstar_lite_planner_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'robot_base_frame': robot_base_frame,
                'inflation_radius': inflation_radius,
                'map_frame': 'map',
                'treat_unknown_as_lethal': True,
                'replan_period': 0.5,
                'goal_tolerance': 0.15,
            }],
        ),
        Node(
            package='dstar_nav',
            executable='dstar_tracker',
            name='diff_drive_tracker',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'robot_base_frame': robot_base_frame,
                'map_frame': 'map',
                'lookahead_distance': 0.25,
                'search_window': 20,
                'goal_tolerance': 0.1,
                'goal_slowdown_radius': 0.5,
            }],
        ),
    ])
