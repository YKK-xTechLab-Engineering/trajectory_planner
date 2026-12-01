from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get the package directory
    trajectory_planner_dir = get_package_share_directory('trajectory_planner')

    # Paths to configuration files
    planner_config = os.path.join(trajectory_planner_dir, 'cfg', 'planner_interactive.yaml')
    map_file = os.path.join(trajectory_planner_dir, 'map', 'box.bt')
    rviz_config = os.path.join(trajectory_planner_dir, 'rviz', 'poly_interactive.rviz')

    return LaunchDescription([
        # Declare arguments
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', description='Use simulation time (true/false)'
        ),

        # Poly RRT Goal Node
        Node(
            package='trajectory_planner',
            executable='poly_RRT_goal_node',
            name='poly_RRT_goal_node',
            output='screen',
            parameters=[{
                'use_sim_time': False
            },
            planner_config]
        ),

        # Octomap Server Node
        Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server_node',
            output='log',
            arguments=[map_file],
            parameters=[{
                'use_sim_time': False
            }]
        ),

        # RViz Node
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            arguments=['-d', rviz_config],
            output='screen'
        ),
    ])
