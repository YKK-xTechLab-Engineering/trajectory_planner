from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Set up paths to parameter and RViz configuration files
    trajectory_planner_pkg = get_package_share_directory('trajectory_planner')
    bspline_planner_param = os.path.join(trajectory_planner_pkg, 'cfg', 'bspline_interactive', 'bspline_planner_param.yaml')
    occupancy_map_param = os.path.join(trajectory_planner_pkg, 'cfg', 'bspline_interactive', 'occupancy_map.yaml')
    rviz_config_file = os.path.join(trajectory_planner_pkg, 'rviz', 'bspline_interactive.rviz')

    return LaunchDescription([
        # Declare simulation time parameter
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (gazebo) clock if true'
        ),

        # Launch the bspline_node with its parameters
        Node(
            package='trajectory_planner',
            executable='bspline_node',
            name='bspline_node',
            output='screen',
            parameters=[
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
                bspline_planner_param,
                occupancy_map_param
            ]
        ),

        # Launch RViz with the specified configuration file
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            arguments=['-d', rviz_config_file],
            output='screen'
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=["0", "0", "0", "0", "0", "0", "mapm", "map"]
        )
    ])
