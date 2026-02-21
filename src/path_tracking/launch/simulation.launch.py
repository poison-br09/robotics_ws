import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_share = get_package_share_directory('path_tracking')
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'config.rviz')
    
    # Common Parameters
    waypoints = '[[0.0, 0.0], [2.0, 1.0], [4.0, 0.0], [4.0, 3.0], [1.0, 3.0], [0.0, 0.0]]'
    obstacles = '[[2.0, 0.5], [3.0, 1.5], [1.5, 2.5]]'
    
    trajectory_node = Node(
        package='path_tracking',
        executable='trajectory_node',
        name='trajectory_node',
        output='screen',
        parameters=[{
            'waypoints': waypoints,
            'smoothing_factor': 0.0,
            'resolution': 0.05,
            'max_v': 0.5,
            'max_w': 1.0,
            'max_a': 0.5,
            'profile_type': 'trapezoidal'
        }]
    )
    
    controller_node = Node(
        package='path_tracking',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{
            'lookahead_distance': 0.4,
            'max_v': 0.5,
            'max_w': 1.0,
            'k_rep': 0.5, # APF Repulsive gain
            'obs_radius': 0.5 # Obstacle radius of influence
        }]
    )
    
    simulator_node = Node(
        package='path_tracking',
        executable='simulator_node',
        name='simulator_node',
        output='screen'
    )
    
    visualization_node = Node(
        package='path_tracking',
        executable='visualization_node',
        name='visualization_node',
        output='screen',
        parameters=[{
            'waypoints': waypoints,
            'obstacles': obstacles
        }]
    )
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    return LaunchDescription([
        trajectory_node,
        controller_node,
        simulator_node,
        visualization_node,
        rviz_node
    ])
