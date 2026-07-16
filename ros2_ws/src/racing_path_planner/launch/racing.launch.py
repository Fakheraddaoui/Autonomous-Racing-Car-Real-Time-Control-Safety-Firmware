from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='racing_path_planner', executable='planner_node',
             parameters=[{'wheelbase': 0.26, 'lookahead_min': 0.5,
                          'lookahead_gain': 0.4, 'max_steer': 0.45}]),
        Node(package='ethercat_bridge', executable='bridge_node'),
    ])
