from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='custom_navigation', executable='planner_node', name='ia_star_planner', output='screen'),
        Node(package='custom_navigation', executable='smoother_node', name='path_smoother', output='screen'),
        Node(package='custom_navigation', executable='tb3_mpc_controller', name='smart_path_controller', output='screen'),
    ])
