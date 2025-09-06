from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='custom_dwa_planner',
            executable='planner_node',
            name='custom_dwa_planner',
            output='screen',
            parameters=['params/dwa_params.yaml']
        )
    ])
