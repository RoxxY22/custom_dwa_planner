from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Ensure TB3 model is set (Burger)
    set_tb3 = SetEnvironmentVariable(name='TURTLEBOT3_MODEL', value='burger')

    # TurtleBot3 Gazebo world
    tb3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')
    tb3_world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_share, 'launch', 'turtlebot3_world.launch.py')
        )
    )

    # Our package + params
    pkg_share = get_package_share_directory('custom_dwa_planner')
    params_file = os.path.join(pkg_share, 'params', 'dwa_params.yaml')

    dwa_node = Node(
        package='custom_dwa_planner',
        executable='planner_node',          # matches your entry_points
        name='custom_dwa_planner',
        output='screen',
        parameters=[params_file]
    )

    rviz = Node(
    package='rviz2',
    executable='rviz2',
    name='rviz2',
    output='screen',
    arguments=['-d', os.path.join(pkg_share, 'rviz', 'dwa_view.rviz')]
)

    return LaunchDescription([
        set_tb3,
        tb3_world_launch,
        dwa_node,
        rviz
    ])
