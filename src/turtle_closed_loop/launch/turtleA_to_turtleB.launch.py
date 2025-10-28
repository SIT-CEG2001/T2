from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='turtlesim', executable='turtlesim_node', name='sim'),
        Node(package='turtle_closed_loop', executable='spawn_turtleB', name='spawner', output='screen'),
        Node(package='turtle_closed_loop', executable='turtleA_to_turtleB', name='controller', output='screen'),
    ])
