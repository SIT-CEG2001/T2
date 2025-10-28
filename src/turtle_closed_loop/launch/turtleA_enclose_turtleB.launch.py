from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='turtlesim', executable='turtlesim_node', name='sim'),
        Node(package='turtle_closed_loop', executable='spawn_turtleB', name='spawner', output='screen',
             parameters=[{'turtleB_x': 4.0, 'turtleB_y': 4.0, 'turtleA_start_x': 1.0, 'turtleA_start_x': 1.0, 'teleport_start': True}]
             ),
        Node(package='turtle_closed_loop', executable='turtleA_enclose_turtleB', name='controller', output='screen'),
    ])
