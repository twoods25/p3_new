from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='code_example',
            executable='my_publisher',
            name='publisher',
            output='screen'
        ),
        Node(
            package='code_example',
            executable='my_subscriber',
            name='subscriber',
            output='screen'
        ),
        Node(
            package='code_example', 
            executable='detector_node', 
            name='detector_node', 
            output='screen'),
        
        Node(package='code_example', 
             executable='lock_node', 
             name='lock_node', 
             output='screen'),  
    ])
