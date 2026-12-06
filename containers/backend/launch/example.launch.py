from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='code_example',
            executable='feed_node',
            name='publisher',
            output='screen'
        ),
        Node(
            package='code_example',
            executable='detector_node',
            name='detector_node',
            output='screen'
        ),
        Node(
            package='code_example',
            executable='position_node',
            name='position_node',
            output='screen'
        ),
        Node(
            package='code_example',
            executable='controller_node',
            name='controller_node',
            output='screen'
        ),
        Node(
            package='code_example',
            executable='lock_node',
            name='lock_node',
            output='screen'
        ),
        Node(
            package='code_example',
            executable='gui_node',
            name='gui_node',
            output='screen'
        ),
        Node(
            package='code_example',
            executable='recorder_node',
            name='recorder_node',
            output='screen'
        ),
        Node(
            package='code_example',
            executable='sweep_node',
            name='sweep_node',
            output='screen'
        ),
    ])