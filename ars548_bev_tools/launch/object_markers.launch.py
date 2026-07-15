from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ars548_bev_tools',
            executable='object_markers_node',
            name='ars548_object_markers',
            output='screen',
            parameters=[{
                'object_topic': '/ObjectList',
                'marker_topic': '/radar/bev_markers',
                'min_existence_probability': 60.0,
            }],
        ),
    ])
