import os
from launch import LaunchDescription
from launch_ros.actions import Node


HERE      = os.path.dirname(os.path.realpath(__file__)   )

MAP       = os.path.join   (HERE, 'maps', 'room_map.yaml')
RVIZ_MAP  = os.path.join   (HERE, 'nav.rviz'             )


def generate_launch_description():

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': MAP}],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', RVIZ_MAP] if os.path.exists(RVIZ_MAP) else [],
        output='screen',
    )

    return LaunchDescription([map_server, lifecycle_manager, rviz_node])