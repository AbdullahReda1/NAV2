import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction#, IncludeLaunchDescription
from launch_ros.actions import Node, SetParameter
#from launch.launch_description_sources import PythonLaunchDescriptionSource


HERE        = os.path.dirname(os.path.realpath(__file__)    )

WORLD       = os.path.join   (HERE, 'myWorld.sdf'           )
URDF        = os.path.join   (HERE, 'robot.urdf'            )
CONTROLLERS = os.path.join   (HERE, 'controllers.yaml'      )
BRIDGE      = os.path.join   (HERE, 'bridge.yaml'           )
RVIZ        = os.path.join   (HERE, 'robot.rviz'            )
EKF         = os.path.join   (HERE, 'ekf.yaml'              )
#SLAM        = os.path.join   (HERE, 'slam_params.yaml'      )
#SLAM_LAUNCH = os.path.join   (HERE, 'online_async_launch.py')
MAP         = os.path.join   (HERE, 'maps', 'room_map.yaml' )
RVIZ_MAP    = os.path.join   (HERE, 'nav.rviz'              )
NAV2_PARAMS = os.path.join   (HERE, 'nav2_params.yaml'      )


def generate_launch_description():

    with open(URDF, 'r') as f:
        robot_description = f.read()

    spawn_active = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'diff_drive_controller',
        ]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
#        arguments=['-d', RVIZ] if os.path.exists(RVIZ) else [],
        arguments=['-d', RVIZ_MAP] if os.path.exists(RVIZ_MAP) else [],
        output='screen'
    )

#    slam_node = IncludeLaunchDescription(
#        PythonLaunchDescriptionSource(SLAM_LAUNCH),
#        launch_arguments={
#            'slam_params_file': SLAM,
#            'use_sim_time': 'true',
#        }.items(),
#    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[NAV2_PARAMS, {'yaml_filename': MAP}],
    )

    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[NAV2_PARAMS],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
    )

    return LaunchDescription([
        SetParameter(name='use_sim_time', value=True),

        ExecuteProcess(
            cmd=['gz', 'sim', '-r', WORLD],
            output='screen'
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': BRIDGE}],
            output='screen'
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen'
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description', '-name', 'myrobot', '-z', '0.3'],
            output='screen'
        ),

        spawn_active,

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[EKF]
        ),

        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            prefix='gnome-terminal --',
            arguments=['--repeat-rate', '10.0'],
            parameters=[os.path.join(HERE, 'teleop_params.yaml')],
            remappings=[('/cmd_vel', '/diff_drive_controller/cmd_vel')],
            output='screen'
        ),

        TimerAction(
            period=6.0,
            actions=[map_server,amcl_node, lifecycle_manager, rviz_node]   # slam_node
        ),
    ])