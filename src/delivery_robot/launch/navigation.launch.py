import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg = get_package_share_directory('delivery_robot')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    map_file = os.path.join(pkg, 'maps', 'neighborhood_v2.yaml')
    nav2_delay = LaunchConfiguration('nav2_delay_sec')

    with open(os.path.join(pkg, 'urdf', 'robot.urdf.xacro'), 'r') as f:
        robot_desc = f.read()

    nav2_delay_arg = DeclareLaunchArgument(
        'nav2_delay_sec',
        default_value='6.0',
        description='Delay Nav2 startup so robot spawn and odom TF are ready'
    )

    gazebo = ExecuteProcess(
        cmd=['gazebo', '--verbose',
             os.path.join(pkg, 'worlds', 'neighborhood.world'),
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen'
    )

    map_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        output='screen'
    )

    spawn = TimerAction(period=2.0, actions=[
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-topic', 'robot_description',
                       '-entity', 'delivery_robot',
                       '-x', '-0.03', '-y', '-0.05', '-z', '0.15'],
            output='screen'
        )
    ])

    nav2 = TimerAction(
        period=nav2_delay,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')),
                launch_arguments={
                    'map': map_file,
                    'params_file': os.path.join(pkg, 'config', 'nav2_params.yaml'),
                    'use_sim_time': 'True',
                    'autostart': 'True'
                }.items()
            )
        ]
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(nav2_pkg, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        additional_env={
            'GTK_PATH': '',
            'QT_QPA_PLATFORM': 'xcb',
            'LIBGL_ALWAYS_SOFTWARE': '1'
        },
        output='screen'
    )

    return LaunchDescription([nav2_delay_arg, gazebo, rsp, map_odom_tf, spawn, nav2, rviz])
