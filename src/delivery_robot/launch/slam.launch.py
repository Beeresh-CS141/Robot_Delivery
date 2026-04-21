import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('delivery_robot')
    auto_explore = LaunchConfiguration('auto_explore')
    explore_duration_sec = LaunchConfiguration('explore_duration_sec')
    auto_save_map = LaunchConfiguration('auto_save_map')
    map_output = LaunchConfiguration('map_output')

    auto_explore_arg = DeclareLaunchArgument(
        'auto_explore',
        default_value='false',
        description='Run autonomous cmd_vel exploration while SLAM is active'
    )

    explore_duration_arg = DeclareLaunchArgument(
        'explore_duration_sec',
        default_value='180',
        description='Autonomous exploration duration in seconds'
    )

    auto_save_map_arg = DeclareLaunchArgument(
        'auto_save_map',
        default_value='false',
        description='Automatically save map at end of exploration duration'
    )

    map_output_arg = DeclareLaunchArgument(
        'map_output',
        default_value=os.path.join(pkg, 'maps', 'neighborhood_v2'),
        description='Map output prefix for map_saver_cli when auto_save_map is true'
    )

    with open(os.path.join(pkg, 'urdf', 'robot.urdf.xacro'), 'r') as f:
        robot_desc = f.read()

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

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        parameters=[os.path.join(pkg, 'config', 'slam_params.yaml'),
                    {'use_sim_time': True}],
        output='screen'
    )

    auto_explore_node = Node(
        package='delivery_nav',
        executable='auto_explore_node',
        parameters=[{
            'use_sim_time': True,
            'explore_duration_sec': ParameterValue(explore_duration_sec, value_type=int)
        }],
        condition=IfCondition(auto_explore),
        output='screen'
    )

    auto_map_save = TimerAction(
        period=PythonExpression([explore_duration_sec, ' + 5.0']),
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'run', 'nav2_map_server', 'map_saver_cli',
                    '-f', map_output,
                    '--ros-args', '-p', 'save_map_timeout:=30.0'
                ],
                condition=IfCondition(auto_save_map),
                output='screen'
            )
        ]
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(get_package_share_directory('nav2_bringup'), 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        additional_env={
            'GTK_PATH': '',
            'QT_QPA_PLATFORM': 'xcb',
            'LIBGL_ALWAYS_SOFTWARE': '1'
        },
        output='screen'
    )

    return LaunchDescription([
        auto_explore_arg,
        explore_duration_arg,
        auto_save_map_arg,
        map_output_arg,
        gazebo,
        rsp,
        spawn,
        slam,
        auto_explore_node,
        auto_map_save,
        rviz
    ])
