import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg = get_package_share_directory('delivery_robot')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    map_yaml = LaunchConfiguration('map_yaml')
    rviz_config = LaunchConfiguration('rviz_config')
    delivery_params = os.path.join(pkg, 'config', 'delivery_points.yaml')
    route_csv = LaunchConfiguration('route_csv')
    pickup_location = LaunchConfiguration('pickup_location')
    drop_location = LaunchConfiguration('drop_location')
    wait_seconds = LaunchConfiguration('wait_seconds')
    park_after_pickup_drop = LaunchConfiguration('park_after_pickup_drop')
    landmarks_only = LaunchConfiguration('landmarks_only')
    start_delay = LaunchConfiguration('start_delay_sec')
    nav2_delay = LaunchConfiguration('nav2_delay_sec')
    delivery_start_delay = PythonExpression([nav2_delay, ' + ', start_delay])

    with open(os.path.join(pkg, 'urdf', 'robot.urdf.xacro'), 'r') as f:
        robot_desc = f.read()

    route_arg = DeclareLaunchArgument(
        'route_csv',
        default_value='house_a,house_b,house_c,house_d,house_e,house_f',
        description='Comma-separated delivery addresses (used when pickup/drop are empty)'
    )

    map_arg = DeclareLaunchArgument(
        'map_yaml',
        default_value=os.path.join(pkg, 'maps', 'neighborhood_v2.yaml'),
        description='Map YAML for Nav2 (use SLAM-generated map after updating world)'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(pkg, 'rviz', 'delivery_gazebo_like.rviz'),
        description='RViz config file path'
    )

    pickup_arg = DeclareLaunchArgument(
        'pickup_location',
        default_value='house_a',
        description='Pickup location key (e.g. house_a). Set with drop_location for point-to-point mission.'
    )

    drop_arg = DeclareLaunchArgument(
        'drop_location',
        default_value='house_b',
        description='Drop location key (e.g. house_b). Set with pickup_location for point-to-point mission.'
    )

    wait_arg = DeclareLaunchArgument(
        'wait_seconds',
        default_value='3',
        description='Pickup/drop-off wait time in seconds'
    )

    park_after_pickup_drop_arg = DeclareLaunchArgument(
        'park_after_pickup_drop',
        default_value='false',
        description='If true, robot parks after point-to-point pickup/drop mission'
    )

    landmarks_only_arg = DeclareLaunchArgument(
        'landmarks_only',
        default_value='false',
        description='If true, RViz scene markers show only houses, names, trees, and streetlights'
    )

    start_delay_arg = DeclareLaunchArgument(
        'start_delay_sec',
        default_value='8.0',
        description='Extra delay before starting delivery node after Nav2 starts'
    )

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
                    'map': map_yaml,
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
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        additional_env={
            'GTK_PATH': '',
            'QT_QPA_PLATFORM': 'xcb',
            'LIBGL_ALWAYS_SOFTWARE': '1'
        },
        output='screen'
    )

    marker = Node(
        package='delivery_nav',
        executable='marker_node',
        parameters=[
            delivery_params,
            {
                'landmarks_only': ParameterValue(landmarks_only, value_type=bool),
                'use_sim_time': True
            }
        ],
        output='screen'
    )

    parcel = Node(
        package='delivery_nav',
        executable='parcel_node',
        parameters=[
            delivery_params,
            {
                'use_sim_time': True
            }
        ],
        output='screen'
    )

    delivery = TimerAction(period=delivery_start_delay, actions=[
        Node(
            package='delivery_nav',
            executable='delivery_node',
            parameters=[
                delivery_params,
                {
                    'route_csv': ParameterValue(route_csv, value_type=str),
                    'pickup_location': ParameterValue(pickup_location, value_type=str),
                    'drop_location': ParameterValue(drop_location, value_type=str),
                    'wait_seconds': ParameterValue(wait_seconds, value_type=int),
                    'park_after_pickup_drop': ParameterValue(
                        park_after_pickup_drop, value_type=bool),
                    'use_sim_time': True
                }
            ],
            output='screen'
        )
    ])

    return LaunchDescription([
        map_arg,
        rviz_config_arg,
        route_arg,
        pickup_arg,
        drop_arg,
        wait_arg,
        park_after_pickup_drop_arg,
        landmarks_only_arg,
        nav2_delay_arg,
        start_delay_arg,
        gazebo,
        rsp,
        map_odom_tf,
        spawn,
        nav2,
        rviz,
        marker,
        parcel,
        delivery
    ])
