import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command

from lunabotics_sim.course_map import write_map

NAV2_NODES = [
    ('nav2_map_server', 'map_server'),
    ('nav2_planner', 'planner_server'),
    ('nav2_controller', 'controller_server'),
    ('nav2_behaviors', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator'),
]


def navigation_nodes(sim_share, world_file, spawn_x, spawn_y):
    """Our localiser, Nav2, and the node that sends the course waypoints."""
    params = os.path.join(sim_share, 'config', 'nav2_params.yaml')
    map_yaml = write_map(world_file, '/tmp/lunabotics_map')
    nodes = [Node(
        package='lunabotics_sim', executable='course_localizer',
        name='course_localizer', output='screen',
        parameters=[{'use_sim_time': True,
                     'spawn_x': spawn_x, 'spawn_y': spawn_y}])]
    for package, name in NAV2_NODES:
        extra = {'yaml_filename': map_yaml} if name == 'map_server' else {}
        nodes.append(Node(
            package=package, executable=name, name=name, output='screen',
            parameters=[params, extra]))
    nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True,
                     'node_names': [name for _, name in NAV2_NODES]}]))
    nodes.append(Node(
        package='lunabotics_sim', executable='course_mission',
        name='course_mission', output='screen',
        parameters=[{'use_sim_time': True}]))
    return nodes


def generate_launch_description():
    spawn_x, spawn_y = -5.0, 0.0
    sim_share = get_package_share_directory('lunabotics_sim')
    model_file = os.path.join(sim_share, 'model', 'robot_sim.xacro')
    world_file = os.path.join(sim_share, 'worlds', 'obstacle_course.sdf')
    bridge_parameters = os.path.join(
        sim_share, 'parameters', 'bridge_parameters.yaml')

    robot_description = ParameterValue(
        Command(['xacro ', model_file]), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            )
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_description,
                'use_sim_time': True,
            }
        ],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'obstacle_course',
            '-name', 'lunabotics',
            '-topic', 'robot_description',
            '-x', str(spawn_x),
            '-y', str(spawn_y),
            '-z', '0.01',
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{'config_file': bridge_parameters}],
        output='screen',
    )

    apriltags = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag',
        parameters=[{
            'use_sim_time': True, 'family': '36h11', 'size': 0.6,
            'max_hamming': 0, 'pose_estimation_method': 'pnp',
            'detector.decimate': 1.0,
            'tag.ids': [0, 1, 2, 3, 4],
        }],
        remappings=[
            ('image_rect', '/camera/image'),
            ('camera_info', '/camera/camera_info'),
            ('/tf', '/apriltag/tf'),
        ],
        output='screen',
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            os.path.join(sim_share, 'worlds') + os.pathsep
            + os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        ),
        gazebo,
        robot_state_publisher,
        # The create executable waits for robot_description and Gazebo's
        # create service. Navigation waits for fresh odometry and lidar.
        spawn_robot,
        bridge,
        apriltags,
        *navigation_nodes(sim_share, world_file, spawn_x, spawn_y),
    ])
