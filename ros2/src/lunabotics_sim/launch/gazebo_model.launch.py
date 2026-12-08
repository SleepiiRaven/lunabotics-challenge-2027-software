import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command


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

    navigation = Node(
        package='lunabotics_sim',
        executable='obstacle_course_nav',
        name='obstacle_course_nav',
        output='screen',
        parameters=[{
            'use_sim_time': True, 'spawn_x': spawn_x, 'spawn_y': spawn_y,
        }],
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
        navigation,
    ])
