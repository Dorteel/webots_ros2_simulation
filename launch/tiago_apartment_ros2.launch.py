"""Run the apartment TIAGo++ with the installed Jazzy Webots ROS 2 driver."""

from pathlib import Path
import socket
import importlib.util

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import Ros2SupervisorLauncher
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection


def _start_apartment(context):
    project = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location('tiago_webots_path', project / 'scripts/webots_path.py')
    paths = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(paths)
    webots_executable, _ = paths.resolve_webots()
    robot_urdf = Path(LaunchConfiguration('robot_urdf').perform(context))
    world = Path(LaunchConfiguration('world').perform(context))
    # Give Webots and its external controllers the same free port, even if an older simulation is open.
    # An explicit port lets the browser service connect to the W3D stream on it.
    port = LaunchConfiguration('port').perform(context)
    if port:
        if not port.isdigit() or not 0 < int(port) < 65536:
            raise ValueError('port must be an integer between 1 and 65535')
    else:
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 0))
            port = str(probe.getsockname()[1])
    stream = LaunchConfiguration('stream').perform(context).lower() in ('true', '1')
    # Streaming also forwards controller output, which the browser service uses for readiness.
    stream_options = ['--stream=w3d', '--minimize', '--stdout', '--stderr'] if stream else []

    webots = ExecuteProcess(
        additional_env={
            'TIAGO_LOOK_TURN_CONFIG': LaunchConfiguration('look_turn_config').perform(context),
            'TIAGO_MAPPING_DOORS_CONFIG': LaunchConfiguration('mapping_doors_config').perform(context),
            'TIAGO_MAPPING_DOORS_STATUS_TOPIC': LaunchConfiguration('mapping_doors_status_topic').perform(context),
        },
        cmd=[
            str(webots_executable),
            '--batch',
            f'--port={port}',
            '--mode=realtime',
            *stream_options,
            str(world),
        ],
        output='screen',
    )
    driver = WebotsController(
        robot_name='TIAGo',
        port=port,
        parameters=[
            {
                'robot_description': str(robot_urdf),
                'use_sim_time': True,
                'set_robot_state_publisher': True,
            },
            str(project / 'config' / 'ros2_control_wheel_odom.yml'),
        ],
        remappings=[
            ('/diffdrive_controller/cmd_vel', '/cmd_vel'),
            ('/diffdrive_controller/odom', '/wheel/odom'),
            ('/scan', LaunchConfiguration('scan_topic').perform(context)),
        ],
        respawn=False,
    )

    spawners = [
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[name, '--controller-manager-timeout', '500'],
            output='screen',
        )
        for name in ('diffdrive_controller', 'joint_state_broadcaster')
    ]
    return [
        AppendEnvironmentVariable('PYTHONPATH', str(project / 'config'), prepend=True),
        webots,
        Ros2SupervisorLauncher(port=port),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_urdf.read_text()}],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_footprint'],
            output='screen',
        ),
        driver,
        WaitForControllerConnection(target_driver=driver, nodes_to_start=spawners),
    ]


def generate_launch_description():
    project = Path(__file__).resolve().parents[1]
    return LaunchDescription([
        #DeclareLaunchArgument('world', default_value=str(project / 'worlds/complete_apartment_tiago_ros2.wbt')),
        DeclareLaunchArgument('world', default_value=str(project / 'worlds/setting_the_table_complete_apartment_tiago_ros2.wbt')),
        DeclareLaunchArgument('look_turn_config', default_value=str(project / 'config/look_turn.yaml')),
        DeclareLaunchArgument('mapping_doors_config', default_value=''),
        DeclareLaunchArgument('mapping_doors_status_topic', default_value=''),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('robot_urdf', default_value=str(project / 'config/tiago_webots_wheels.urdf')),
        DeclareLaunchArgument('port', default_value='', description='Webots port; blank chooses a free port'),
        DeclareLaunchArgument('stream', default_value='false', choices=['true', 'false'],
                              description='Serve the W3D browser stream on port'),
        OpaqueFunction(function=_start_apartment),
    ])
