"""Run an installed webots_ros2 example launch file, streamed for the browser simulator.

The example's own launch file is included unchanged. Before it is loaded, the
webots_ros2_driver launch helpers are adjusted so that Webots streams W3D on the
given port, runs minimized with its console on stdout, every driver connects to
that port, and the world copy loads assets of the installed Webots release:

  ros2 launch launch/webots_example.launch.py package:=webots_ros2_tesla \
      launch_file:=robot_launch.py port:=1234

Arguments of the example itself (for example world:=...) are passed through.
A helper prints a readiness marker once the simulation clock advances.
"""
import os
import re
import shutil
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))
ALWAYS_ON = ('--minimize', '--stdout', '--stderr')  # but never --no-rendering: cameras need it
WEBOTS_RELEASE = 'R2025a'
# Example worlds load their PROTOs from Cyberbotics' moving development branch, whose
# files can be too new for the installed Webots (skipped nodes, format warnings).
DEVELOP_ASSETS = re.compile(r'(https://raw\.githubusercontent\.com/cyberbotics/webots/)develop/')


class PinnedShutil:
    """shutil for webots_launcher: its world copy is pinned to the installed release."""
    def __getattr__(self, name):
        return getattr(shutil, name)

    @staticmethod
    def copy2(source, target, **kwargs):
        result = shutil.copy2(source, target, **kwargs)
        if str(target).endswith('.wbt'):
            with open(target) as file:
                content = file.read()
            with open(target, 'w') as file:
                file.write(DEVELOP_ASSETS.sub(r'\g<1>' + WEBOTS_RELEASE + '/', content))
        return result


def stream_webots(port):
    from webots_ros2_driver import webots_controller, webots_launcher

    conditional = webots_launcher._ConditionalSubstitution

    class BrowserFlags(conditional):
        # WebotsLauncher only adds these flags for gui=False, which also disables rendering.
        def __init__(self, *, condition, false_value='', true_value=''):
            if false_value in ALWAYS_ON:
                condition, true_value = 'true', false_value
            super().__init__(condition=condition, false_value=false_value, true_value=true_value)

    webots_launcher._ConditionalSubstitution = BrowserFlags
    webots_launcher.shutil = PinnedShutil()

    launcher_init = webots_launcher.WebotsLauncher.__init__
    controller_init = webots_controller.WebotsController.__init__

    def launcher(self, *args, **kwargs):
        kwargs.update(stream='w3d', port=port)  # Ros2SupervisorLauncher receives the same port.
        launcher_init(self, *args, **kwargs)

    def controller(self, *args, **kwargs):
        kwargs['port'] = port
        controller_init(self, *args, **kwargs)

    webots_launcher.WebotsLauncher.__init__ = launcher
    webots_controller.WebotsController.__init__ = controller


def include_example(context):
    package = LaunchConfiguration('package').perform(context)
    launch_file = LaunchConfiguration('launch_file').perform(context)
    port = LaunchConfiguration('port').perform(context)
    if not port.isdigit() or not 0 < int(port) < 65536:
        raise ValueError(f'port must be between 1 and 65535, not {port!r}')
    if os.sep in launch_file or not launch_file.endswith('.py'):
        raise ValueError(f'launch_file must be a launch file name in {package}/launch')
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    if not os.path.isfile(path):
        raise ValueError(f'{path} does not exist')
    stream_webots(port)
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path)),
        ExecuteProcess(cmd=[sys.executable, os.path.join(HERE, 'browser_clock_ready.py')],
                       name='browser_ready', output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('package', description='Installed webots_ros2 example package'),
        DeclareLaunchArgument('launch_file', default_value='robot_launch.py',
                              description='Launch file in the package launch/ directory'),
        DeclareLaunchArgument('port', default_value='1234',
                              description='Webots port, shared by the drivers and the W3D stream'),
        OpaqueFunction(function=include_example),
    ])
