"""Small trusted-LAN service. Webots owns simulation and streaming.

By default the service starts each world through the repository's ROS launch
(--ros-profile, multi-robot unless chosen), and a small bridge exposes ROS actions
and sensor data. --preview runs plain Webots and needs no ROS.
"""
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess
import tempfile
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit


def extern_robot_names(source):
    """Names of robots driven by external (ROS) controllers, as declared in a world."""
    return re.findall(r'(?m)^\s*name\s+"([^"\n]+)"\s*\n\s*controller\s+"<extern>"', source)


# ROS launch profiles mirror ./run_simulation.sh and ./run_tiago_simulation.sh.
# Each one accepts only worlds that its launch file is written for.
PROFILES = {
    'multi-robot': dict(
        launch='generic.launch.py', arguments=lambda world, source: ['scenario:=multi-robot'],
        accepts=lambda name, source: '# GENERIC_SPAWN_REGION' in source,
        default='generic_multi_robot_apartment.wbt'),
    'generic': dict(
        launch='generic.launch.py',
        arguments=lambda world, source: ['scenario:=generic',
                                         'robots:=' + json.dumps(extern_robot_names(source))],
        accepts=lambda name, source: name.startswith('generic_') and '# GENERIC_SPAWN_REGION' not in source,
        default='generic_tiago.wbt'),
    'tiago': dict(
        launch='tiago_apartment_ros2.launch.py', arguments=lambda world, source: [],
        accepts=lambda name, source: name.endswith('_ros2.wbt') and 'fallback_action_supervisor' in source,
        default='setting_the_table_complete_apartment_tiago_ros2.wbt'),
}
DEFAULT_PROFILE = 'multi-robot'
PROFILE_LABELS = {'multi-robot': 'Multi-robot apartment', 'tiago': 'TIAGo apartment · actions',
                  'generic': 'Generic robots'}
# Example simulations shipped with webots_ros2 (sudo apt install ros-jazzy-webots-ros2),
# run unchanged through launch/webots_example.launch.py. Only launches that open no
# extra windows are listed: (package, launch file, label, what to expect).
EXAMPLES = (
    ('webots_ros2_tesla', 'robot_launch.py', 'Tesla', 'drives itself, following the road lanes'),
    ('webots_ros2_universal_robot', 'multirobot_launch.py', 'UR5e and ABB arms',
     'the UR5e arm repeats a programmed motion'),
    ('webots_ros2_crazyflie', 'robot_launch.py', 'Crazyflie drone', 'takes off and hovers; steer it with Drive'),
    ('webots_ros2_mavic', 'robot_launch.py', 'Mavic 2 Pro drone', 'steer it with Drive'),
    ('webots_ros2_turtlebot', 'robot_launch.py', 'TurtleBot3 Burger', 'drive it with Drive'),
    ('webots_ros2_tiago', 'robot_launch.py', 'TIAGo', 'drive it with Drive'),
    ('webots_ros2_epuck', 'robot_launch.py', 'e-puck', 'drive it with Drive'),
    ('webots_ros2_husarion', 'rosbot_launch.py', 'ROSbot 2R', 'drive it with Drive'),
    ('webots_ros2_husarion', 'rosbot_xl_launch.py', 'ROSbot XL', 'drive it with Drive'),
)
EXAMPLE_GROUP = 'Webots ROS 2 examples'


def installed_package(name):
    """Share directory of an installed ROS package, or None (also without ROS)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(name))
    except Exception:
        return None
LAUNCH_PREFIX = re.compile(r'^\[[\w.-]+\] ')


def resolve_webots(explicit=None):
    """Find Webots without requiring ROS or invoking an automatic installer."""
    home = os.environ.get('ROS2_WEBOTS_HOME') or os.environ.get('WEBOTS_HOME')
    override = explicit or (str(Path(home).expanduser() / 'webots') if home else None)
    if override:
        executable = shutil.which(os.path.expanduser(override))
        if executable:
            return str(Path(executable).resolve())
        raise ValueError(f'Configured Webots executable is unavailable: {override}. '
                         'Correct --webots / ROS2_WEBOTS_HOME / WEBOTS_HOME.')
    candidates = ['webots', '/usr/local/webots/webots', '/usr/share/webots/webots',
                  '/opt/webots/webots', str(Path.home() / 'webots/webots'),
                  str(Path.home() / '.ros/webotsR2025a/webots')]
    for candidate in candidates:
        executable = shutil.which(candidate)
        if executable:
            return str(Path(executable).resolve())
    raise ValueError('Webots unavailable. Checked PATH and standard installation directories. '
                     'If already installed, pass --webots /absolute/path/to/webots; '
                     'otherwise run the repository installer ./install-webots.sh for R2025a.')


class Simulation:
    def __init__(self, project, executable, port=1234, headless=False, keep_controllers=False,
                 profile=None, launch_arguments=()):
        if profile is not None and profile not in PROFILES:
            raise ValueError(f'Unknown ROS profile {profile}; choose {", ".join(PROFILES)}')
        self.project = Path(project).resolve()
        self.executable = executable
        self.profile = profile
        self.launch_arguments = list(launch_arguments)
        self.on_restart = None
        self.port = port
        self.headless = headless
        self.keep_controllers = keep_controllers
        self.lock = threading.RLock()
        self.process = None
        self.workspace = None
        self.world = None
        self.launch = None   # human-readable description of what runs the current world
        self.generation = 0
        self.messages = deque(maxlen=30)
        self.log_thread = None
        self.scene_started = threading.Event()

    def catalog(self):
        """Everything the picker offers. Without ROS: all project worlds. With ROS: project
        worlds that one of the repository launches is written for (each started through
        that launch, whatever --ros-profile chose as default), then installed examples."""
        entries = []
        names = sorted(p.name for p in (self.project / 'worlds').glob('*.wbt')
                       if not p.name.startswith('.') and p.resolve().parent == self.project / 'worlds')
        for name in names:
            if self.profile is None:
                entries.append(dict(id=name, label=self.label(name), group='Project worlds', profile=None))
                continue
            source = (self.project / 'worlds' / name).read_text(errors='replace')
            profile = next((key for key in ('multi-robot', 'tiago', 'generic')
                            if PROFILES[key]['accepts'](name, source)), None)
            if profile:
                entries.append(dict(id=name, label=self.label(name), group=PROFILE_LABELS[profile],
                                    profile=profile))
        if self.profile is not None:
            for package, launch_file, label, note in EXAMPLES:
                share = installed_package(package)
                available = share is not None and (share / 'launch' / launch_file).is_file()
                entries.append(dict(id=f'example:{package}/{launch_file}', label=label, group=EXAMPLE_GROUP,
                                    note=note, package=package, launch_file=launch_file,
                                    available=available))
        order = list(PROFILE_LABELS.values())
        return sorted(entries, key=lambda e: order.index(e['group']) if e['group'] in order else len(order))

    @staticmethod
    def label(name):
        return name.removesuffix('.wbt').replace('_', ' ')

    def entry(self, world):
        return next((e for e in self.catalog() if e['id'] == world and e.get('available', True)), None)

    def worlds(self):
        return [e['id'] for e in self.catalog() if e.get('available', True)]

    def default_world(self):
        worlds = self.worlds()
        preferred = PROFILES[self.profile]['default'] if self.profile else 'generic_multi_robot_apartment.wbt'
        return preferred if preferred in worlds else (worlds[0] if worlds else None)

    def status(self):
        with self.lock:
            running = self.process is not None and self.process.poll() is None
            ready = False
            if running and self.scene_started.is_set():
                try:
                    with socket.create_connection(('127.0.0.1', self.port), timeout=0.2):
                        ready = True
                except OSError:
                    pass
            return dict(world=self.world, running=running, ready=ready,
                        generation=self.generation, stream_port=self.port,
                        profile=self.profile, launch=self.launch, default_world=self.default_world(),
                        messages=list(self.messages),
                        exit_code=self.process.poll() if self.process else None)

    def collect_output(self, process):
        for line in process.stdout:
            line = line.rstrip()
            # ros2 launch prefixes child output with "[process-N] ".
            text = LAUNCH_PREFIX.sub('', line)
            if text == '__WEBOTS_BROWSER_READY__':
                self.scene_started.set()
                continue
            print(line, flush=True)
            if text.startswith(('ERROR:', 'WARNING:', 'Warning:', '[ERROR]')):
                # Do not acquire the lifecycle lock: stop() joins this reader.
                self.messages.append(text[:2000])
        process.stdout.close()

    def stop(self):
        with self.lock:
            if self.process:
                # The process group also contains controllers and optional Xvfb.
                # ros2 launch shuts its nodes down cleanly on SIGINT (like Ctrl-C).
                try:
                    os.killpg(self.process.pid, signal.SIGINT if self.profile else signal.SIGTERM)
                    self.process.wait(timeout=15 if self.profile else 8)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
                    self.process.wait()
                except ProcessLookupError:
                    pass
                # The launch can exit before Webots has closed; wait for the whole group
                # so the stream port is free and no simulator outlives the service.
                group = self.process.pid
                for _ in range(100):
                    try:
                        os.killpg(group, 0)
                    except (ProcessLookupError, PermissionError):
                        break
                    time.sleep(0.1)
                else:
                    try:
                        os.killpg(group, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                self.process = None
            if self.log_thread:
                self.log_thread.join(timeout=2)
                self.log_thread = None
            if self.workspace:
                self.workspace.cleanup()
                self.workspace = None

    def start(self, world, restart=False):
        with self.lock:
            entry = self.entry(world) if isinstance(world, str) else None
            if entry is None:
                raise ValueError('Choose one of the listed worlds.')
            if self.process and self.process.poll() is None and not restart:
                if self.world != world:
                    raise ValueError('Another world is running; use Load / restart to replace it.')
                return self.status()
            self.stop()
            # Refuse an occupied port: Webots otherwise silently chooses another.
            with socket.socket() as probe:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                probe.bind(('0.0.0.0', self.port))
            if 'package' in entry:
                return self._run(world, [
                    'ros2', 'launch', str(self.project / 'launch' / 'webots_example.launch.py'),
                    f'package:={entry["package"]}', f'launch_file:={entry["launch_file"]}',
                    f'port:={self.port}', *self.launch_arguments],
                    f'{entry["package"]}/{entry["launch_file"]}')
            self.workspace = tempfile.TemporaryDirectory(prefix='webots-browser-')
            runtime = Path(self.workspace.name)
            try:
                # Preserve project-relative textures, PROTOs, and other world assets.
                for child in self.project.iterdir():
                    if child.name not in ('worlds', 'protos', 'controllers') and not child.name.startswith('.'):
                        (runtime / child.name).symlink_to(child, target_is_directory=child.is_dir())
                shutil.copytree(self.project / 'worlds', runtime / 'worlds')
                if (self.project / 'protos').is_dir():
                    shutil.copytree(self.project / 'protos', runtime / 'protos')
                    # Minimal Webots distributions omit built-in PROTO files.
                    # Resolve missing webots:// references remotely, just as the
                    # worlds already do, without editing the source project.
                    home = Path(self.executable).resolve().parent
                    for proto in (runtime / 'protos').rglob('*.proto'):
                        proto.write_text(remote_missing_assets(proto.read_text(), home))
                target = runtime / 'worlds' / world
                controller_root = runtime / 'controllers'
                controller_root.mkdir()
                if (self.project / 'controllers').is_dir():
                    for child in (self.project / 'controllers').iterdir():
                        (controller_root / child.name).symlink_to(child, target_is_directory=child.is_dir())
                readiness = controller_root / 'webots_browser_ready'
                readiness.mkdir()
                (readiness / 'webots_browser_ready.py').write_text(
                    'from controller import Robot\n'
                    'robot = Robot()\n'
                    'step = int(robot.getBasicTimeStep())\n'
                    'if robot.step(step) != -1:\n'
                    '    print("__WEBOTS_BROWSER_READY__", flush=True)\n'
                    '    while robot.step(step) != -1:\n'
                    '        pass\n')
                if not (self.keep_controllers or self.profile):
                    source = target.read_text()
                    source = re.sub(r'(?m)^(\s*controller\s+)"[^"\n]*"',
                                    r'\1"<none>"', source)
                    target.write_text(source)
                # TCP opens before the world is usable. Connecting the W3D
                # viewer during parsing can hang or crash R2025a. A controller
                # step establishes that loading and simulation initialization
                # have completed, without inspecting or controlling robots.
                with target.open('a') as output:
                    output.write('\nRobot { name "browser readiness" controller "webots_browser_ready" }\n')
                if entry['profile']:
                    profile = PROFILES[entry['profile']]
                    # The launch files own drivers and supervisors; they stream on our port.
                    command = ['ros2', 'launch', str(self.project / 'launch' / profile['launch']),
                               f'world:={target}', f'port:={self.port}', 'stream:=true',
                               *profile['arguments'](target, target.read_text()),
                               *self.launch_arguments]
                    launch = f'{profile["launch"]} ({entry["profile"]})'
                else:
                    command = [self.executable, '--batch', '--minimize', '--mode=realtime',
                               '--stdout', '--stderr', '--stream=w3d', f'--port={self.port}', str(target)]
                    launch = 'Webots only'
                return self._run(world, command, launch)
            except Exception:
                self.stop()
                raise

    def _run(self, world, command, launch):
        with self.lock:
            try:
                if self.headless:
                    command = ['xvfb-run', '-a', '-s', '-screen 0 1280x720x24', *command]
                self.messages.clear()
                self.scene_started.clear()
                self.process = subprocess.Popen(command, start_new_session=True,
                                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                                text=True, errors='replace',
                                                env={**os.environ, 'PYTHONUNBUFFERED': '1'})
                self.log_thread = threading.Thread(target=self.collect_output,
                                                   args=(self.process,), daemon=True)
                self.log_thread.start()
                self.world = world
                self.launch = launch
                self.generation += 1
                if self.on_restart:
                    self.on_restart()
                return self.status()
            except Exception:
                self.stop()
                raise


def remote_missing_assets(source, home):
    """Use version-pinned official assets for absent installation files only."""
    def replace(match):
        relative = match[1]
        if (home / relative).is_file():
            return match[0]
        return '"https://raw.githubusercontent.com/cyberbotics/webots/R2025a/' + relative + '"'
    return re.sub(r'"webots://(projects/[^"\n]+)"', replace, source)


def handler_for(simulation, bridge=None):
    class Handler(BaseHTTPRequestHandler):
        def respond(self, code, payload, content_type='application/json'):
            data = json.dumps(payload).encode() if content_type == 'application/json' else payload
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            url = urlsplit(self.path)
            path = url.path
            if path == '/api/worlds':
                public = ('id', 'label', 'group', 'note', 'available')
                return self.respond(200, [{k: e[k] for k in public if k in e} for e in simulation.catalog()])
            if path == '/api/status':
                return self.respond(200, dict(simulation.status(), ros=bridge is not None))
            if path.startswith('/api/ros/'):
                return self.ros_get(path, parse_qs(url.query))
            files = {'/': ('index.html', 'text/html; charset=utf-8'),
                     '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
                     '/ros.js': ('ros.js', 'text/javascript; charset=utf-8'),
                     '/style.css': ('style.css', 'text/css; charset=utf-8')}
            if path not in files:
                return self.respond(404, {'error': 'Not found'})
            name, mime = files[path]
            self.respond(200, (Path(__file__).parent / 'static' / name).read_bytes(), mime)

        def do_POST(self):
            # Browser mutations require same-origin JSON, with no permissive CORS.
            origin = self.headers.get('Origin')
            if origin and urlsplit(origin).netloc != self.headers.get('Host'):
                return self.respond(403, {'error': 'Cross-origin request rejected'})
            if self.headers.get('Content-Type') != 'application/json':
                return self.respond(415, {'error': 'Expected application/json'})
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 16384:
                    raise ValueError('Request must contain 1–16384 bytes')
                body = json.loads(self.rfile.read(length))
                if not isinstance(body, dict):
                    raise ValueError('Expected JSON object')
                if self.path == '/api/start':
                    result = simulation.start(body.get('world'), body.get('restart') is True)
                elif self.path == '/api/stop':
                    simulation.stop()
                    result = simulation.status()
                elif self.path.startswith('/api/ros/') and bridge is None:
                    return self.respond(404, {'error': 'ROS bridge disabled; start with --ros-profile'})
                elif self.path == '/api/ros/action':
                    result = bridge.send_goal(body.get('name'), body.get('goal', {}))
                elif self.path == '/api/ros/cancel':
                    result = bridge.cancel(body.get('goal'))
                elif self.path == '/api/ros/command':
                    result = bridge.command(body.get('topic'), body.get('value'))
                elif self.path == '/api/ros/drive':
                    result = bridge.drive(body.get('topic'), body.get('velocity'))
                elif self.path == '/api/ros/prompt':
                    result = bridge.prompt(body.get('text'))
                else:
                    return self.respond(404, {'error': 'Not found'})
                self.respond(200, result)
            except (ValueError, TypeError) as error:
                self.respond(400, {'error': str(error)})
            except OSError as error:
                self.respond(503, {'error': str(error)})
        def ros_get(self, path, query):
            if bridge is None:
                return self.respond(404, {'error': 'ROS bridge disabled; start with --ros-profile'})
            try:
                if path == '/api/ros/graph':
                    return self.respond(200, bridge.graph())
                if path == '/api/ros/state':
                    since = int(query.get('since', ['0'])[0])
                    chat_since = int(query.get('chat_since', ['0'])[0])
                    topics = [t for t in query.get('topic', []) if t][:bridge.MAX_WATCHES]
                    return self.respond(200, bridge.state(since, topics, chat_since))
                if path == '/api/ros/image':
                    image = bridge.image(query.get('topic', [''])[0])
                    if image is None:
                        return self.respond(204, b'', 'image/jpeg')
                    return self.respond(200, image, 'image/jpeg')
            except (ValueError, TypeError) as error:
                return self.respond(400, {'error': str(error)})
            return self.respond(404, {'error': 'Not found'})
    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project', type=Path, default=Path.cwd(), help='Repository root containing worlds/')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--stream-port', type=int, default=1234)
    parser.add_argument('--webots', help='Path to Webots R2025a executable')
    parser.add_argument('--headless', action='store_true', help='Use xvfb-run (requires Xvfb and OpenGL)')
    parser.add_argument('--ros-profile', choices=sorted(PROFILES),
                        help='ROS launch used to start worlds (default: multi-robot; source ROS and the workspace first)')
    parser.add_argument('--launch-arg', action='append', default=[], metavar='NAME:=VALUE',
                        help='Extra ros2 launch argument for the ROS profile (repeatable)')
    parser.add_argument('--world', metavar='NAME.wbt',
                        help="World started at launch (ROS mode default: the profile's default world)")
    parser.add_argument('--no-autostart', action='store_true',
                        help='Start nothing until a page picks a world')
    parser.add_argument('--preview', action='store_true',
                        help='Run plain Webots without ROS: world controllers replaced, no robot drivers')
    parser.add_argument('--keep-controllers', action='store_true',
                        help='Like --preview, but run trusted world controllers; external drivers must be started separately')
    parser.add_argument('--prompt-topic', default='/user_prompt',
                        help='Topic (std_msgs/String) the chat box publishes to (default: /user_prompt)')
    parser.add_argument('--response-topic', default='/robot_response',
                        help='Topic (std_msgs/String) whose messages the chat shows as replies '
                             '(default: /robot_response)')
    parser.add_argument('--no-ros-bridge', action='store_true',
                        help='Do not expose ROS actions and topics to the page')
    args = parser.parse_args()
    try:
        executable = resolve_webots(args.webots)
    except ValueError as error:
        parser.error(str(error))
    if args.headless and not shutil.which('xvfb-run'):
        parser.error('--headless requires xvfb-run and xauth')
    if args.port == args.stream_port or not all(0 < p < 65536 for p in (args.port, args.stream_port)):
        parser.error('HTTP and stream ports must be different and between 1 and 65535')
    if any(':=' not in argument for argument in args.launch_arg):
        parser.error('--launch-arg expects NAME:=VALUE')
    if args.preview or args.keep_controllers:
        if args.ros_profile or args.launch_arg:
            parser.error('--ros-profile and --launch-arg cannot be combined with --preview or --keep-controllers')
    else:
        args.ros_profile = args.ros_profile or DEFAULT_PROFILE
        if not shutil.which('ros2'):
            parser.error('ROS 2 not found: source /opt/ros/jazzy/setup.bash and your workspace install/setup.bash, '
                         'use ./run_browser.sh, or pass --preview to run without ROS')
    simulation = Simulation(args.project, executable, args.stream_port, args.headless, args.keep_controllers,
                            args.ros_profile, args.launch_arg)
    if not simulation.worlds():
        parser.error('--project must contain a worlds/ directory with .wbt files'
                     + (f' compatible with the {args.ros_profile} profile' if args.ros_profile else ''))
    startup_world = None if args.no_autostart else (
        args.world or (simulation.default_world() if args.ros_profile else None))
    if startup_world and startup_world not in simulation.worlds():
        parser.error(f'--world {startup_world} is not one of: {", ".join(simulation.worlds())}')
    bridge = None
    if (args.ros_profile or args.keep_controllers) and not args.no_ros_bridge:
        try:
            from webots_browser.ros_bridge import RosBridge
            bridge = RosBridge(prompt_topic=args.prompt_topic, response_topic=args.response_topic)
        except ImportError as error:
            parser.error(f'ROS bridge unavailable ({error}). Source ROS 2, or pass --no-ros-bridge.')
        except Exception as error:  # e.g. rclpy's InvalidTopicNameException
            parser.error(f'--prompt-topic {args.prompt_topic} / --response-topic {args.response_topic}: {error}')
        simulation.on_restart = bridge.reset
    try:
        server = ThreadingHTTPServer((args.host, args.port), handler_for(simulation, bridge))
    except OSError as error:
        if bridge:
            bridge.shutdown()
        parser.error(f'Cannot serve on {args.host}:{args.port}: {error}')
    server.daemon_threads = False
    def terminate(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    mode = f'ROS profile {args.ros_profile}' if args.ros_profile else 'preview'
    print(f'Browser simulator: http://{args.host}:{args.port} (stream port {args.stream_port}, {mode}'
          f'{", ROS bridge" if bridge else ""})', flush=True)
    try:
        if startup_world:
            # Start before any page connects, so robots and ROS topics exist right away.
            print(f'Starting {startup_world}; ROS topics appear once Webots has loaded it.', flush=True)
            simulation.start(startup_world)
        server.serve_forever()
    except (ValueError, OSError) as error:
        print(f'Cannot start {startup_world} (is stream port {args.stream_port} in use?): {error}', flush=True)
        raise SystemExit(2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        simulation.stop()
        if bridge:
            bridge.shutdown()


if __name__ == '__main__':
    main()
