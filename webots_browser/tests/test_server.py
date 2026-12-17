import concurrent.futures
import json
import os
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from webots_browser.server import Simulation, handler_for, resolve_webots, remote_missing_assets
from webots_browser.cache_assets import references


class ResolverTests(unittest.TestCase):
    def test_asset_references_skip_dynamic_and_untrusted_urls(self):
        source = '''"textures/a.jpg" "webots://projects/a.proto"
        "textures/' + name + '.jpg" "https://example.com/a.proto"'''
        self.assertEqual(list(references(source,
            'https://raw.githubusercontent.com/cyberbotics/webots/R2023a/projects/test.proto')),
            ['https://raw.githubusercontent.com/cyberbotics/webots/R2023a/projects/textures/a.jpg',
             'https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/a.proto'])
    def test_only_missing_builtin_assets_are_rewritten(self):
        with tempfile.TemporaryDirectory() as folder:
            home = Path(folder)
            (home / 'projects').mkdir()
            (home / 'projects/present.proto').touch()
            source = '"webots://projects/present.proto" "webots://projects/missing.proto" "local.proto"'
            converted = remote_missing_assets(source, home)
            self.assertIn('"webots://projects/present.proto"', converted)
            self.assertIn('"https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/missing.proto"', converted)
            self.assertIn('"local.proto"', converted)
    @patch.dict('os.environ', {}, clear=True)
    def test_standard_install_outside_path(self):
        with patch('webots_browser.server.shutil.which',
                   side_effect=lambda path: path if path == '/usr/local/webots/webots' else None):
            self.assertEqual(resolve_webots(), '/usr/local/webots/webots')

    @patch.dict('os.environ', {'ROS2_WEBOTS_HOME': '/ros-webots', 'WEBOTS_HOME': '/other'}, clear=True)
    def test_override_precedence(self):
        with patch('webots_browser.server.shutil.which', side_effect=lambda path: path):
            self.assertEqual(resolve_webots('/explicit/webots'), '/explicit/webots')
            self.assertEqual(resolve_webots(), '/ros-webots/webots')

    @patch.dict('os.environ', {'WEBOTS_HOME': '/missing'}, clear=True)
    def test_invalid_override_does_not_fall_back(self):
        with patch('webots_browser.server.shutil.which', return_value=None) as which:
            with self.assertRaisesRegex(ValueError, 'Configured Webots'):
                resolve_webots()
            which.assert_called_once_with('/missing/webots')

    @patch.dict('os.environ', {}, clear=True)
    def test_missing_installation(self):
        with patch('webots_browser.server.shutil.which', return_value=None):
            with self.assertRaisesRegex(ValueError, 'install-webots.sh'):
                resolve_webots()


class ServiceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        (self.root / 'worlds').mkdir()
        (self.root / 'protos').mkdir()
        self.source = '#VRML_SIM R2025a utf8\nRobot {\n  controller "<extern>"\n}\n'
        (self.root / 'worlds' / 'a.wbt').write_text(self.source)
        (self.root / 'worlds' / 'b.wbt').write_text(self.source)
        self.fake = self.root / 'fake_webots'
        self.fake.write_text('''#!/usr/bin/env python3
import socket, sys
port = int(next(a.split('=')[1] for a in sys.argv if a.startswith('--port=')))
with socket.socket() as server:
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('127.0.0.1', port))
    server.listen()
    print('__WEBOTS_BROWSER_READY__', flush=True)
    while True:
        connection, _ = server.accept()
        connection.close()
''')
        self.fake.chmod(0o755)
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 0))
            port = probe.getsockname()[1]
        self.sim = Simulation(self.root, str(self.fake), port)
        self.addCleanup(self.sim.stop)

    def wait_ready(self):
        for _ in range(100):
            if self.sim.status()['ready']:
                return
            time.sleep(.02)
        self.fail('fake simulator did not become ready')

    def test_refresh_concurrent_start_restart_and_cleanup(self):
        with concurrent.futures.ThreadPoolExecutor(4) as pool:
            list(pool.map(lambda _: self.sim.start('a.wbt'), range(4)))
        self.wait_ready()
        self.assertEqual(self.sim.generation, 1)
        process = self.sim.process
        runtime = Path(self.sim.workspace.name)
        self.assertIn('controller "<none>"', (runtime / 'worlds/a.wbt').read_text())
        self.assertEqual((self.root / 'worlds/a.wbt').read_text(), self.source)
        self.assertTrue((runtime / 'protos').is_dir())
        self.assertFalse((runtime / 'protos').is_symlink())
        with self.assertRaises(ValueError):
            self.sim.start('b.wbt')
        self.sim.start('b.wbt', restart=True)
        self.wait_ready()
        self.assertIsNotNone(process.poll())
        self.assertFalse(runtime.exists())
        self.assertEqual(self.sim.generation, 2)
        process = self.sim.process
        runtime = Path(self.sim.workspace.name)
        self.sim.stop()
        self.assertIsNotNone(process.poll())
        self.assertFalse(runtime.exists())
        self.assertFalse(self.sim.status()['running'])

    def test_world_confinement(self):
        outside = self.root / 'outside.wbt'
        outside.write_text(self.source)
        (self.root / 'worlds/escape.wbt').symlink_to(outside)
        for value in ('../outside.wbt', str(outside), 'escape.wbt', None, [], '.hidden.wbt'):
            with self.assertRaises(ValueError):
                self.sim.start(value)
        self.assertEqual(self.sim.worlds(), ['a.wbt', 'b.wbt'])

    def test_preserve_controllers_and_failed_start_cleanup(self):
        self.sim.keep_controllers = True
        self.sim.start('a.wbt')
        self.assertTrue((Path(self.sim.workspace.name) / 'worlds/a.wbt').read_text().startswith(self.source))
        self.sim.stop()
        self.sim.executable = '/missing/webots'
        with self.assertRaises(FileNotFoundError):
            self.sim.start('a.wbt')
        self.assertIsNone(self.sim.workspace)
        self.assertFalse(self.sim.status()['running'])

    def test_occupied_stream_port(self):
        with socket.socket() as occupied:
            occupied.bind(('0.0.0.0', self.sim.port))
            occupied.listen()
            with self.assertRaises(OSError):
                self.sim.start('a.wbt')
        self.assertIsNone(self.sim.process)

    def test_open_port_is_not_scene_readiness(self):
        self.sim.start('a.wbt')
        self.wait_ready()
        self.sim.scene_started.clear()
        self.assertTrue(self.sim.status()['running'])
        self.assertFalse(self.sim.status()['ready'])

    def fake_ros2(self):
        bin_dir = self.root / 'bin'
        bin_dir.mkdir()
        record = self.root / 'argv.json'
        fake = bin_dir / 'ros2'
        # Mimic ros2 launch: prefixed child output, a listening Webots port.
        fake.write_text(f'''#!/usr/bin/env python3
import json, signal, socket, sys
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
json.dump(sys.argv[1:], open({str(record)!r}, 'w'))
port = int(next(a.split(':=')[1] for a in sys.argv if a.startswith('port:=')))
with socket.socket() as server:
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('127.0.0.1', port))
    server.listen()
    print('[webots-1] ERROR: something to report', flush=True)
    print('[webots-1] __WEBOTS_BROWSER_READY__', flush=True)
    while True:
        server.accept()[0].close()
''')
        fake.chmod(0o755)
        return bin_dir, record

    @patch('webots_browser.server.installed_package', return_value=None)
    def test_ros_profile_runs_launch_with_stream_port(self, _):
        bin_dir, record = self.fake_ros2()
        (self.root / 'worlds/generic_x.wbt').write_text(
            '#VRML_SIM R2025a utf8\nRobot {\n  name "Bot"\n  controller "<extern>"\n}\n')
        sim = Simulation(self.root, str(self.fake), self.sim.port, profile='generic',
                         launch_arguments=['seed:=4'])
        self.addCleanup(sim.stop)
        self.assertEqual(sim.worlds(), ['generic_x.wbt'])
        with self.assertRaises(ValueError):
            sim.start('a.wbt')
        restarts = []
        sim.on_restart = lambda: restarts.append(True)
        with patch.dict('os.environ', {'PATH': f'{bin_dir}:{os.environ["PATH"]}'}):
            sim.start('generic_x.wbt')
        self.sim = sim
        self.wait_ready()
        argv = json.loads(record.read_text())
        runtime = Path(sim.workspace.name)
        self.assertEqual(argv[:2], ['launch', str(self.root / 'launch/generic.launch.py')])
        self.assertIn(f'world:={runtime / "worlds/generic_x.wbt"}', argv)
        self.assertIn(f'port:={sim.port}', argv)
        self.assertIn('stream:=true', argv)
        self.assertIn('robots:=["Bot"]', argv)
        self.assertEqual(argv[-1], 'seed:=4')
        self.assertIn('controller "<extern>"', (runtime / 'worlds/generic_x.wbt').read_text())
        self.assertEqual(sim.status()['messages'], ['ERROR: something to report'])
        self.assertEqual(sim.status()['launch'], 'generic.launch.py (generic)')
        self.assertEqual(restarts, [True])

    def test_catalog_groups_launches_and_runs_examples(self):
        bin_dir, record = self.fake_ros2()
        (self.root / 'worlds/generic_x.wbt').write_text('#VRML_SIM R2025a utf8\n')
        (self.root / 'worlds/x_ros2.wbt').write_text('#VRML_SIM R2025a utf8\n# fallback_action_supervisor\n')
        share = self.root / 'share'
        (share / 'launch').mkdir(parents=True)
        (share / 'launch/robot_launch.py').write_text('')
        installed = lambda name: share if name == 'webots_ros2_turtlebot' else None
        sim = Simulation(self.root, str(self.fake), self.sim.port, profile='multi-robot')
        self.addCleanup(sim.stop)
        with patch('webots_browser.server.installed_package', installed):
            catalog = {e['id']: e for e in sim.catalog()}
            self.assertEqual(catalog['x_ros2.wbt']['profile'], 'tiago')
            self.assertEqual(catalog['generic_x.wbt']['profile'], 'generic')
            self.assertNotIn('a.wbt', catalog)  # no repository launch is written for it
            turtlebot = 'example:webots_ros2_turtlebot/robot_launch.py'
            self.assertTrue(catalog[turtlebot]['available'])
            self.assertFalse(catalog['example:webots_ros2_tesla/robot_launch.py']['available'])
            self.assertEqual(sim.worlds(), ['x_ros2.wbt', 'generic_x.wbt', turtlebot])
            with self.assertRaises(ValueError):
                sim.start('example:webots_ros2_tesla/robot_launch.py')
            with patch.dict('os.environ', {'PATH': f'{bin_dir}:{os.environ["PATH"]}'}):
                sim.start(turtlebot)
        self.sim = sim
        self.wait_ready()
        self.assertEqual(json.loads(record.read_text()), [
            'launch', str(self.root / 'launch/webots_example.launch.py'),
            'package:=webots_ros2_turtlebot', 'launch_file:=robot_launch.py', f'port:={sim.port}'])
        self.assertIsNone(sim.workspace)  # examples run from their installed package
        self.assertEqual(sim.status()['launch'], 'webots_ros2_turtlebot/robot_launch.py')

    def test_http_api(self):
        server = ThreadingHTTPServer(('127.0.0.1', 0), handler_for(self.sim))
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        base = f'http://127.0.0.1:{server.server_port}'
        with urlopen(base + '/api/worlds') as response:
            self.assertEqual([(w['id'], w['label'], w['group']) for w in json.load(response)],
                             [('a.wbt', 'a', 'Project worlds'), ('b.wbt', 'b', 'Project worlds')])
        with urlopen(base + '/') as response:
            self.assertIn(b'<webots-view>', response.read())
        for path, body, origin, code in (
            ('start', {'world': '../outside.wbt'}, base, 400),
            ('start', {'world': 'a.wbt'}, 'http://untrusted.invalid', 403),
            ('unknown', {}, base, 404),
            ('start', [], base, 400),
        ):
            request = Request(base + '/api/' + path, json.dumps(body).encode(),
                              {'Content-Type': 'application/json', 'Origin': origin})
            with self.assertRaises(HTTPError) as error:
                urlopen(request)
            self.assertEqual(error.exception.code, code)
        request = Request(base + '/api/start', b'{"world":"a.wbt"}',
                          {'Content-Type': 'application/json', 'Origin': base})
        with urlopen(request) as response:
            self.assertTrue(json.load(response)['running'])
        self.wait_ready()
        with urlopen(base + '/api/status') as response:
            self.assertTrue(json.load(response)['ready'])
        request = Request(base + '/api/stop', b'{}', {'Content-Type': 'application/json'})
        with urlopen(request) as response:
            self.assertFalse(json.load(response)['running'])


if __name__ == '__main__':
    unittest.main()
