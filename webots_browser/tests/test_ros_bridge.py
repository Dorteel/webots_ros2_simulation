"""Bridge tests against real rclpy: a fake robot node, a Pick server and the HTTP API.

Skipped unless ROS 2 Jazzy and the simulation_actions workspace are sourced.
"""
import json
import os
import random
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
import tempfile
from urllib.error import HTTPError
from urllib.request import Request, urlopen

try:
    import rclpy
    from rclpy.action import ActionServer
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import Image, JointState, LaserScan
    from std_msgs.msg import Float64, String
    from simulation_actions.action import Pick
    ROS = True
except ImportError:
    ROS = False

if ROS:
    from webots_browser.ros_bridge import RosBridge, plain
from webots_browser.server import Simulation, handler_for


def setUpModule():
    # Keep test traffic away from any simulation running on the default domain.
    os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 230))
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'


@unittest.skipUnless(ROS, 'ROS 2 and simulation_actions must be sourced')
class BridgeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context = rclpy.Context()
        rclpy.init(args=[], context=cls.context)
        cls.robot = rclpy.create_node('fake_robot', namespace='tiago_1', context=cls.context)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        inventory = cls.robot.create_publisher(String, 'hardware_info', latched)
        cls.commands = []
        cls.robot.create_subscription(Float64, 'motors/head_1_joint/position',
                                      lambda msg: cls.commands.append(msg.data), 1)
        cls.joints = cls.robot.create_publisher(JointState, 'joint_states', 10)
        cls.twists = []
        cls.robot.create_subscription(TwistStamped, 'cmd_vel', cls.twists.append, 10)
        cls.prompts = []
        cls.robot.create_subscription(String, '/user_prompt', lambda msg: cls.prompts.append(msg.data), 10)
        cls.other_prompt = cls.robot.create_publisher(String, '/user_prompt', 10)
        cls.response = cls.robot.create_publisher(String, '/robot_response', 10)
        cls.camera = cls.robot.create_publisher(Image, 'camera/image', 10)
        cls.scan = cls.robot.create_publisher(LaserScan, 'scan', 10)
        cls.status = cls.robot.create_publisher(String, 'command_status', 10)
        inventory.publish(String(data=json.dumps({
            'robot_name': 'TIAGo', 'namespace': '/tiago_1', 'devices': [
                {'name': 'head_1_joint', 'type': 'Motor', 'unit': 'rad', 'min_position': -1.0,
                 'max_position': 1.0, 'max_velocity': 2.0, 'observable': True,
                 'command_topics': {'position': '/tiago_1/motors/head_1_joint/position'}},
                {'name': 'camera', 'type': 'Camera', 'observable': True, 'command_topics': {}}]})))
        cls.goals = []

        def execute(goal):
            cls.goals.append((goal.request.robot, goal.request.object))
            goal.publish_feedback(Pick.Feedback(status='Picking object'))
            result = Pick.Result()
            if goal.request.object == 'missing':
                result.message = 'Unknown object'
                goal.abort()
            else:
                result.success, result.message = True, 'Picked object'
                goal.succeed()
            return result
        cls.server = ActionServer(cls.robot, Pick, '/pick', execute_callback=execute)
        cls.executor = SingleThreadedExecutor(context=cls.context)
        cls.executor.add_node(cls.robot)
        cls.spinning = True
        cls.thread = threading.Thread(target=lambda: [cls.executor.spin_once(timeout_sec=.05)
                                                      for _ in iter(lambda: cls.spinning, False)])
        cls.thread.start()
        cls.bridge = RosBridge()

    @classmethod
    def tearDownClass(cls):
        cls.bridge.shutdown()
        cls.spinning = False
        cls.thread.join()
        cls.executor.shutdown()
        cls.robot.destroy_node()
        rclpy.shutdown(context=cls.context)

    def eventually(self, check, message, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            value = check()
            if value:
                return value
            time.sleep(.05)
        self.fail(message)

    def test_discovers_actions_and_robot_inventory(self):
        def ready():
            self.bridge.graph_cache = None
            graph = self.bridge.graph()
            return graph if graph['robots'] and graph['actions'] else None
        graph = self.eventually(ready, 'bridge did not discover the fake robot and /pick')
        self.assertEqual(graph['actions'], [{'name': '/pick', 'type': 'simulation_actions/action/Pick',
                                             'fields': {'robot': 'string', 'object': 'string'}}])
        robot = graph['robots'][0]
        self.assertEqual((robot['robot_name'], robot['namespace']), ('TIAGo', '/tiago_1'))
        self.assertEqual([m['name'] for m in robot['motors']], ['head_1_joint'])
        self.assertIn({'name': '/tiago_1/joint_states', 'type': 'sensor_msgs/msg/JointState'}, graph['topics'])

    def test_motor_commands_are_limited_to_advertised_topics(self):
        self.eventually(lambda: self.bridge.graph() and self.bridge.command_topics, 'no inventory')
        self.bridge.command('/tiago_1/motors/head_1_joint/position', 0.25)
        self.eventually(lambda: 0.25 in self.commands, 'motor command did not arrive')
        for topic, value in (('/cmd_vel', 1.0), ('/tiago_1/joint_states', 0.0),
                             ('/tiago_1/motors/head_1_joint/position', float('nan')),
                             ('/tiago_1/motors/head_1_joint/position', True)):
            with self.assertRaises(ValueError):
                self.bridge.command(topic, value)

    def test_action_goal_feedback_and_result(self):
        self.eventually(lambda: self.bridge.graph()['actions'] or setattr(self.bridge, 'graph_cache', None),
                        'no actions discovered')
        goal = self.bridge.send_goal('/pick', {'robot': 'TIAGo', 'object': 'cup'})
        record = self.eventually(lambda: self.bridge.goals[goal['id']]
                                 if self.bridge.goals[goal['id']]['state'] == 'succeeded' else None,
                                 'goal did not succeed')
        self.assertEqual(record['result'], {'success': True, 'message': 'Picked object'})
        self.assertIn(('TIAGo', 'cup'), self.goals)
        failed = self.bridge.send_goal('/pick', {'robot': 'TIAGo', 'object': 'missing'})
        self.eventually(lambda: self.bridge.goals[failed['id']]['state'] == 'aborted', 'goal did not abort')
        for name, values in (('/cmd_vel', {}), ('/pick', {'robot': 3}), ('/pick', {'extra': 'x'}), ('/pick', [])):
            with self.assertRaises(ValueError):
                self.bridge.send_goal(name, values)

    def test_topic_snapshots_scan_and_image(self):
        self.eventually(lambda: '/tiago_1/scan' in [t['name'] for t in self.bridge.graph()['topics']]
                        or setattr(self.bridge, 'graph_cache', None), 'topics not discovered')
        topics = ['/tiago_1/joint_states', '/tiago_1/scan', '/tiago_1/camera/image']
        self.bridge.state(0, topics)
        image = Image(height=2, width=3, encoding='rgb8', step=9, data=bytes(range(18)))
        scan = LaserScan(angle_min=-1.0, angle_increment=0.001, range_min=0.1, range_max=5.0,
                         ranges=[1.0] * 999 + [float('inf')])

        def publish_and_check():
            self.joints.publish(JointState(name=['head'], position=[0.5]))
            self.scan.publish(scan)
            self.camera.publish(image)
            state = self.bridge.state(0, topics)
            return state if all(s.get('count') for s in state['topics'].values()) else None
        state = self.eventually(publish_and_check, 'watched topics received no data')
        self.assertEqual(state['topics']['/tiago_1/joint_states']['data']['position'], [0.5])
        ranges = state['topics']['/tiago_1/scan']['data']['ranges']
        self.assertLessEqual(len(ranges), 360)
        self.assertIsNone(ranges[-1])  # inf is not valid JSON
        self.assertNotIn('data', state['topics']['/tiago_1/camera/image'])
        self.assertTrue(self.bridge.image('/tiago_1/camera/image').startswith(b'\xff\xd8'))
        with self.assertRaises(ValueError):
            self.bridge.image('/tiago_1/scan')
        self.assertIn('error', self.bridge.state(0, ['/nonexistent'])['topics']['/nonexistent'])

    def test_command_status_events(self):
        self.eventually(lambda: '/tiago_1/command_status' in self.bridge.status_subscriptions
                        or self.bridge.graph() and None, 'status topic not tracked')

        def publish_and_check():
            self.status.publish(String(data=json.dumps({'motor': 'm', 'mode': 'position',
                                                        'accepted': False, 'reason': 'too far'})))
            return [e for e in self.bridge.state(0)['events'] if 'too far' in e['text']]
        events = self.eventually(publish_and_check, 'command status not reported')
        self.assertEqual(events[0]['kind'], 'error')

    def test_drive_publishes_until_released(self):
        velocity = self.eventually(lambda: self.bridge.graph()['velocity'] or None, 'cmd_vel not discovered')
        self.assertEqual(velocity, [{'name': '/tiago_1/cmd_vel', 'type': 'geometry_msgs/msg/TwistStamped'}])
        self.eventually(lambda: self.bridge.node.count_subscribers('/tiago_1/cmd_vel') or None, 'no subscriber')
        del self.twists[:]
        self.bridge.drive('/tiago_1/cmd_vel', {'x': 0.3, 'yaw': -0.5})
        # Republished while held, then one stop message after DRIVE_HOLD without renewal.
        self.eventually(lambda: len(self.twists) >= 3 and self.twists[-1].twist.linear.x == 0.0,
                        'drive did not stop after the hold expired')
        moving = [t.twist for t in self.twists if t.twist.linear.x]
        self.assertGreaterEqual(len(moving), 2)
        self.assertEqual((moving[0].linear.x, moving[0].angular.z), (0.3, -0.5))
        self.assertEqual(self.bridge.drives, {})
        for topic, value in (('/cmd_vel', {'x': 1}), ('/tiago_1/joint_states', {'x': 1}),
                             ('/tiago_1/cmd_vel', {'x': 9}), ('/tiago_1/cmd_vel', {'roll': 1}),
                             ('/tiago_1/cmd_vel', {'x': float('nan')}), ('/tiago_1/cmd_vel', None)):
            with self.assertRaises(ValueError, msg=(topic, value)):
                self.bridge.drive(topic, value)

    def test_chat_prompts(self):
        self.eventually(lambda: self.bridge.prompt_publisher.get_subscription_count() >= 2,
                        'prompt subscribers not discovered')
        result = self.bridge.prompt('  Please set the table  ')
        self.assertEqual(result, {'topic': '/user_prompt', 'text': 'Please set the table'})
        self.eventually(lambda: 'Please set the table' in self.prompts, 'prompt not received by subscriber')
        # Messages from any other publisher on the topic join the shared history too.
        self.other_prompt.publish(String(data='from the command line'))
        state = self.eventually(lambda: (lambda st: st if len(st['chat']) >= 2 else None)(self.bridge.state(0)),
                                'chat history incomplete')
        self.assertEqual([(c['role'], c['text']) for c in state['chat']][:2],
                         [('user', 'Please set the table'), ('user', 'from the command line')])
        self.assertEqual((state['prompt_topic'], state['response_topic']), ('/user_prompt', '/robot_response'))
        # Replies come from whatever module publishes on the response topic.
        self.eventually(lambda: self.bridge.node.count_publishers('/robot_response') or None, 'no responder')
        self.response.publish(String(data='Setting the table now.'))
        replies = self.eventually(lambda: [c for c in self.bridge.state(0)['chat'] if c['role'] == 'robot'],
                                  'reply not in chat history')
        self.assertEqual(replies[0]['text'], 'Setting the table now.')
        newer = self.bridge.state(0, chat_since=state['chat'][0]['id'])['chat']
        self.assertEqual([c['text'] for c in newer], ['from the command line', 'Setting the table now.'])
        for bad in ('', '   ', None, 5, 'x' * 2001):
            with self.assertRaises(ValueError):
                self.bridge.prompt(bad)

    def test_http_routes(self):
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder) / 'worlds').mkdir()
            (Path(folder) / 'worlds/a.wbt').write_text('#VRML_SIM R2025a utf8\n')
            server = ThreadingHTTPServer(('127.0.0.1', 0), handler_for(Simulation(folder, 'webots'), self.bridge))
            thread = threading.Thread(target=server.serve_forever)
            thread.start()
            try:
                base = f'http://127.0.0.1:{server.server_port}/api'
                with urlopen(base + '/status') as response:
                    self.assertTrue(json.load(response)['ros'])
                with urlopen(base + '/ros/graph') as response:
                    self.assertIn('actions', json.load(response))
                with urlopen(base + '/ros/state?since=0&topic=/tiago_1/joint_states') as response:
                    self.assertIn('/tiago_1/joint_states', json.load(response)['topics'])
                request = Request(base + '/ros/prompt', json.dumps({'text': 'über ✓'}).encode(),
                                  {'Content-Type': 'application/json'})
                with urlopen(request) as response:
                    self.assertEqual(json.load(response)['text'], 'über ✓')
                self.eventually(lambda: 'über ✓' in self.prompts, 'HTTP prompt not published')
                for path, body in (('/ros/command', {'topic': '/cmd_vel', 'value': 1}),
                                   ('/ros/action', {'name': '/cmd_vel', 'goal': {}}),
                                   ('/ros/prompt', {'text': '  '})):
                    request = Request(base + path, json.dumps(body).encode(), {'Content-Type': 'application/json'})
                    with self.assertRaises(HTTPError) as error:
                        urlopen(request)
                    self.assertEqual(error.exception.code, 400)
            finally:
                server.shutdown()
                server.server_close()
                thread.join()


class DisabledBridgeTests(unittest.TestCase):
    def test_routes_report_disabled_bridge(self):
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder) / 'worlds').mkdir()
            server = ThreadingHTTPServer(('127.0.0.1', 0), handler_for(Simulation(folder, 'webots')))
            thread = threading.Thread(target=server.serve_forever)
            thread.start()
            try:
                base = f'http://127.0.0.1:{server.server_port}/api'
                with urlopen(base + '/status') as response:
                    self.assertFalse(json.load(response)['ros'])
                with self.assertRaises(HTTPError) as error:
                    urlopen(base + '/ros/graph')
                self.assertEqual(error.exception.code, 404)
                request = Request(base + '/ros/action', b'{"name":"/pick"}', {'Content-Type': 'application/json'})
                with self.assertRaises(HTTPError) as error:
                    urlopen(request)
                self.assertEqual(error.exception.code, 404)
            finally:
                server.shutdown()
                server.server_close()
                thread.join()


@unittest.skipUnless(ROS, 'ROS 2 must be sourced')
class PlainTests(unittest.TestCase):
    def test_plain_shortens_arrays_and_nulls_non_finite(self):
        data = plain(JointState(name=['a'] * 70, position=[float('nan')]))
        self.assertEqual(len(data['name']), 65)
        self.assertEqual(data['position'], [None])
