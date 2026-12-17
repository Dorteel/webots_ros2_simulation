"""Minimal ROS 2 bridge for the browser page.

The browser never gets general access to the ROS graph. It can:
- read any topic (snapshots are throttled, arrays are shortened, images become JPEG),
- send goals to action servers whose type belongs to an allow-listed package
  (``simulation_actions`` by default), and
- publish Float64 motor commands, but only on the command topics each robot
  advertises in its ``hardware_info`` inventory,
- drive robots: publish Twist/TwistStamped on ``*cmd_vel`` topics that some node
  subscribes to with one of those types, with capped speeds and a short hold, and
- publish chat text as ``std_msgs/String`` on one prompt topic (``/user_prompt`` by
  default). The chat history is everything seen on that topic, from any publisher,
  plus every reply on the response topic (``/robot_response``), which the page only reads.

rclpy is imported lazily so the service still runs without ROS in preview mode.
"""
import array
from collections import deque
import itertools
import json
import math
import threading
import time


GOAL_STATUS = {0: 'unknown', 1: 'accepted', 2: 'executing', 3: 'canceling',
               4: 'succeeded', 5: 'canceled', 6: 'aborted'}
IMAGE_TYPES = ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage')
ARRAY_LIMIT = 64
SCAN_POINTS = 360
IMAGE_WIDTH = 640
PROMPT_LIMIT = 2000  # characters
VELOCITY_TYPES = ('geometry_msgs/msg/Twist', 'geometry_msgs/msg/TwistStamped')
DRIVE_LIMIT = 2.0    # m/s or rad/s, per axis
DRIVE_HOLD = 0.5     # seconds a drive command lasts unless the page renews it
DRIVE_AXES = ('x', 'y', 'z', 'yaw')


def plain(value, limit=ARRAY_LIMIT):
    """Convert a ROS message to JSON-safe data, shortening long arrays."""
    if hasattr(value, 'get_fields_and_field_types'):
        return {name: plain(getattr(value, name), limit)
                for name in value.get_fields_and_field_types()}
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, (bytes, bytearray)):
        return f'<{len(value)} bytes>'
    if isinstance(value, (str, bool, int)) or value is None:
        return value
    if isinstance(value, (list, tuple, array.array)) or hasattr(value, 'tolist'):
        items = list(value)
        if items and isinstance(items[0], bytes):
            return f'<{len(items)} bytes>'
        converted = [plain(item, limit) for item in items[:limit]]
        if len(items) > limit:
            converted.append(f'… {len(items) - limit} more')
        return converted
    return str(value)


def scan_data(msg):
    """Keep a LaserScan drawable: downsample instead of truncating."""
    ranges = list(msg.ranges)
    stride = max(1, math.ceil(len(ranges) / SCAN_POINTS))
    return {'header': plain(msg.header), 'angle_min': msg.angle_min,
            'angle_increment': msg.angle_increment * stride,
            'range_min': msg.range_min, 'range_max': msg.range_max,
            'ranges': [r if math.isfinite(r) else None for r in ranges[::stride]]}


def encode_jpeg(msg, type_name):
    """Return JPEG bytes for Image/CompressedImage, scaled to a browser-friendly width."""
    import cv2
    import numpy as np
    if type_name == 'sensor_msgs/msg/CompressedImage':
        if 'jpeg' in msg.format.lower() or 'jpg' in msg.format.lower():
            return bytes(msg.data)
        image = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_UNCHANGED)
        if image is None:
            raise ValueError(f'Cannot decode compressed image format {msg.format!r}')
    else:
        encoding = msg.encoding.lower()
        channels, dtype = {
            'rgb8': (3, np.uint8), 'bgr8': (3, np.uint8), 'rgba8': (4, np.uint8),
            'bgra8': (4, np.uint8), 'mono8': (1, np.uint8), '8uc1': (1, np.uint8),
            'mono16': (1, np.uint16), '16uc1': (1, np.uint16), '32fc1': (1, np.float32),
        }.get(encoding, (None, None))
        if channels is None:
            raise ValueError(f'Unsupported image encoding {msg.encoding!r}')
        item = np.dtype(dtype).itemsize
        rows = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
        pixels = rows[:, :msg.width * channels * item].copy().view(dtype)
        if msg.is_bigendian != (np.dtype(dtype).byteorder == '>'):
            pixels = pixels.byteswap() if item > 1 else pixels
        image = pixels.reshape(msg.height, msg.width, channels) if channels > 1 else \
            pixels.reshape(msg.height, msg.width)
        if channels == 1 and dtype is not np.uint8:
            # Depth: normalize finite values into 0–255 for display.
            depth = image.astype(np.float32)
            finite = np.isfinite(depth) & (depth > 0)
            span = depth[finite].max() - depth[finite].min() if finite.any() else 0
            scaled = np.zeros(depth.shape, np.uint8)
            if span > 0:
                scaled[finite] = 255 - (depth[finite] - depth[finite].min()) / span * 255
            image = scaled
        elif encoding == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        elif encoding == 'rgba8':
            image = cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
        elif encoding == 'bgra8':
            image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    if image.shape[1] > IMAGE_WIDTH:
        height = round(image.shape[0] * IMAGE_WIDTH / image.shape[1])
        image = cv2.resize(image, (IMAGE_WIDTH, height), interpolation=cv2.INTER_AREA)
    ok, data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        raise ValueError('JPEG encoding failed')
    return data.tobytes()


class RosBridge:
    MAX_WATCHES = 24
    IDLE_SECONDS = 15.0
    GRAPH_SECONDS = 1.0

    def __init__(self, action_packages=('simulation_actions',), node_name='webots_browser_bridge',
                 prompt_topic='/user_prompt', response_topic='/robot_response'):
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.validate_full_topic_name import validate_full_topic_name
        from std_msgs.msg import String
        validate_full_topic_name(prompt_topic)  # raises on an invalid or relative name
        validate_full_topic_name(response_topic)
        if prompt_topic == response_topic:
            raise ValueError('prompt and response topics must differ')
        self.rclpy = rclpy
        self.action_packages = tuple(action_packages)
        self.context = rclpy.Context()
        rclpy.init(args=[], context=self.context)
        self.node = rclpy.create_node(node_name, context=self.context)
        self.executor = MultiThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.lock = threading.RLock()
        self.watches = {}        # topic -> {type, subscription, msg, count, received, requested, image}
        self.inventory = {}      # hardware_info topic -> {subscription, info}
        self.status_subscriptions = {}
        self.command_topics = {}  # motor command topic -> {robot, motor, mode, min, max}
        self.publishers = {}
        self.clients = {}         # action name -> (type, client)
        self.goals = {}           # local goal id -> record
        self.goal_ids = itertools.count(1)
        self.events = deque(maxlen=300)
        self.event_ids = itertools.count(1)
        self.last_event = 0
        self.graph_cache = None
        self.graph_time = 0.0
        # Chat: publish prompts and record every message on the prompt topic (ours
        # included, via the subscription) and on the response topic, so all visitors
        # and other publishers share one history. Nothing publishes responses yet:
        # a separate module is expected to answer prompts there.
        self.prompt_topic = prompt_topic
        self.response_topic = response_topic
        self.chat = deque(maxlen=200)
        self.chat_ids = itertools.count(1)
        self.last_chat = 0
        self.prompt_publisher = self.node.create_publisher(String, prompt_topic, 10)
        self.chat_subscriptions = [
            self.node.create_subscription(String, prompt_topic, lambda m: self._on_chat('user', m), 10),
            self.node.create_subscription(String, response_topic, lambda m: self._on_chat('robot', m), 10)]
        # Drive: topic -> {publisher, type, velocity, until}; republished at 10 Hz because
        # velocity controllers stop on their own when commands stop arriving.
        self.velocity_topics = {}
        self.drives = {}
        self.drive_timer = self.node.create_timer(0.1, self._drive_tick)
        self.running = True
        self.thread = threading.Thread(target=self._spin, name='ros-bridge', daemon=True)
        self.thread.start()

    # -- lifecycle --------------------------------------------------------
    def _spin(self):
        while self.running and self.context.ok():
            try:
                self.executor.spin_once(timeout_sec=0.1)
            except Exception as error:  # Keep the bridge alive; report the failure.
                if self.running:
                    self.event('error', f'ROS executor: {error}')

    def shutdown(self):
        self.running = False
        self.thread.join(timeout=2)
        self.executor.shutdown()
        self.node.destroy_node()
        self.rclpy.shutdown(context=self.context)

    def reset(self):
        """Forget per-simulation state after a restart; keep watched topic names."""
        with self.lock:
            for goal in self.goals.values():
                if goal['state'] in ('sending', 'accepted', 'executing'):
                    goal['state'] = 'lost'
            for entry in self.inventory.values():
                entry['info'] = None
            self.command_topics.clear()
            self.drives.clear()
            for watch in self.watches.values():
                watch.update(msg=None, count=0, received=None, jpeg=None)
            self.graph_cache = None
        self.event('info', 'Simulation restarted; waiting for ROS interfaces.')

    def event(self, kind, text, **data):
        with self.lock:
            self.last_event = next(self.event_ids)
            self.events.append(dict(id=self.last_event, time=time.time(), kind=kind,
                                    text=text, **data))

    # -- discovery --------------------------------------------------------
    def graph(self):
        with self.lock:
            now = time.monotonic()
            if self.graph_cache is not None and now - self.graph_time < self.GRAPH_SECONDS:
                return self.graph_cache
            from rclpy.action import get_action_names_and_types
            topics = sorted((name, types[0]) for name, types in
                            self.node.get_topic_names_and_types() if types)
            topic_types = dict(topics)
            self._track_inventory(topic_types)
            actions = []
            for name, types in get_action_names_and_types(self.node):
                if not types or not self._allowed_action(types[0]):
                    continue
                try:
                    fields = self._action_type(types[0]).Goal.get_fields_and_field_types()
                except (AttributeError, ImportError, ValueError) as error:
                    self.event('error', f'Cannot load {types[0]}: {error}')
                    continue
                actions.append(dict(name=name, type=types[0], fields=fields))
            robots = [entry['info'] for entry in self.inventory.values() if entry['info']]
            self.velocity_topics = {}
            for name, _ in topics:
                if not name.endswith('cmd_vel'):
                    continue
                kinds = {info.topic_type for info in self.node.get_subscriptions_info_by_topic(name)
                         if info.node_name != self.node.get_name()} & set(VELOCITY_TYPES)
                if kinds:  # TwistStamped (sorts last) wins if subscribers disagree
                    self.velocity_topics[name] = sorted(kinds)[-1]
            hidden = ('/rosout', '/parameter_events')
            self.graph_cache = dict(
                topics=[dict(name=n, type=t) for n, t in topics
                        if n not in hidden and '/_action/' not in n],
                actions=sorted(actions, key=lambda a: a['name']),
                velocity=[dict(name=n, type=t) for n, t in sorted(self.velocity_topics.items())],
                robots=sorted(robots, key=lambda r: r.get('namespace', '')))
            self.graph_time = now
            return self.graph_cache

    def _allowed_action(self, type_name):
        return any(type_name.startswith(package + '/action/') for package in self.action_packages)

    @staticmethod
    def _action_type(type_name):
        from rosidl_runtime_py.utilities import get_action
        return get_action(type_name)

    @staticmethod
    def _message_type(type_name):
        from rosidl_runtime_py.utilities import get_message
        return get_message(type_name)

    def _track_inventory(self, topic_types):
        """Subscribe to every robot's latched hardware inventory and command status."""
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, type_name in topic_types.items():
            if type_name != 'std_msgs/msg/String':
                continue
            if topic.endswith('/hardware_info') and topic not in self.inventory:
                self.inventory[topic] = dict(info=None, subscription=self.node.create_subscription(
                    String, topic, lambda msg, t=topic: self._on_inventory(t, msg), latched))
            elif topic.endswith('/command_status') and topic not in self.status_subscriptions:
                self.status_subscriptions[topic] = self.node.create_subscription(
                    String, topic, lambda msg, t=topic: self._on_command_status(t, msg), 10)

    def _on_inventory(self, topic, msg):
        try:
            info = json.loads(msg.data)
        except ValueError:
            self.event('error', f'{topic}: invalid JSON inventory')
            return
        robot = info.get('robot_name', topic)
        motors = []
        with self.lock:
            for device in info.get('devices', []):
                for mode, command in (device.get('command_topics') or {}).items():
                    self.command_topics[command] = dict(
                        robot=robot, motor=device.get('name'), mode=mode,
                        min=device.get('min_position') if mode == 'position' else None,
                        max=device.get('max_position') if mode == 'position' else None,
                        max_velocity=device.get('max_velocity'))
                if device.get('command_topics'):
                    motors.append(dict(name=device.get('name'), unit=device.get('unit'),
                                       min_position=device.get('min_position'),
                                       max_position=device.get('max_position'),
                                       max_velocity=device.get('max_velocity'),
                                       command_topics=device['command_topics']))
            sensors = [dict(name=d.get('name'), type=d.get('type'))
                       for d in info.get('devices', []) if d.get('observable') and not d.get('command_topics')]
            self.inventory[topic]['info'] = dict(robot_name=robot, namespace=info.get('namespace'),
                                                 motors=motors, sensors=sensors)
            self.graph_cache = None
        self.event('info', f'{robot}: {len(motors)} commandable motors discovered')

    def _on_command_status(self, topic, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = {'raw': msg.data}
        ok = data.get('accepted', True)
        text = (f"{data.get('motor', '?')} {data.get('mode', data.get('event', ''))}: "
                f"{'accepted' if ok else data.get('reason', 'rejected')}")
        self.event('command' if ok else 'error', f'{topic.rsplit("/", 2)[0]} {text}', data=data)

    # -- topics -----------------------------------------------------------
    def _watch(self, topic):
        """Ensure a subscription; must be called with the lock held."""
        watch = self.watches.get(topic)
        if watch is None:
            type_name = dict((t['name'], t['type']) for t in self.graph()['topics']).get(topic)
            if type_name is None:
                raise ValueError(f'Unknown topic {topic}')
            if len(self.watches) >= self.MAX_WATCHES:
                raise ValueError(f'At most {self.MAX_WATCHES} topics can be watched at once')
            from rclpy.qos import qos_profile_sensor_data
            message_type = self._message_type(type_name)
            watch = dict(type=type_name, msg=None, count=0, received=None, jpeg=None,
                         image=type_name in IMAGE_TYPES)
            # Best effort matches both reliable and best-effort publishers.
            watch['subscription'] = self.node.create_subscription(
                message_type, topic, lambda msg, w=watch: self._on_message(w, msg),
                qos_profile_sensor_data)
            self.watches[topic] = watch
        watch['requested'] = time.monotonic()
        return watch

    def _on_message(self, watch, msg):
        with self.lock:
            watch.update(msg=msg, count=watch['count'] + 1, received=time.time(), jpeg=None)

    def _expire(self):
        now = time.monotonic()
        for topic, watch in list(self.watches.items()):
            if now - watch['requested'] > self.IDLE_SECONDS:
                self.node.destroy_subscription(watch['subscription'])
                del self.watches[topic]

    def state(self, since=0, topics=(), chat_since=0):
        with self.lock:
            self._expire()
            snapshots = {}
            for topic in topics:
                try:
                    watch = self._watch(topic)
                except ValueError as error:
                    snapshots[topic] = dict(error=str(error))
                    continue
                snapshot = dict(type=watch['type'], count=watch['count'], received=watch['received'])
                msg = watch['msg']
                if msg is not None and not watch['image']:
                    snapshot['data'] = scan_data(msg) if watch['type'] == 'sensor_msgs/msg/LaserScan' \
                        else plain(msg)
                snapshots[topic] = snapshot
            return dict(events=[e for e in self.events if e['id'] > since], last_event=self.last_event,
                        chat=[c for c in self.chat if c['id'] > chat_since], last_chat=self.last_chat,
                        prompt_topic=self.prompt_topic, response_topic=self.response_topic,
                        topics=snapshots,
                        goals={i: {k: v for k, v in g.items() if k != 'handle'}
                               for i, g in self.goals.items()})

    def image(self, topic):
        with self.lock:
            watch = self._watch(topic)
            if not watch['image']:
                raise ValueError(f'{topic} is not an image topic')
            if watch['msg'] is None:
                return None
            if watch['jpeg'] is None:
                watch['jpeg'] = encode_jpeg(watch['msg'], watch['type'])
            return watch['jpeg']

    # -- commands ---------------------------------------------------------
    def command(self, topic, value):
        """Publish a motor command on a topic advertised by a robot's inventory."""
        from std_msgs.msg import Float64
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('value must be a finite number')
        with self.lock:
            target = self.command_topics.get(topic)
            if target is None:
                raise ValueError(f'{topic} is not an advertised motor command topic')
            publisher = self.publishers.get(topic)
            if publisher is None:
                publisher = self.publishers[topic] = self.node.create_publisher(Float64, topic, 1)
        publisher.publish(Float64(data=float(value)))
        self.event('command', f"{target['robot']} {target['motor']} {target['mode']} ← {value}")
        return dict(topic=topic, value=value)

    def drive(self, topic, velocity):
        """Drive a robot for DRIVE_HOLD seconds; the page renews this while a key is held."""
        if not isinstance(velocity, dict) or set(velocity) - set(DRIVE_AXES):
            raise ValueError(f'velocity must be an object with keys from {", ".join(DRIVE_AXES)}')
        values = {}
        for axis in DRIVE_AXES:
            value = velocity.get(axis, 0)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'{axis} must be a finite number')
            if abs(value) > DRIVE_LIMIT:
                raise ValueError(f'{axis} must be within ±{DRIVE_LIMIT}')
            values[axis] = float(value)
        with self.lock:
            kind = self.velocity_topics.get(topic)
            if kind is None:
                self.graph_cache = None
                self.graph()
                kind = self.velocity_topics.get(topic)
            if kind is None:
                raise ValueError(f'{topic} is not a velocity topic that a robot subscribes to')
            publisher = self.publishers.get((topic, kind))
            if publisher is None:
                publisher = self.publishers[(topic, kind)] = self.node.create_publisher(
                    self._message_type(kind), topic, 1)
            moving = any(values.values())
            if moving:
                self.drives[topic] = dict(publisher=publisher, type=kind, velocity=values,
                                          until=time.monotonic() + DRIVE_HOLD)
            else:
                self.drives.pop(topic, None)
        self._publish_velocity(publisher, kind, values)
        return dict(topic=topic, type=kind, velocity=values)

    def _publish_velocity(self, publisher, kind, values):
        message = self._message_type(kind)()
        # A zero TwistStamped stamp means "now" to ros2_control's velocity controllers,
        # whatever clock (simulation or wall) they use.
        twist = message.twist if kind.endswith('TwistStamped') else message
        twist.linear.x, twist.linear.y, twist.linear.z = values['x'], values['y'], values['z']
        twist.angular.z = values['yaw']
        publisher.publish(message)

    def _drive_tick(self):
        now = time.monotonic()
        with self.lock:
            active, expired = [], []
            for topic, drive in list(self.drives.items()):
                (active if drive['until'] > now else expired).append(drive)
                if drive['until'] <= now:
                    del self.drives[topic]
        for drive in active:
            self._publish_velocity(drive['publisher'], drive['type'], drive['velocity'])
        for drive in expired:  # the page stopped renewing: stop the robot
            self._publish_velocity(drive['publisher'], drive['type'], dict.fromkeys(DRIVE_AXES, 0.0))

    def prompt(self, text):
        """Publish one chat message as std_msgs/String on the prompt topic."""
        from std_msgs.msg import String
        if not isinstance(text, str):
            raise ValueError('text must be a string')
        text = text.strip()
        if not text:
            raise ValueError('Message is empty')
        if len(text) > PROMPT_LIMIT:
            raise ValueError(f'Message is longer than {PROMPT_LIMIT} characters')
        self.prompt_publisher.publish(String(data=text))
        return dict(topic=self.prompt_topic, text=text)

    def _on_chat(self, role, msg):
        with self.lock:
            self.last_chat = next(self.chat_ids)
            self.chat.append(dict(id=self.last_chat, time=time.time(), role=role, text=msg.data))

    def send_goal(self, name, values):
        if not isinstance(name, str) or not isinstance(values, dict):
            raise ValueError('Expected an action name and a goal object')
        action = next((a for a in self.graph()['actions'] if a['name'] == name), None)
        if action is None:
            raise ValueError(f'{name} is not an available {"/".join(self.action_packages)} action')
        action_type = self._action_type(action['type'])
        goal = action_type.Goal()
        unknown = set(values) - set(action['fields'])
        if unknown:
            raise ValueError(f'Unknown goal fields: {", ".join(sorted(unknown))}')
        for field, kind in action['fields'].items():
            if field in values:
                setattr(goal, field, self._coerce(field, kind, values[field]))
        from rclpy.action import ActionClient
        with self.lock:
            cached = self.clients.get(name)
            if cached is None or cached[0] != action['type']:
                cached = self.clients[name] = (action['type'], ActionClient(self.node, action_type, name))
            client = cached[1]
            goal_id = next(self.goal_ids)
            record = dict(id=goal_id, action=name, goal=plain(goal), state='sending',
                          feedback=None, result=None, started=time.time(), handle=None)
            self.goals[goal_id] = record
            while len(self.goals) > 50:
                del self.goals[min(self.goals)]
        if not client.wait_for_server(timeout_sec=2.0):
            record['state'] = 'unavailable'
            raise ValueError(f'Action server {name} is not responding')
        self.event('action', f'{name} goal #{goal_id} sent', goal=record['goal'])
        future = client.send_goal_async(goal, feedback_callback=lambda f: self._on_feedback(record, f))
        future.add_done_callback(lambda f: self._on_response(record, f))
        return {k: v for k, v in record.items() if k != 'handle'}

    @staticmethod
    def _coerce(field, kind, value):
        if kind == 'string':
            if not isinstance(value, str) or len(value) > 256:
                raise ValueError(f'{field} must be a string of at most 256 characters')
            return value
        if kind == 'boolean':
            if not isinstance(value, bool):
                raise ValueError(f'{field} must be true or false')
            return value
        if kind in ('double', 'float'):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'{field} must be a finite number')
            return float(value)
        if 'int' in kind:
            if isinstance(value, bool) or not isinstance(value, int):
                raise ValueError(f'{field} must be an integer')
            return value
        raise ValueError(f'{field} has unsupported type {kind}')

    def _on_feedback(self, record, feedback):
        record['feedback'] = plain(feedback.feedback)
        record['state'] = 'executing'
        self.event('feedback', f"{record['action']} #{record['id']}: "
                   f"{json.dumps(record['feedback'])}")

    def _on_response(self, record, future):
        try:
            handle = future.result()
        except Exception as error:
            record['state'] = 'failed'
            self.event('error', f"{record['action']} #{record['id']} failed: {error}")
            return
        if not handle.accepted:
            record['state'] = 'rejected'
            self.event('error', f"{record['action']} #{record['id']} rejected (server busy?)")
            return
        record.update(state='accepted', handle=handle)
        handle.get_result_async().add_done_callback(lambda f: self._on_result(record, f))

    def _on_result(self, record, future):
        try:
            response = future.result()
        except Exception as error:
            record['state'] = 'failed'
            self.event('error', f"{record['action']} #{record['id']} failed: {error}")
            return
        record['result'] = plain(response.result)
        record['state'] = GOAL_STATUS.get(response.status, str(response.status))
        message = record['result'].get('message') if isinstance(record['result'], dict) else None
        self.event('result' if record['state'] == 'succeeded' else 'error',
                   f"{record['action']} #{record['id']} {record['state']}"
                   + (f': {message}' if message else ''), result=record['result'])

    def cancel(self, goal_id):
        with self.lock:
            record = self.goals.get(goal_id)
        if record is None or record.get('handle') is None:
            raise ValueError('No running goal with that id')
        record['handle'].cancel_goal_async()
        record['state'] = 'canceling'
        self.event('action', f"{record['action']} #{goal_id} cancel requested")
        return {k: v for k, v in record.items() if k != 'handle'}
