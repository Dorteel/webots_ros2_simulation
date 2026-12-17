// ROS panel: robots (motor commands), actions, sensor tiles and an event log,
// plus the chat under the 3D view: prompts out as std_msgs/String, replies shown from the response topic.
// Talks only to this service's /api/ros/* endpoints; it never opens a ROS connection itself.
const panel = document.querySelector('#ros-panel');
const robotsBox = panel.querySelector('#ros-robots');
const actionSelect = panel.querySelector('#ros-action');
const actionFields = panel.querySelector('#ros-action-fields');
const actionSend = panel.querySelector('#ros-action-send');
const topicSelect = panel.querySelector('#ros-topic');
const tilesBox = panel.querySelector('#ros-tiles');
const logBox = panel.querySelector('#ros-log');
const robotNames = panel.querySelector('#ros-robot-names');
const driveBox = panel.querySelector('#ros-drive');
const chat = document.querySelector('#chat');
const chatLog = chat.querySelector('#chat-log');
const chatForm = chat.querySelector('#chat-form');
const chatInput = chat.querySelector('#chat-input');
const chatSend = chat.querySelector('#chat-send');
const chatTopic = chat.querySelector('#chat-topic');

const STORAGE = 'webots-browser-watched-topics';
let graph = {topics: [], actions: [], robots: []};
let lastEvent = 0;
let lastChat = 0;
let watched = JSON.parse(localStorage.getItem(STORAGE) || '[]');
const tiles = new Map();
let polling = false;
const signatures = {};

const element = (tag, props = {}, ...children) => {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children.filter(child => child !== null && child !== undefined));
  return node;
};
async function call(path, body) {
  const response = await fetch(`/api/ros/${path}`, body === undefined ? {} : {
    method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)
  });
  const result = response.status === 204 ? null : await response.json();
  if (!response.ok) throw new Error(result?.error || response.statusText);
  return result;
}
function log(kind, text, seconds) {
  const time = (seconds ? new Date(seconds * 1000) : new Date()).toLocaleTimeString();
  logBox.prepend(element('li', {className: kind}, element('time', {textContent: time}), ' ', text));
  while (logBox.children.length > 200) logBox.lastChild.remove();
}
const short = type => type.split('/').at(-1);
const fmt = value => typeof value === 'number' ? (Math.abs(value) >= 1000 || Number.isInteger(value)
  ? String(value) : value.toFixed(3)) : String(value);

// ---- Robots: motor commands from each robot's hardware_info ------------------
function renderRobots() {
  robotNames.replaceChildren(...graph.robots.map(r => element('option', {value: r.robot_name})));
  if (!graph.robots.length) {
    robotsBox.replaceChildren(element('p', {className: 'hint', textContent:
      'No robot hardware inventory yet. The multi-robot and generic profiles publish one per robot.'}));
    return;
  }
  const open = new Set([...robotsBox.querySelectorAll('details[open]')].map(d => d.dataset.ns));
  robotsBox.replaceChildren(...graph.robots.map(robot => {
    const motor = element('select');
    robot.motors.forEach((m, i) => motor.add(new Option(m.name, i)));
    const mode = element('select');
    const value = element('input', {type: 'number', step: 'any', value: '0', required: true});
    const limits = element('small', {className: 'hint'});
    const update = () => {
      const m = robot.motors[motor.value];
      if (!m) return;
      const previous = mode.value;
      mode.replaceChildren(...Object.keys(m.command_topics).map(k => new Option(k, k)));
      if (m.command_topics[previous]) mode.value = previous;
      limits.textContent = mode.value === 'velocity'
        ? `|v| ≤ ${fmt(m.max_velocity)} ${m.unit}/s · stops after a short timeout`
        : (m.min_position !== null && m.max_position !== null && m.min_position !== m.max_position)
          ? `${fmt(m.min_position)} … ${fmt(m.max_position)} ${m.unit}` : `unbounded (${m.unit})`;
    };
    motor.onchange = update; mode.onchange = update; update();
    const form = element('form', {className: 'grid'}, motor, mode, value,
      element('button', {type: 'submit', textContent: 'Send'}));
    form.onsubmit = async event => {
      event.preventDefault();
      const m = robot.motors[motor.value];
      try { await call('command', {topic: m.command_topics[mode.value], value: Number(value.value)}); }
      catch (error) { log('error', error.message); }
    };
    const details = element('details', {}, element('summary', {},
      element('strong', {textContent: robot.robot_name}), ` ${robot.namespace} · ${robot.motors.length} motors`),
      robot.motors.length ? form : element('p', {className: 'hint', textContent: 'No commandable motors.'}),
      limits);
    details.dataset.ns = robot.namespace;
    details.open = open.has(robot.namespace) || graph.robots.length === 1;
    return details;
  }));
}

// ---- Actions: goal forms generated from the action type's Goal fields --------
// ---- Drive: hold a button or key; the service stops the robot if renewals stop ----
const DRIVE_KEYS = {ArrowUp: 'forward', w: 'forward', ArrowDown: 'back', s: 'back', ArrowLeft: 'left',
  a: 'left', ArrowRight: 'right', d: 'right', PageUp: 'up', r: 'up', PageDown: 'down', f: 'down'};
const drive = {topic: null, held: new Set(), timer: null, speeds: {linear: 0.2, turn: 0.6, vertical: 0.3}};
function driveVelocity() {
  const on = name => drive.held.has(name) ? 1 : 0;
  const {linear, turn, vertical} = drive.speeds;
  return {x: (on('forward') - on('back')) * linear, y: 0,
          z: (on('up') - on('down')) * vertical, yaw: (on('left') - on('right')) * turn};
}
async function sendDrive() {
  if (!drive.topic) return;
  try { await call('drive', {topic: drive.topic, velocity: driveVelocity()}); }
  catch (error) { log('error', `Drive: ${error.message}`); release(); }
}
function updateDrive() {
  driveBox.querySelectorAll('[data-move]').forEach(b => b.classList.toggle('held', drive.held.has(b.dataset.move)));
  clearInterval(drive.timer);
  drive.timer = drive.held.size ? setInterval(sendDrive, 200) : null;
  sendDrive();  // immediately, including the final stop
}
function hold(move) { if (!drive.held.has(move)) { drive.held.add(move); updateDrive(); } }
function letGo(move) { if (drive.held.delete(move)) updateDrive(); }
function release() { if (drive.held.size) { drive.held.clear(); updateDrive(); } }
window.addEventListener('blur', release);
document.addEventListener('visibilitychange', () => { if (document.hidden) release(); });
function renderDrive() {
  const topics = graph.velocity || [];
  if (!topics.length) {
    release();
    drive.topic = null;
    driveBox.replaceChildren(element('p', {className: 'hint', textContent:
      'No robot subscribes to a cmd_vel topic (Twist or TwistStamped) yet.'}));
    return;
  }
  if (!topics.some(t => t.name === drive.topic)) { release(); drive.topic = topics[0].name; }
  const select = element('select', {ariaLabel: 'Velocity topic'});
  topics.forEach(t => select.add(new Option(`${t.name} · ${short(t.type)}`, t.name)));
  select.value = drive.topic;
  select.onchange = () => { release(); drive.topic = select.value; };
  const pad = element('div', {className: 'drive-pad', tabIndex: 0,
    title: 'Hold a button, or focus here and hold arrow keys / WASD; R and F (or Page Up/Down) for height'});
  const layout = [['forward', '▲', 2, 1], ['left', '↶', 1, 2], ['right', '↷', 3, 2], ['back', '▼', 2, 3],
                  ['up', '⤒ up', 5, 1], ['down', '⤓ down', 5, 2]];
  for (const [move, text, column, row] of layout) {
    const button = element('button', {type: 'button', textContent: text, title: move});
    button.dataset.move = move;
    button.style.gridColumn = column; button.style.gridRow = row;
    button.addEventListener('pointerdown', event => { button.setPointerCapture(event.pointerId); hold(move); });
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) button.addEventListener(type, () => letGo(move));
    pad.append(button);
  }
  const stop = element('button', {type: 'button', className: 'stop', textContent: '■', title: 'stop'});
  stop.style.gridRow = 2;
  stop.onclick = () => { drive.held.clear(); updateDrive(); };
  pad.append(stop);
  pad.addEventListener('keydown', event => {
    const move = DRIVE_KEYS[event.key.length === 1 ? event.key.toLowerCase() : event.key];
    if (event.key === ' ') { event.preventDefault(); drive.held.clear(); updateDrive(); }
    if (!move) return;
    event.preventDefault();
    if (!event.repeat) hold(move);
  });
  pad.addEventListener('keyup', event => {
    const move = DRIVE_KEYS[event.key.length === 1 ? event.key.toLowerCase() : event.key];
    if (move) letGo(move);
  });
  pad.addEventListener('blur', release);
  const speeds = element('div', {className: 'drive-speeds'});
  for (const [key, label, max, unit] of [['linear', 'Speed', 1.0, 'm/s'], ['turn', 'Turn', 2.0, 'rad/s'],
                                         ['vertical', 'Climb', 1.0, 'm/s']]) {
    const output = element('output', {textContent: `${drive.speeds[key]} ${unit}`});
    const input = element('input', {type: 'range', min: 0.05, max, step: 0.05, value: drive.speeds[key],
      ariaLabel: label});
    input.oninput = () => { drive.speeds[key] = Number(input.value); output.textContent = `${input.value} ${unit}`;
      if (drive.held.size) sendDrive(); };
    speeds.append(element('span', {textContent: label}), input, output);
  }
  driveBox.replaceChildren(select, pad, speeds, element('small', {className: 'hint', textContent:
    'Hold a button, or click the pad and hold arrow keys / WASD (R/F: up/down, Space: stop). '
    + 'The robot stops when you let go.'}));
}

function renderActions() {
  const previous = actionSelect.value;
  actionSelect.replaceChildren(...graph.actions.map(a =>
    new Option(`${a.name} (${short(a.type)})`, a.name)));
  if (!graph.actions.length) actionSelect.add(new Option('No simulation_actions servers found', ''));
  if (graph.actions.some(a => a.name === previous)) actionSelect.value = previous;
  actionSend.disabled = !graph.actions.length;
  renderActionFields();
}
function renderActionFields() {
  const action = graph.actions.find(a => a.name === actionSelect.value);
  const current = Object.fromEntries([...actionFields.querySelectorAll('input')].map(i => [i.name, i.value]));
  actionFields.replaceChildren(...Object.entries(action?.fields || {}).map(([name, type]) => {
    const numeric = type !== 'string' && type !== 'boolean';
    const input = element('input', {name, type: type === 'boolean' ? 'checkbox' : numeric ? 'number' : 'text',
      step: 'any', value: current[name] ?? (numeric ? '0' : ''), placeholder: name});
    input.dataset.kind = type;
    if (name === 'robot') input.setAttribute('list', 'ros-robot-names');
    return element('label', {}, `${name} `, element('small', {textContent: type}), input);
  }));
  if (action && !Object.keys(action.fields).length)
    actionFields.append(element('p', {className: 'hint', textContent: 'This action takes no parameters.'}));
}
actionSelect.onchange = renderActionFields;
panel.querySelector('#ros-action-form').onsubmit = async event => {
  event.preventDefault();
  const goal = {};
  for (const input of actionFields.querySelectorAll('input')) {
    const kind = input.dataset.kind;
    goal[input.name] = kind === 'string' ? input.value : kind === 'boolean' ? input.checked
      : kind.includes('int') ? parseInt(input.value, 10) : Number(input.value);
  }
  try { await call('action', {name: actionSelect.value, goal}); }
  catch (error) { log('error', error.message); }
};

// ---- Sensors: one tile per watched topic -----------------------------------
function renderTopics() {
  const previous = topicSelect.value;
  topicSelect.replaceChildren(new Option('Add a topic…', ''), ...graph.topics
    .filter(t => !watched.includes(t.name))
    .map(t => new Option(`${t.name}  ·  ${short(t.type)}`, t.name)));
  topicSelect.value = [...topicSelect.options].some(o => o.value === previous) ? previous : '';
}
topicSelect.onchange = () => {
  if (!topicSelect.value) return;
  watched.push(topicSelect.value);
  localStorage.setItem(STORAGE, JSON.stringify(watched));
  topicSelect.value = '';
  renderTopics(); syncTiles(); poll();
};
function syncTiles() {
  for (const [topic, tile] of tiles) if (!watched.includes(topic)) { tile.root.remove(); tiles.delete(topic); }
  for (const topic of watched) if (!tiles.has(topic)) {
    const body = element('div', {className: 'tile-body', textContent: 'Waiting for messages…'});
    const meta = element('small', {className: 'hint'});
    const close = element('button', {type: 'button', className: 'icon', title: 'Remove', textContent: '×'});
    close.onclick = () => {
      watched = watched.filter(t => t !== topic);
      localStorage.setItem(STORAGE, JSON.stringify(watched));
      syncTiles(); renderTopics();
    };
    const root = element('section', {className: 'tile'},
      element('header', {}, element('code', {textContent: topic}), close), body, meta);
    tilesBox.append(root);
    tiles.set(topic, {root, body, meta, kind: null, count: -1});
  }
}
function drawScan(canvas, scan) {
  const ctx = canvas.getContext('2d');
  const size = canvas.width = canvas.height = 220;
  const scale = size / 2 / Math.max(0.1, scan.range_max || Math.max(...scan.ranges.filter(Boolean), 1));
  ctx.fillStyle = '#0d151c'; ctx.fillRect(0, 0, size, size);
  ctx.strokeStyle = '#2d404e'; ctx.beginPath(); ctx.arc(size / 2, size / 2, size / 4, 0, 7);
  ctx.moveTo(size, size / 2); ctx.arc(size / 2, size / 2, size / 2 - 1, 0, 7); ctx.stroke();
  ctx.fillStyle = '#6fdfc5';
  scan.ranges.forEach((r, i) => {
    if (r === null || r < scan.range_min || r > scan.range_max) return;
    const a = scan.angle_min + i * scan.angle_increment;
    // Robot frame: x forward (up on screen), y left.
    ctx.fillRect(size / 2 - Math.sin(a) * r * scale - 1, size / 2 - Math.cos(a) * r * scale - 1, 2, 2);
  });
  ctx.fillStyle = '#ffb6a8'; ctx.fillRect(size / 2 - 2, size / 2 - 2, 4, 4);
}
function yaw(q) { return Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)); }
function renderTile(topic, snapshot) {
  const tile = tiles.get(topic);
  if (!tile) return;
  if (snapshot.error) { tile.body.textContent = snapshot.error; tile.body.dataset.error = 'true'; return; }
  const type = snapshot.type;
  const age = snapshot.received ? `${Math.max(0, (Date.now() / 1000 - snapshot.received)).toFixed(1)} s ago` : 'no messages yet';
  tile.meta.textContent = `${short(type)} · ${snapshot.count} received · ${age}`;
  if (type.endsWith('Image')) {
    if (tile.kind !== 'image') {
      tile.kind = 'image';
      tile.img = element('img', {alt: topic});
      tile.body.replaceChildren(tile.img, element('span', {className: 'hint', textContent: 'Waiting for frames…'}));
    }
    if (snapshot.count > 0 && snapshot.count !== tile.count && !tile.loading) {
      tile.loading = true; tile.count = snapshot.count;
      tile.img.onload = () => { tile.loading = false; tile.img.nextSibling?.remove(); };
      tile.img.onerror = () => { tile.loading = false; };
      tile.img.src = `/api/ros/image?topic=${encodeURIComponent(topic)}&n=${snapshot.count}`;
    }
    return;
  }
  if (snapshot.count === tile.count || !snapshot.data) return;
  tile.count = snapshot.count;
  const data = snapshot.data;
  if (type === 'sensor_msgs/msg/LaserScan') {
    if (tile.kind !== 'scan') { tile.kind = 'scan'; tile.canvas = element('canvas'); tile.body.replaceChildren(tile.canvas); }
    drawScan(tile.canvas, data);
  } else if (type === 'sensor_msgs/msg/JointState') {
    tile.kind = 'table';
    tile.body.replaceChildren(element('table', {}, ...data.name.filter(n => typeof n === 'string').map((n, i) =>
      element('tr', {}, element('td', {textContent: n}), element('td', {textContent: fmt(data.position[i])})))));
  } else if (type === 'nav_msgs/msg/Odometry') {
    const p = data.pose.pose.position, v = data.twist.twist;
    tile.kind = 'table';
    tile.body.replaceChildren(element('table', {},
      element('tr', {}, element('td', {textContent: 'x, y'}), element('td', {textContent: `${fmt(p.x)}, ${fmt(p.y)}`})),
      element('tr', {}, element('td', {textContent: 'yaw'}), element('td', {textContent: fmt(yaw(data.pose.pose.orientation))})),
      element('tr', {}, element('td', {textContent: 'v, ω'}), element('td', {textContent: `${fmt(v.linear.x)}, ${fmt(v.angular.z)}`}))));
  } else if (type === 'std_msgs/msg/String') {
    let text = data.data;
    try { text = JSON.stringify(JSON.parse(text), null, 1); } catch { /* plain text */ }
    tile.kind = 'text';
    tile.body.replaceChildren(element('pre', {textContent: text.slice(0, 4000)}));
  } else {
    tile.kind = 'text';
    tile.body.replaceChildren(element('pre', {textContent: JSON.stringify(data, null, 1).slice(0, 4000)}));
  }
}

// ---- Polling -------------------------------------------------------------
async function refreshGraph() {
  try {
    graph = await call('graph');
    // Rebuild forms only when interfaces change, so in-progress input survives.
    const robots = JSON.stringify(graph.robots), actions = JSON.stringify(graph.actions);
    if (robots !== signatures.robots) { signatures.robots = robots; renderRobots(); }
    if (actions !== signatures.actions) { signatures.actions = actions; renderActions(); }
    const velocity = JSON.stringify(graph.velocity || []);
    if (velocity !== signatures.velocity) { signatures.velocity = velocity; renderDrive(); }
    renderTopics();
  } catch (error) { log('error', `ROS graph: ${error.message}`); }
}
// ---- Chat: prompts (any publisher) and replies on the response topic ---------
const CHAT_HEIGHT = 'webots-browser-chat-height';
const chatResize = document.querySelector('#chat-resize');
const stage = document.querySelector('.stage');
function chatLine(role, time, text, state = '') {
  const stamp = new Date(time * 1000).toLocaleTimeString([], {hour: '2-digit', minute: '2-digit', second: '2-digit'});
  const who = role === 'robot' ? 'Robot' : 'You';
  return element('li', {className: `${role} ${state}`.trim()},
    element('span', {className: 'meta', textContent: `${who} · ${stamp}`}),
    element('span', {className: 'text', textContent: text}));
}
function addChat(line, follow = false) {
  const atBottom = chatLog.scrollHeight - chatLog.scrollTop - chatLog.clientHeight < 40;
  chatLog.querySelector('li.empty')?.remove();
  chatLog.append(line);
  while (chatLog.children.length > 200) chatLog.firstChild.remove();
  // Follow new messages unless the reader has scrolled up to read older ones.
  if (atBottom || follow) chatLog.scrollTop = chatLog.scrollHeight;
}
function showEmptyChat() {
  chatLog.replaceChildren(element('li', {className: 'empty', textContent:
    'No messages yet. Type below; replies published on the response topic appear here.'}));
}
function renderChat(state) {
  chatTopic.textContent = `sent on ${state.prompt_topic} · replies from ${state.response_topic} · shared with everyone on this page`;
  if (state.last_chat < lastChat) { lastChat = 0; showEmptyChat(); }  // service restarted
  for (const message of state.chat) {
    // Our own message comes back through the topic; it replaces the pending line.
    const pending = message.role === 'user' &&
      [...chatLog.querySelectorAll('li.pending')].find(li => li.dataset.text === message.text);
    const line = chatLine(message.role, message.time, message.text);
    if (pending) pending.replaceWith(line); else addChat(line);
  }
  lastChat = Math.max(lastChat, state.last_chat);
}
async function sendChat() {
  const text = chatInput.value.trim();
  if (!text || chatSend.disabled) return;
  const line = chatLine('user', Date.now() / 1000, text, 'pending');
  line.dataset.text = text;
  addChat(line, true);
  chatInput.value = '';
  chatSend.disabled = true;
  try {
    await call('prompt', {text});
    poll();
  } catch (error) {
    line.className = 'user error';
    line.lastChild.textContent = `${text}\n— not sent: ${error.message}`;
    if (!chatInput.value) chatInput.value = text;
  } finally {
    chatSend.disabled = false;
    chatInput.focus();
  }
}
chatForm.addEventListener('submit', event => { event.preventDefault(); sendChat(); });
chatInput.addEventListener('keydown', event => {
  if (event.key === 'Enter' && !event.shiftKey && !event.isComposing) { event.preventDefault(); sendChat(); }
});
// Drag the bar between the 3D view and the chat (or use arrow keys on it) to resize.
function setChatHeight(pixels, save = true) {
  const max = stage.clientHeight - 180;  // keep room for the 3D view
  const height = Math.round(Math.max(150, Math.min(max, pixels)));
  chat.style.setProperty('--chat-height', `${height}px`);
  if (save) localStorage.setItem(CHAT_HEIGHT, String(height));
  window.dispatchEvent(new Event('resize'));  // the 3D view sizes itself on window resize
}
chatResize.addEventListener('pointerdown', event => {
  chatResize.setPointerCapture(event.pointerId);
  chatResize.classList.add('dragging');
  const startY = event.clientY, startHeight = chat.getBoundingClientRect().height;
  const move = e => setChatHeight(startHeight + startY - e.clientY, false);
  const done = () => {
    chatResize.classList.remove('dragging');
    chatResize.removeEventListener('pointermove', move);
    setChatHeight(chat.getBoundingClientRect().height);
  };
  chatResize.addEventListener('pointermove', move);
  chatResize.addEventListener('pointerup', done, {once: true});
  chatResize.addEventListener('pointercancel', done, {once: true});
});
chatResize.addEventListener('keydown', event => {
  const step = {ArrowUp: 40, ArrowDown: -40}[event.key];
  if (step) { event.preventDefault(); setChatHeight(chat.getBoundingClientRect().height + step); }
});

async function poll() {
  if (polling) return;
  polling = true;
  try {
    const query = new URLSearchParams({since: lastEvent, chat_since: lastChat});
    watched.forEach(topic => query.append('topic', topic));
    const state = await call(`state?${query}`);
    if (state.last_event < lastEvent) lastEvent = 0;  // service restarted
    for (const event of state.events) log(event.kind, event.text, event.time);
    lastEvent = Math.max(lastEvent, state.last_event);
    for (const [topic, snapshot] of Object.entries(state.topics)) renderTile(topic, snapshot);
    renderChat(state);
  } catch (error) { log('error', `ROS state: ${error.message}`); }
  finally { polling = false; }
}

panel.hidden = false;
chat.hidden = false;
chatResize.hidden = false;
showEmptyChat();
if (localStorage.getItem(CHAT_HEIGHT)) setChatHeight(Number(localStorage.getItem(CHAT_HEIGHT)), false);
// The 3D view sizes itself on window resize only; the panel and chat just took space from it.
window.dispatchEvent(new Event('resize'));
document.body.classList.add('with-ros');
syncTiles();
await refreshGraph();
await poll();
setInterval(poll, 500);
setInterval(refreshGraph, 4000);
