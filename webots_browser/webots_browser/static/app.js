const world = document.querySelector('#world');
const status = document.querySelector('#status');
const view = document.querySelector('webots-view');
const buttons = [...document.querySelectorAll('button')];
let connectedGeneration = null;
let busy = false;
let viewerAvailable = false;
let retryAfter = 0;
let connecting = false;
let polling = false;
let connectingSince = 0;
let sceneReady = false;
let meshLoader;
let viewerError = '';

// R2025a broadcast-mode gaps, handled on the page's only WebSocket, the W3D stream:
// - W3dScene sends 'pause' whenever it receives the scene, even in broadcast mode,
//   where nothing resumes it: each page load froze the shared simulation for everyone.
//   This page only watches, so it never sends 'pause'.
// - The 'world:' message (the world's path below the served directory) is ignored in
//   broadcast mode, but MeshLoader needs it to fetch local meshes, e.g. URDF robots.
// - When Webots stops (Load / restart or Stop, by anyone), the stream drops with
//   code 1006 and Stream.js shows a "Streaming server error … will be reset" dialog
//   offering to reload the page. This page reconnects by itself, so the close is
//   passed on as a normal one (1000): no dialog, same cleanup.
const socketSend = WebSocket.prototype.send;
WebSocket.prototype.send = function (data) {
  if (data === 'pause') return;
  if (!this.worldPathListener) {
    this.worldPathListener = true;
    const onclose = this.onclose;
    if (onclose) {
      this.onclose = event => onclose.call(this, {code: 1000, reason: event.reason, wasClean: true});
    }
    this.addEventListener('message', event => {
      if (meshLoader && typeof event.data === 'string' && event.data.startsWith('world:')) {
        const path = event.data.slice('world:'.length).trim().split(':')[0].trim();
        if (path) meshLoader.currentWorld = path;
      }
    });
  }
  return socketSend.call(this, data);
};

window.addEventListener('unhandledrejection', event => {
  viewerError = event.reason?.message || String(event.reason);
  message(`The browser could not render the scene: ${viewerError}`, true);
});

function message(text, error = false) {
  status.textContent = text;
  status.dataset.error = String(error);
}
async function api(path, body) {
  const response = await fetch(`/api/${path}`, body === undefined ? {} : {
    method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error);
  return result;
}
const catalog = new Map();  // world id -> {label, group, note}
const nameOf = id => catalog.get(id)?.label || id;
function describe(state) {
  const entry = catalog.get(state.world);
  const launch = state.launch ? ` · ${state.launch}` : '';
  document.querySelector('#mode').textContent = state.ros
    ? `Shared session · ROS${launch}` : 'Shared session · preview (no ROS controllers)';
  document.querySelector('#world-note').textContent = entry?.note
    ? `${entry.label}: ${entry.note}.` : '';
}
async function update() {
  if (busy || polling) return;
  polling = true;
  try {
    const state = await api('status');
    describe(state);
    if (!state.running) {
      if (connectedGeneration !== null) view.close();
      connectedGeneration = null;
      message(state.exit_code === null ? 'Stopped — select an environment to load.' :
        `Webots exited (${state.exit_code}). Check the service terminal.`, state.exit_code !== null);
      return;
    }
    if (!state.ready) {
      const lastWarning = state.messages?.at(-1);
      message(lastWarning ? `Loading ${nameOf(state.world)}: ${lastWarning}` :
        `Loading ${nameOf(state.world)} in Webots… waiting for the simulation to start.`, Boolean(lastWarning));
      return;
    }
    if (!viewerAvailable) return;
    if (connectedGeneration === state.generation && !sceneReady &&
        Date.now() - connectingSince > 45000) {
      const progress = document.querySelector('#progress-bar-info')?.textContent;
      message(viewerError ? `The browser could not render the scene: ${viewerError}` :
        `The browser is still loading the scene. ${progress || 'Waiting for scene data.'}`, Boolean(viewerError));
    }
    if (!view.initializationComplete) {
      message('Initializing Webots renderer…');
      return;
    }
    if (connectedGeneration !== state.generation && Date.now() >= retryAfter) {
      message(`Loading live scene: ${nameOf(state.world)}…`);
      const url = new URL(window.location.href);
      url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:';
      url.port = String(state.stream_port);
      url.pathname = '/'; url.search = ''; url.hash = '';
      // R2025a Stream appends '/'. Passing href produces '//', which Webots
      // treats as a file request (404) instead of a WebSocket upgrade.
      // connect() also closes its previous view, invoking ondisconnect.
      connecting = true;
      try {
        // R2025a's standalone stream sets ImageLoader.currentWorld but omits
        // MeshLoader.currentWorld. MeshLoader dereferences it even for absolute
        // mesh URLs, aborting parsing of worlds containing Mesh nodes.
        // Until the stream's 'world:' message gives the real path (see above).
        meshLoader.currentWorld = `worlds/${state.world.replace(/^example:.*\//, '')}`;
        viewerError = '';
        view.connect(url.origin, 'w3d', true, false);
        connectedGeneration = state.generation;
        connectingSince = Date.now();
        sceneReady = false;
      } finally { connecting = false; }
    }
  } catch (error) { message(error.message, true); }
  finally { polling = false; }
}
async function mutate(path, body) {
  busy = true;
  buttons.forEach(button => button.disabled = true);
  try {
    // Disconnect first: Webots is about to stop, and the page reconnects afterwards.
    if (viewerAvailable) view.close();
    connectedGeneration = null;
    await api(path, body);
    message(path === 'stop' ? 'Stopped.' : 'Starting simulation…');
  } catch (error) { message(error.message, true); }
  finally { busy = false; buttons.forEach(button => button.disabled = false); }
}
document.querySelector('#load').onclick = () => mutate('start', {world: world.value, restart: true});
document.querySelector('#stop').onclick = () => mutate('stop', {});

try {
  await import('https://cyberbotics.com/wwi/R2025a/WebotsView.js');
  meshLoader = (await import('https://cyberbotics.com/wwi/R2025a/MeshLoader.js')).default;
  await customElements.whenDefined('webots-view');
  viewerAvailable = true;
  // In broadcast mode R2025a never sends the 'world:' message that populates
  // the view's world list, so its toolbar crashes on `worlds.length` inside the
  // onready handler (and our onready never runs). This page has its own world
  // picker and Stop button, so hide the built-in world selection and quit.
  view.showWorldSelection = false;
  view.showQuit = false;
  view.onready = () => {
    sceneReady = true;
    message('Live — connected to the shared simulation.');
  };
  view.ondisconnect = () => {
    if (connecting) return;
    connectedGeneration = null;
    retryAfter = Date.now() + 3000;
    message('Stream disconnected. Reconnecting…');
  };
  const groups = new Map();
  for (const entry of await api('worlds')) {
    catalog.set(entry.id, entry);
    if (!groups.has(entry.group)) groups.set(entry.group, world.appendChild(
      Object.assign(document.createElement('optgroup'), {label: entry.group})));
    const option = new Option(entry.label, entry.id);
    if (entry.available === false) {
      option.disabled = true;
      option.textContent += ' — not installed';
    }
    groups.get(entry.group).append(option);
  }
  const missing = [...catalog.values()].filter(e => e.available === false);
  if (missing.length) {
    groups.get(missing[0].group).append(Object.assign(new Option(
      'Install all: sudo apt install ros-jazzy-webots-ros2', ''), {disabled: true}));
  }
  const usable = [...catalog.values()].filter(e => e.available !== false).map(e => e.id);
  const state = await api('status');
  const preferred = state.world || state.default_world;
  world.value = usable.includes(preferred) ? preferred : usable[0];
  describe(state);
  if (state.ros) {
    import('/ros.js').catch(error => message(`ROS panel failed to load: ${error.message}`, true));
  }
  if (!state.running) await mutate('start', {world: world.value});
  await update();
  setInterval(update, 2000);
} catch (error) {
  message(`Cannot initialize viewer: ${error.message}. Check connectivity to cyberbotics.com.`, true);
}
