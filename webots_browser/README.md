# Webots browser simulator

A small Python package serves a world picker and manages one shared simulation:
the repository's ROS launch, with Webots R2025a inside it. Physics runs on the
host; browsers render the live W3D scene, and a ROS panel sends actions and motor
commands and shows sensor topics. Refresh reconnects without resetting physics.
**Load / restart** restarts the world for all visitors and reads the latest world
file. **Stop** ends the launch, its drivers and Webots.

## Run from this repository

One command, from a plain terminal (no need to source ROS first):

```bash
./run_browser.sh                    # multi-robot apartment, ROS drivers, browser page
./run_browser.sh --profile tiago    # TIAGo apartment with pick/place/open/close actions
# Open http://localhost:8080; Ctrl-C stops the service, the launch and Webots.
```

Like `./run_simulation.sh`, it sources ROS 2 Jazzy, checks the profile's
dependencies, builds the profile's packages, then starts the service. The
profile's default world starts immediately, so its ROS topics are available even
before a page is opened; `--world NAME.wbt` picks another, `--no-autostart`
waits for a page. Other options: `--port`, `--stream-port`, `--host`, `--headless`,
`--check-only`, `--build-only` and `name:=value` launch arguments
(`./run_browser.sh --help`). Requirements are those of the run scripts, including
`ros-jazzy-webots-ros2`; camera tiles also need `python3-opencv`.

`--preview` runs plain Webots without ROS, build or panel (see below).

If `install-webots.sh` reports that R2025a is unavailable from APT, Webots has
not been installed. Install the archived official Ubuntu amd64 package, then
rerun the browser command above:

```bash
curl --fail --location --proto '=https' --proto-redir '=https' \
  https://github.com/cyberbotics/webots/releases/download/R2025a/webots_2025a_amd64.deb \
  -o /tmp/webots_2025a_amd64.deb
sudo apt install /tmp/webots_2025a_amd64.deb
```

The Webots ROS driver (`ros-jazzy-webots-ros2`) is needed for everything except `--preview`.

Webots is resolved from `--webots`, `ROS2_WEBOTS_HOME`, `WEBOTS_HOME`, PATH, then
standard installations under `/usr/local/webots`, `/usr/share/webots`,
`/opt/webots`, `~/webots`, and `~/.ros/webotsR2025a`. An invalid explicit override
is reported rather than silently selecting a different installation.
For example, append `--webots /usr/local/webots/webots` for an extracted install.
Use a WebGL-capable browser. The viewer downloads the version-pinned official
Cyberbotics JavaScript and its dependencies; worlds may also download PROTOs.
Internet access is therefore required for uncached assets.

For other computers on a trusted LAN:

```bash
./run_browser.sh --host 0.0.0.0 --port 8080 --stream-port 1234
# Visitors open http://HOST_LAN_IP:8080
```

Allow inbound TCP 8080 and 1234 on the host firewall. The browser uses the page's
hostname for streaming, so it does not accidentally connect to its own localhost.
Webots may listen on all network interfaces even when the HTTP service is bound
to localhost. These are trusted-LAN endpoints without authentication: everyone
with access can view the simulation, and service visitors can replace or stop it.
Do not expose them directly to the public Internet.

## Choosing an environment

The **Environment** list offers everything the service can start, grouped by how it
runs. Each world uses its own launch, whatever `--profile` chose as the default:

| Group | Started with | What you can do |
|---|---|---|
| Multi-robot apartment | `generic.launch.py scenario:=multi-robot` | motor commands, sensors |
| TIAGo apartment · actions | `tiago_apartment_ros2.launch.py` | pick/place/open/close/look/turn actions, Drive, sensors |
| Generic robots | `generic.launch.py scenario:=generic` | motor commands, sensors |
| Webots ROS 2 examples | the example's own launch file, via `launch/webots_example.launch.py` | see below |

### Webots ROS 2 examples

The demos that ship with `webots_ros2` appear once installed:

```bash
sudo apt install ros-jazzy-webots-ros2
```

Until then they are listed as "not installed". The line under the toolbar says what
to expect from the selected world:

| Example | Behaviour |
|---|---|
| Tesla | drives itself, following the road lanes (`lane_follower`) |
| UR5e and ABB arms | the UR5e arm repeats a programmed motion (the upstream example's ABB controller fails to load on Jazzy, so that arm stays still) |
| Crazyflie drone | takes off and hovers; steer with **Drive** |
| Mavic 2 Pro, TurtleBot3, TIAGo, e-puck, ROSbot 2R, ROSbot XL | drive with **Drive** |

`launch/webots_example.launch.py package:=… launch_file:=… port:=…` includes the
example's launch file unchanged. It only makes the `webots_ros2_driver` launch helpers
stream W3D on the service's port, keep Webots minimized with its console in the
service log, and connect every driver to that port. Example arguments such as
`world:=` pass through (`./run_browser.sh world:=…`). Example launches that open RViz or
MoveIt windows are not listed. Some example worlds download newer Webots assets than
R2025a reads; Webots then reports them and skips those objects (for example, road
barriers in the Tesla world).

## Existing and custom environments

The picker discovers `.wbt` files in this repository's `worlds/` directory,
including the apartment, TIAGo, TurtleBot, task and generic worlds. The default
is `generic_multi_robot_apartment.wbt`. To define an environment, create or edit
a world using desktop Webots or a text editor, save it in `worlds/`, refresh the
browser to update the picker, then choose **Load / restart**. There is no browser
world editor or arbitrary upload endpoint in this version.

`--preview` replaces explicitly declared `controller` fields with `<none>` in
a temporary copy. This avoids blocking on `<extern>` ROS drivers and does not
run the repository's ROS/action controllers. Geometry, robots and physics remain;
robot commands and ROS sensors are not provided. Controllers implicit in a PROTO
can still run, so load only trusted project assets. Original worlds are untouched.
Relative project resources are preserved through the temporary project layout.

`--keep-controllers` (server option, implies preview) preserves controller
declarations without starting any ROS launch: native controllers (such as the TIAGo
worlds' `fallback_action_supervisor`) run, but `<extern>` robots wait for drivers
you start yourself on `--stream-port`. Until they connect, Webots does not step the
simulation. Prefer the default ROS mode.

## ROS actions and sensor data

By default (`--profile` in `run_browser.sh`, `--ros-profile` on the server, default
`multi-robot`) each world starts through the repository's own ROS launch file
instead of bare Webots, so drivers, supervisors and action servers are exactly
those of `./run_simulation.sh` and `./run_tiago_simulation.sh`. The launch files
take `port:=` and `stream:=true`; Webots then serves the extern ROS drivers and
the browser stream on the same port.

| Profile | Launch file | Worlds offered | ROS interfaces |
|---|---|---|---|
| `multi-robot` | `generic.launch.py scenario:=multi-robot` | worlds with `# GENERIC_SPAWN_REGION` | per-robot `hardware_info`, `joint_states`, `motors/*`, native sensors |
| `generic` | `generic.launch.py scenario:=generic` | other `generic_*.wbt`; `robots:=` taken from the world's `<extern>` robots | same as above |
| `tiago` | `tiago_apartment_ros2.launch.py` | `*_ros2.wbt` with the action supervisor | `/pick`, `/place*`, `/open`, `/close`, `/look_*`, `/turn_*`, `/odom`, camera, scan, `/cmd_vel` |

The multi-robot profile intentionally has no pick/place actions (see the main README);
use `tiago` for those.

`./run_browser.sh` is the usual entry point. Running the server directly needs ROS
and the workspace sourced (it reports otherwise):

```bash
PYTHONPATH="$PWD/webots_browser:$PYTHONPATH" python3 -m webots_browser.server \
  --project "$PWD" --ros-profile tiago --launch-arg seed:=4
```

A ROS panel then appears beside the 3D view:

- **Robots** lists each robot's commandable motors from its latched `hardware_info`
  and publishes `std_msgs/Float64` position/velocity commands. Results from
  `command_status` appear in the log.
- **Drive** sends velocity commands to any `…cmd_vel` topic a robot subscribes to with
  `geometry_msgs/Twist` or `TwistStamped` (detected automatically). Hold ▲ ▼ ↶ ↷ (and
  up/down for drones), or click the pad and hold arrow keys/WASD, R/F. Commands repeat
  at 10 Hz while held and the robot stops when you let go, or within half a second if
  the page goes away. Speeds are capped at 2 m/s or rad/s.
- **Actions** lists running action servers whose type is from `simulation_actions`.
  The form is generated from the goal fields; feedback and results appear in the log.
- **Sensors** adds a live tile per topic. Cameras (`Image`/`CompressedImage`) are
  sent as JPEG, `LaserScan` is drawn as a polar plot, `JointState` and `Odometry`
  as tables, and anything else as truncated JSON. Watched topics are remembered by
  the browser.

A **chat box** sits under the 3D view. Each message is published once as
`std_msgs/String` on `/user_prompt` (change with `--prompt-topic`; Enter sends,
Shift+Enter adds a line, up to 2000 characters). The chat shows everything on that
topic, including messages from other visitors or `ros2 topic pub`, so a node that
consumes prompts only needs to subscribe there.

Replies go the other way: every `std_msgs/String` published on `/robot_response`
(change with `--response-topic`) appears in the chat as a robot message. Nothing
publishes there yet; a response module only has to subscribe to the prompt topic
and publish its answer on the response topic. To try the wiring by hand:

```bash
ros2 topic echo /user_prompt
ros2 topic pub --once /robot_response std_msgs/msg/String "{data: 'On my way.'}"
```

The message board scrolls on its own (it follows new messages unless you have
scrolled up to read). Drag the bar above it, or focus the bar and use the arrow
keys, to make it taller; the height is remembered by the browser.

The bridge is a node inside the service (`webots_browser_bridge`); the browser never
connects to ROS directly. It can read any topic, but it only sends goals to
`simulation_actions` servers and only publishes on motor command topics a robot
advertises in `hardware_info`, velocity commands on `cmd_vel` topics robots subscribe
to, plus chat text on the prompt topic (it only reads the response topic). Other ROS tools and the ROS CLI keep working
alongside the browser on the same `ROS_DOMAIN_ID`. Load / restart and Stop act on
the whole launch, which is stopped with SIGINT like Ctrl-C.

## Headless host and later hosting

On Ubuntu, provision `xvfb`, `xauth`, and working Mesa/OpenGL libraries, then append
`--headless`. The service uses `xvfb-run`; it does not disable rendering. GPU
acceleration is preferable for large apartments; software rendering may be slow.
Run the command under your process manager and send SIGTERM for clean shutdown.
Logs, including Webots startup/controller failures, appear in the service terminal.
A stopped/failed process can be retried with **Load / restart**.

The page never pauses the shared simulation. (R2025a's viewer sends `pause` each time
it loads a scene, even in broadcast mode, where nothing resumes it; the page drops that
message.)

The service waits for a small native controller to complete its first simulation
step before connecting browsers (for examples: until `/clock` advances). An open TCP port alone does not mean Webots has
loaded the world. The controller is added only to the temporary copy and does not
inspect or command the scene. Recent startup warnings are also shown in the page.
Missing built-in `webots://` references in copied custom PROTOs are redirected to
the corresponding official R2025a assets; installed assets remain in use.

If the terminal reports asset downloads failing with HTTP/2 `GOAWAY` errors,
stop the simulation and prefetch its static dependencies over HTTP/1.1:

```bash
PYTHONPATH="$PWD/webots_browser" python3 -m webots_browser.cache_assets --project "$PWD"
```

This adds official, version-pinned assets to `~/.cache/Cyberbotics/Webots/assets`
and retries failed downloads up to three times. Existing cached files are reused.
Use `--world filename.wbt` for another environment. URLs constructed dynamically
inside PROTO JavaScript are not discovered by this tool and may still require
Webots to download them. Restart the service after updating its Python code,
then reload the browser and the world.

Public hosting needs authentication on **both** endpoints, TLS and WebSocket
proxying. The current client expects the stream on a separate port of the same
hostname (WSS when the page uses HTTPS); configure TLS on both ports or adapt the
client URL when introducing a single-port reverse proxy. Isolated per-user
sessions and browser scene editing are future work.

Optional ROS package installation (the repository root has `COLCON_IGNORE`, so
use an explicit base path):

```bash
colcon build --base-paths webots_browser --packages-select webots_browser
source install/setup.bash
ros2 run webots_browser webots-browser --project "$PWD"
```

## Validation

```bash
PYTHONPATH=webots_browser python3 -m unittest discover -s webots_browser/tests -v
```

Tests exercise process lifecycle, refresh idempotence, world confinement, failure
cleanup, ROS-profile launch commands and HTTP behavior using a fake simulator. With
ROS 2 and the workspace sourced, the bridge tests also run against a fake robot node
and a real `simulation_actions/Pick` server on an isolated `ROS_DOMAIN_ID`; without
ROS they are skipped. For a live smoke test, open
`generic_empty.wbt`, verify scene/time updates, refresh and check that time does
not reset, join from a second browser, switch to an apartment, then stop. Confirm
that the Webots process exits and no temporary project remains. Live rendering
requires a real Webots installation and display/OpenGL support.

Implementation references: [R2025a streaming API](https://github.com/cyberbotics/webots/blob/R2025a/docs/guide/web-streaming.md)
and [R2025a command-line options](https://github.com/cyberbotics/webots/blob/R2025a/docs/guide/starting-webots.md).
