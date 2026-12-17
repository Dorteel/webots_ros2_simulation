# Changelog

Notable changes to this repository, newest first. Format loosely follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Dates are YYYY-MM-DD.

## Unreleased

Browser simulator and its ROS 2 integration (2026-12-15 to 2026-12-17).

### Added

- **Browser simulator** (`webots_browser/`): a small web service that runs one shared
  Webots simulation and streams it live (W3D) to every browser. It has a world
  picker, Load/restart and Stop, LAN access, headless mode and an asset prefetch tool.
- **`./run_browser.sh`**: one command that sources ROS, checks dependencies, builds,
  and starts the service with ROS. Options include `--profile`, `--world`,
  `--no-autostart`, `--preview`, `--prompt-topic`, `--response-topic`, ports and `name:=value` launch
  arguments.
- **ROS panel** in the page:
  - **Robots:** motor commands from each robot's `hardware_info`.
  - **Drive:** hold-to-move velocity teleop for any robot subscribing to `cmd_vel`
    with `Twist` or `TwistStamped`. Speeds are capped and the robot stops on release.
  - **Actions:** goal forms for `simulation_actions` servers, with feedback and results.
  - **Sensors:** live camera, depth, lidar, joint-state and odometry tiles.
  - **Log.**
- **Chat box** under the 3D view. Each message is published as `std_msgs/String`
  on `/user_prompt`. Replies published on `/robot_response` (`std_msgs/String`,
  `--response-topic`) appear as robot messages. Nothing publishes replies yet; the
  topic is the hook for a future response module. The message board scrolls, and
  its height can be dragged (it is remembered by the browser).
- **ROS bridge** (`webots_browser/ros_bridge.py`): the only way the page reaches
  ROS, with an allow-list for everything it publishes.
- **Webots ROS 2 examples** in the world list: Tesla, UR5e/ABB, Crazyflie, Mavic,
  TurtleBot3, TIAGo, e-puck and the ROSbots. They appear once
  `ros-jazzy-webots-ros2` is installed. New files:
  - `launch/webots_example.launch.py` runs an example unchanged, streamed on the
    service's port, with its assets pinned to Webots R2025a.
  - `launch/browser_clock_ready.py` reports readiness once `/clock` advances.
- `port:=` and `stream:=` arguments for `launch/generic.launch.py` and
  `launch/tiago_apartment_ros2.launch.py`.
- `webots_browser.cache_assets --world` accepts an absolute path to any world file.
- `README2.md` (detailed guide) and this changelog.

### Changed

- The browser service uses ROS by default, and the default world starts
  immediately. `--preview` runs Webots alone.
- The world list offers every world the service can launch, grouped by
  launch (multi-robot apartment, TIAGo apartment with actions, generic robots,
  examples). Each world starts with its own launch file.
- `README.md` is now a short overview; the detailed content moved to `README2.md`.
- The viewpoint of `worlds/generic_empty.wbt` and `worlds/generic_tiago.wbt` now
  looks at the robots.

### Fixed

- The 3D view crashed on connect: the R2025a toolbar expects a world list that
  broadcast streams never send.
- Opening or refreshing the page paused the shared simulation for everyone. The
  R2025a viewer sends `pause` when it loads a scene, even in watch-only mode.
- Robots built from URDF and example worlds rendered without meshes, because the
  page used the wrong path for local mesh files.
- Example worlds loaded objects from Cyberbotics' development branch that are too
  new for R2025a, so some were skipped.
- The service crashed when its HTTP port was in use.
- Webots could outlive the service briefly after Ctrl-C.
- The 3D view did not resize when the ROS panel or chat appeared.
- Load / restart showed a "Streaming server error … Connection closed abnormally
  (1006)" dialog. The page now closes the stream itself before Webots restarts,
  and treats an unexpected close as a normal one (it reconnects anyway).
- After a few chat messages the chat grew and pushed the page layout apart.
- The ROS log stamped events from before the page was opened with the current time.

### Known issues

- In the upstream UR5e/ABB example, the ABB arm's controller fails to load on
  Jazzy, so only the UR5e moves.
- Downloads of uncached Webots assets from GitHub can fail mid-stream. Prefetch with
  `python3 -m webots_browser.cache_assets` (see `webots_browser/README.md`).

## Earlier history

Summarised from the Git log.

- **2026-10-27**: generic per-robot simulation and multi-robot apartment
  (`run_simulation.sh`); the TIAGo workflow moved to `run_tiago_simulation.sh`
  (legacy support).
- **2026-10-23**: Look/LookAhead/Turn actions; dependency profiles.
- **2026-09-29**: head gaze, camera grounding, search, and object non-permanence.
- **2026-09-26 to 09-28**: apartment scanning, local VLM-based observation, graphs,
  teleporting option, navigation fixes.
- **2026-09-21**: first working demo with pick, open and close actions.
- **2026-09-19**: initial README.
