# Webots + ROS 2 robot simulations

Simulated robots (TIAGo, TurtleBot and more) in household apartments, driven
through ROS 2. Watch and control them from your web browser.

```bash
./run_browser.sh          # then open http://127.0.0.1:8080
```

In the page you pick a world, see it live in 3D, send robot actions (pick, place,
open, look, turn), drive robots, view their cameras and sensors, and chat
(messages go out on `/user_prompt`, replies come back on `/robot_response`).

Without a browser: `./run_simulation.sh` (multi-robot apartment) or
`./run_tiago_simulation.sh` (TIAGo with actions, optional navigation).

**Needs:** Ubuntu 24.04, ROS 2 Jazzy, Webots R2025a. Optional extra robots:
`sudo apt install ros-jazzy-webots-ros2`.

**More:** [README2.md](README2.md) for installation, details and implementation ·
[CHANGELOG.md](CHANGELOG.md) for what changed.
