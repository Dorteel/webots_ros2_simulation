#!/usr/bin/env bash
# One command for the browser simulator: checks, builds, then serves the page.
# The service starts each world through the profile's ROS launch file, so robot
# drivers, actions and sensor topics are the same as with the other run scripts.
set -eo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
WORKSPACE=${SIM_WORKSPACE:-$ROOT}
source "$ROOT/scripts/environment.sh"
PROFILE=multi-robot
BUILD_ONLY=false
CHECK_ONLY=false
PREVIEW=false
SERVER_ARGUMENTS=()
usage() {
    cat <<'EOF'
Usage: ./run_browser.sh [--profile multi-robot|generic|tiago] [--preview]
                        [--world NAME.wbt | --no-autostart]
                        [--port N] [--stream-port N] [--host ADDRESS] [--headless]
                        [--check-only | --build-only] [name:=value ...]

  --profile      ROS launch used for worlds (default multi-robot; tiago has pick/place actions)
  --world        world started right away (default: the profile's default world)
  --no-autostart start nothing until the page picks a world
  --preview      plain Webots without ROS (no build, no drivers, no ROS panel)
  --prompt-topic topic the chat box publishes to (default /user_prompt)
  --response-topic topic the chat shows replies from (default /robot_response)
  name:=value    extra ros2 launch arguments
Open the printed http:// address; worlds can be switched there. Ctrl-C stops everything.
EOF
}
while (($#)); do
    case "$1" in
        --profile) [[ $# -ge 2 ]] || { usage >&2; exit 2; }; PROFILE=$2; shift 2 ;;
        --preview) PREVIEW=true; shift ;;
        --port|--stream-port|--host|--webots|--world|--prompt-topic|--response-topic)
            [[ $# -ge 2 ]] || { usage >&2; exit 2; }; SERVER_ARGUMENTS+=("$1" "$2"); shift 2 ;;
        --headless|--no-autostart) SERVER_ARGUMENTS+=("$1"); shift ;;
        --build-only) BUILD_ONLY=true; shift ;;
        --check-only) CHECK_ONLY=true; shift ;;
        --help|-h) usage; exit 0 ;;
        *:=*) SERVER_ARGUMENTS+=(--launch-arg "$1"); shift ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done
case "$PROFILE" in
    generic|multi-robot) BUILD_PROFILE=$PROFILE ;;
    tiago) BUILD_PROFILE=basic ;;
    *) echo "Browser profiles: multi-robot, generic, tiago." >&2; exit 2 ;;
esac
export PYTHONPATH="$ROOT/webots_browser${PYTHONPATH:+:$PYTHONPATH}"
if $PREVIEW; then
    for argument in "${SERVER_ARGUMENTS[@]}"; do
        [[ $argument != --launch-arg ]] || { echo 'name:=value launch arguments need ROS; drop --preview.' >&2; exit 2; }
    done
    $CHECK_ONLY || $BUILD_ONLY && exit 0
    exec python3 -m webots_browser.server --project "$ROOT" --preview "${SERVER_ARGUMENTS[@]}"
fi
simulation_environment
# The page offers every world it can launch, so build both launch families. The
# selected profile's prerequisites are required; the other family is optional.
OTHER_PROFILE=basic
[[ $BUILD_PROFILE != basic ]] || OTHER_PROFILE=multi-robot
prerequisites=0
BUILD_PATHS=()
for build_profile in "$BUILD_PROFILE" "$OTHER_PROFILE"; do
    # simulation_profile also sets the global PROFILE; keep the browser profile.
    BROWSER_PROFILE=$PROFILE
    simulation_profile "$build_profile"
    if simulation_dependencies && python3 "$ROOT/scripts/preflight.py" "$build_profile"; then
        BUILD_PATHS+=("${SOURCE_PATHS[@]}")
    elif [[ $build_profile == "$BUILD_PROFILE" ]]; then
        prerequisites=2
    else
        echo "Note: $build_profile worlds will fail to start until the problems above are fixed." >&2
    fi
    PROFILE=$BROWSER_PROFILE
done
SOURCE_PATHS=("${BUILD_PATHS[@]}")
python3 -c 'import cv2' 2>/dev/null || echo 'Note: python3-opencv is missing; camera tiles in the page stay empty.' >&2
python3 -c "from ament_index_python.packages import get_package_share_directory as d; d('webots_ros2_turtlebot')" \
    2>/dev/null || echo 'Note: Webots ROS 2 examples are not installed: sudo apt install ros-jazzy-webots-ros2' >&2
[[ $prerequisites == 0 ]] || exit 2
$CHECK_ONLY && exit 0
mkdir -p "$WORKSPACE"
cd "$WORKSPACE"
# Incremental colcon builds also detect changed sources and interfaces.
if ! timeout --signal=INT --kill-after=10s 600s colcon --log-base "$WORKSPACE/log" build \
    --base-paths "${SOURCE_PATHS[@]}" --build-base "$WORKSPACE/build" \
    --install-base "$WORKSPACE/install" --symlink-install; then
    echo 'Build failed; inspect log/latest_build. See REPOSITORY_GUIDE.md for dependencies.' >&2
    exit 3
fi
source "$WORKSPACE/install/setup.bash"
$BUILD_ONLY && exit 0
if [[ $PROFILE == tiago ]]; then
    python3 - <<'PY' || exit 2
import socket
with socket.socket() as probe:
    try:
        probe.bind(('127.0.0.1', 8765))
    except OSError:
        raise SystemExit('Supervisor port 8765 is occupied; stop the other apartment simulation first.')
PY
fi
export ROS_LOG_DIR=${ROS_LOG_DIR:-$WORKSPACE/log/ros}
mkdir -p "$ROS_LOG_DIR"
cd "$ROOT"
echo "Starting browser simulator, ROS profile $PROFILE (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}). Ctrl-C stops it and the simulation."
# The service stops its ros2 launch (and Webots) itself on Ctrl-C or SIGTERM.
exec python3 -m webots_browser.server --project "$ROOT" --ros-profile "$PROFILE" "${SERVER_ARGUMENTS[@]}"
