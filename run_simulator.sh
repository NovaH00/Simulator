#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONTAINER_NAME="bfmc-sim"
IMAGE="osrf/ros:noetic-desktop-full"
LAUNCH_FILE="map_with_car.launch"
FORCE_BUILD=0

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS]

Launch the BFMC Gazebo simulator in a ROS Noetic Docker container, start the
remote control bridge, and drop into an interactive container shell.

Options:
  -a, --all     Launch map with car, signs, obstacles, and traffic lights
                (map_with_all_objects.launch). Default: map_with_car.launch
  -b, --build   Force catkin_make before launching
  -h, --help    Show this help message

The remote control bridge listens on 127.0.0.1:22222.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -a|--all)
      LAUNCH_FILE="map_with_all_objects.launch"
      shift
      ;;
    -b|--build)
      FORCE_BUILD=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
done

if docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
  echo "Container '$CONTAINER_NAME' already exists. Stop/remove it first (e.g. 'docker rm -f $CONTAINER_NAME')." >&2
  exit 1
fi

if command -v xhost >/dev/null 2>&1; then
  xhost +local:docker >/dev/null 2>&1 || true
fi

echo "Starting BFMC Simulator ($LAUNCH_FILE)..."

docker run -it --rm \
  --name "$CONTAINER_NAME" \
  --net=host \
  --gpus all \
  -e NVIDIA_VISIBLE_DEVICES=all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -e GAZEBO_MODEL_DATABASE_URI="" \
  -e GAZEBO_MODEL_PATH="/sim_ws/src/models_pkg" \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$SCRIPT_DIR:/sim_ws" \
  -w /sim_ws \
  "$IMAGE" bash -c "
    source /opt/ros/noetic/setup.bash
    if ! python3 -c 'import pynput' >/dev/null 2>&1; then
      echo 'Installing pynput for example control...'
      apt-get update -qq && apt-get install -y -qq python3-pip >/dev/null && pip3 install -q pynput
    fi
    if [[ ! -f devel/setup.bash || $FORCE_BUILD -eq 1 ]]; then
      catkin_make
    fi
    source devel/setup.bash

    echo 'Launching roslaunch sim_pkg $LAUNCH_FILE in background (log: /tmp/roslaunch.log)...'
    roslaunch sim_pkg '$LAUNCH_FILE' >/tmp/roslaunch.log 2>&1 &
    SIM_PID=\$!

    echo 'Waiting for the ROS master...'
    MASTER_READY=0
    for _ in {1..60}; do
      if rosnode list >/dev/null 2>&1; then
        MASTER_READY=1
        break
      fi
      sleep 0.5
    done

    BRIDGE_PID=""
    if [[ \$MASTER_READY -eq 1 ]]; then
      echo 'Launching remote_bridge in background (log: /tmp/remote_bridge.log)...'
      roslaunch remote_bridge remote_bridge.launch >/tmp/remote_bridge.log 2>&1 &
      BRIDGE_PID=\$!
      BRIDGE_READY=0
      for _ in {1..20}; do
        if rosnode list 2>/dev/null | grep -qx '/remote_bridge'; then
          BRIDGE_READY=1
          break
        fi
        sleep 0.2
      done
      if [[ \$BRIDGE_READY -eq 1 ]]; then
        echo 'Remote bridge listening on 127.0.0.1:22222.'
      else
        echo 'Remote bridge did not start. See /tmp/remote_bridge.log.' >&2
      fi
    else
      echo 'ROS master did not start. Remote bridge was not started. See /tmp/roslaunch.log.' >&2
    fi

    cleanup() {
      if [[ -n \"\$BRIDGE_PID\" ]]; then
        kill \$BRIDGE_PID 2>/dev/null || true
      fi
      kill \$SIM_PID 2>/dev/null || true
    }
    trap cleanup EXIT

    echo 'Simulator is starting. Type \"tail -f /tmp/roslaunch.log\" or \"tail -f /tmp/remote_bridge.log\" to view logs, or \"exit\" to stop.'
    bash --rcfile <(cat ~/.bashrc 2>/dev/null; echo 'source /sim_ws/devel/setup.bash')
  "
