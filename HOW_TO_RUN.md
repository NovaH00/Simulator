# How to Build and Run the BFMC Simulator

This repository is a **ROS 1 (catkin) + Gazebo Classic** workspace.

## Repository Overview

- `src/sim_pkg` — Gazebo worlds and `.launch` files (e.g., `map_with_car.launch`, `map_with_all_objects.launch`)
- `src/models_pkg` — 3D SDF models for the car, track, traffic signs, traffic lights, and obstacles
- `src/plugins_pkgs` — C++ Gazebo/ROS plugins (`car_plugin`, `gps_plugin`, `bno055_plugin`, `traffic_light_plugin`, `pedestrian_object_plugin`)
- `src/utils` — Custom ROS messages (`localisation.msg`, `IMU.msg`)
- `src/example` — Sample Python nodes (`control.py` for WASD keyboard control on `/automobile/command`, `camera.py` for previewing all four vehicle cameras in a 2x2 grid)
- `src/traffic_light_pkg` — Traffic light state publisher (`tl_talker.py`)
- `src/remote_bridge` — TCP bridge for remote vehicle control and camera streaming

## Prerequisites

The simulator targets **ROS 1 Noetic** and **Gazebo Classic** (Ubuntu 20.04). On newer Linux distributions (such as Ubuntu 24.04) where ROS 1 is not natively available, run it inside a `osrf/ros:noetic-desktop-full` Docker container with X11 forwarding for the Gazebo GUI.

## Quick Start (Helper Script)

Use `./run_simulator.sh` to start the container, build the workspace if needed, launch Gazebo, start the remote control bridge, and drop into an interactive container shell:

- **Map and car only (default):**
  ```bash
  ./run_simulator.sh
  ```
- **Map, car, and all objects (signs, obstacles, traffic lights):**
  ```bash
  ./run_simulator.sh --all
  ```
- **Force rebuild (`catkin_make`) before launching:**
  ```bash
  ./run_simulator.sh --build
  ```

The helper script starts the remote bridge after the ROS master is ready. The
bridge listens on `127.0.0.1:22222`.

Type `exit` in the container shell to stop the simulator and bridge, and clean up the container.

## Running with Docker (Manual)

1. **Allow local Docker X11 access and start the container:**

   ```bash
   xhost +local:docker
   docker run -it --rm \
     --name bfmc-sim \
     --net=host \
     --gpus all \
     -e NVIDIA_VISIBLE_DEVICES=all \
     -e NVIDIA_DRIVER_CAPABILITIES=all \
     -e DISPLAY=$DISPLAY \
     -e QT_X11_NO_MITSHM=1 \
     -v /tmp/.X11-unix:/tmp/.X11-unix \
     -v /home/nova/src/thirdparty/Simulator:/sim_ws \
     -w /sim_ws \
     osrf/ros:noetic-desktop-full bash
   ```

   > **Note:** `NVIDIA_DRIVER_CAPABILITIES=all` is required so the container gets NVIDIA OpenGL/GLX support for Gazebo instead of falling back to Mesa software rendering. You can verify this inside the container with `glxinfo | grep "OpenGL renderer"`.
   >
   > **Track Texture Size:** `src/models_pkg/track/materials/scripts/bfmc_track.material` originally references `2021_Big.png` (`29378x30000`), which exceeds `GL_MAX_TEXTURE_SIZE` (`16384` on many setups) and freezes `gzclient`. `2021_Medium.png` (`13871x14164`) or `2021_Small.png` (`6936x7083`) avoids this issue.

2. **Build the catkin workspace (inside the container):**

   ```bash
   source /opt/ros/noetic/setup.bash
   catkin_make
   source devel/setup.bash
   ```

3. **Set Gazebo model paths (required so Gazebo does not hang trying to fetch from the retired `models.gazebosim.org` server):**

   ```bash
   export GAZEBO_MODEL_DATABASE_URI=""
   export GAZEBO_MODEL_PATH=/sim_ws/src/models_pkg:$GAZEBO_MODEL_PATH
   ```

4. **Launch the simulator:**

   - Map and car only:
     ```bash
     roslaunch sim_pkg map_with_car.launch
     ```
   - Map, car, and all signs, obstacles, and traffic lights:
     ```bash
     roslaunch sim_pkg map_with_all_objects.launch
     ```

## Running the Example Nodes (Optional)

Open a second shell in the running container using:

```bash
./connect_shell.sh
```

(or manually with `docker exec -it bfmc-sim bash` followed by `source /sim_ws/devel/setup.bash`).

- **Keyboard control** (`./run_simulator.sh` installs `pynput` automatically; if using manual Docker setup, run `apt update && apt install -y python3-pip && pip3 install pynput` first):
  ```bash
  rosrun example control.py
  ```
- **Camera preview** (all four feeds in a 2x2 grid):
  ```bash
  rosrun example camera.py
  ```

  Show one feed:
  ```bash
  rosrun example camera.py /automobile/camera_left/image_raw
  ```

  The grid labels each feed as `FRONT`, `LEFT`, `REAR`, or `RIGHT`. Press `Esc` to close the preview window.

## Remote Control

The `remote_bridge` package controls the vehicle over TCP and streams telemetry
and all four camera feeds. `run_simulator.sh` starts it automatically after the
simulator. If you launch the simulator manually, start the bridge with:

```bash
roslaunch remote_bridge remote_bridge.launch
```

See [`HOW_TO_CONTROL.md`](HOW_TO_CONTROL.md) for the client workflow, protocol
summary, security setup, and troubleshooting. The full wire protocol is in
[`SPECS.md`](SPECS.md).

## Additional Documentation

See `README.md` for the official Bosch Future Mobility Challenge simulator documentation link.
