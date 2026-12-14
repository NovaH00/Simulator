# How to Control the Vehicle Remotely

This guide shows how to drive the simulated vehicle from another process or
another machine over TCP. The ROS side is the `remote_bridge` package. The
byte-level protocol is defined in [`SPECS.md`](SPECS.md).

## Architecture

```
Remote client (Python, C++, ...)
        |
        | TCP, port 22222, BFMC protocol version 1
        v
remote_bridge node (ROS 1)
        |
        +--> /automobile/command          (std_msgs/String, JSON)
        +<-- /automobile/image_raw        (front camera)
        +<-- /automobile/camera_left/image_raw
        +<-- /automobile/camera_rear/image_raw
        +<-- /automobile/camera_right/image_raw
        +<-- /gazebo/model_states         (measured speed)
        +<-- /gazebo/link_states          (measured steering)
```

The bridge translates each `DRIVE` message into the car plugin commands:

| Requested state | ROS command published |
|---|---|
| speed = 0 | `{"action":"3","steerAngle":angle}` |
| speed != 0, angle changed | `{"action":"2","steerAngle":angle}` |
| speed != 0, speed changed | `{"action":"1","speed":speed}` |

The bridge publishes only when the requested state changes. It does not resend
an unchanged command.

The client does not need ROS. It only needs a TCP socket and the message
format from `SPECS.md`.

## Start the Bridge

The bridge normally starts with the simulator. If it is not running, start it manually. Check first:

```bash
rosnode list | grep remote_bridge
```

Do not start a second bridge. A second node with the same name replaces the first one and can leave no bridge listening.

Use the launch file:

```bash
source /sim_ws/devel/setup.bash
roslaunch remote_bridge remote_bridge.launch
```

Or run the node directly:

```bash
rosrun remote_bridge remote_bridge.py
```

The default endpoint is `127.0.0.1:22222`.

### Bridge Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `~port` | `22222` | TCP port |
| `~bind_address` | `127.0.0.1` | Address to bind |
| `~video_rate` | `15.0` | Video messages per second, 0.1 to 30 |
| `~telemetry_rate` | `20.0` | Telemetry messages per second, 1 to 50 |
| `~jpeg_quality` | `80` | JPEG quality, 1 to 100 |
| `~command_timeout` | `0.3` | Watchdog timeout in seconds |
| `~stale_timeout` | `0.2` | Age before measured data is stale |
| `~model_name` | `automobile` | Gazebo model name |

Example with a different port and bind address:

```bash
roslaunch remote_bridge remote_bridge.launch port:=22223 bind_address:=0.0.0.0
```

You can also set the parameters with `rosparam` or with private arguments:

```bash
rosrun remote_bridge remote_bridge.py _port:=22223 _video_rate:=10.0
```

## Drive with the Example Client

The example client is `src/remote_bridge/scripts/remote_client.py`. It uses only
the Python 3 standard library, so it can run inside the container or on a
remote machine.

Inside the container:

```bash
rosrun remote_bridge remote_client.py --speed 0.1 --angle 0 --duration 5
```

On a remote machine, copy `remote_client.py` and run it directly:

```bash
python3 remote_client.py --host 127.0.0.1 --port 22222 \
  --speed 0.1 --angle 0 --duration 5
```

The client sends `DRIVE` at 20 Hz, prints telemetry and status messages, and
sends a stop command when it exits.

### Client Options

| Option | Default | Meaning |
|---|---|---|
| `--host` | `127.0.0.1` | Bridge address |
| `--port` | `22222` | Bridge port |
| `--speed` | `0.1` | Speed in m/s, positive forward |
| `--angle` | `0.0` | Steering angle in degrees, positive right |
| `--duration` | `5.0` | Run time in seconds, `0` means until Ctrl+C |
| `--rate` | `20.0` | `DRIVE` send rate in Hz |
| `--save-frames` | empty | Directory for the latest JPEG of each camera |

### Common Commands

Drive straight:

```bash
rosrun remote_bridge remote_client.py --speed 0.1 --angle 0 --duration 5
```

Turn right:

```bash
rosrun remote_bridge remote_client.py --speed 0.1 --angle 10 --duration 3
```

Turn left:

```bash
rosrun remote_bridge remote_client.py --speed 0.1 --angle -10 --duration 3
```

Stop:

```bash
rosrun remote_bridge remote_client.py --speed 0 --angle 0 --duration 2
```

Drive continuously until Ctrl+C:

```bash
rosrun remote_bridge remote_client.py --speed 0.1 --angle 0 --duration 0
```

Save one JPEG per camera:

```bash
rosrun remote_bridge remote_client.py --speed 0.1 --angle 0 --duration 4 \
  --save-frames /tmp/bfmc_frames
```

The files are `camera_0.jpg` (front), `camera_1.jpg` (left), `camera_2.jpg`
(rear), and `camera_3.jpg` (right).

## Protocol Summary

The full specification is in [`SPECS.md`](SPECS.md). These are the parts a
client needs first.

- Transport: TCP, default port 22222, one client at a time.
- Byte order: network byte order, big-endian.
- Maximum message length: 16 MiB.
- Magic: ASCII `BFMC`.
- Version: `1`.
- All floating point values are IEEE 754 binary32.

Every message starts with a 10-byte header:

| Field | Type | Size |
|---|---|---|
| Magic | `char[4]` | 4 bytes |
| Version | `u8` | 1 byte |
| Type | `u8` | 1 byte |
| Length | `u32` | 4 bytes |

`Length` counts the bytes after the `Length` field. Every message body then
starts with:

| Field | Type | Size |
|---|---|---|
| Sequence | `u32` | 4 bytes |
| Timestamp | `u64` | 8 bytes, microseconds |

### Message Types

| Type | Direction | Name | Payload |
|---|---|---|---|
| `0x10` | client to bridge | `DRIVE` | `float32 speed`, `float32 angle` |
| `0x01` | bridge to client | `TELEMETRY` | `float32 speed`, `float32 angle`, `u8 flags` |
| `0x02` | bridge to client | `VIDEO` | header plus camera frame records |
| `0x03` | bridge to client | `STATUS` | `u8 level`, `u16 code`, `u16 text_length`, UTF-8 text |

### DRIVE

Send this message at 20 Hz. The bridge stops the car if no valid `DRIVE`
arrives for 300 ms.

| Field | Range | Meaning |
|---|---|---|
| `speed` | -0.5 to +0.5 m/s | Positive is forward |
| `angle` | -30.0 to +30.0 deg | Positive is right |

The bridge clamps values outside the protocol range and sends
`COMMAND_CLAMPED`. It rejects NaN and infinity with `COMMAND_INVALID`.

The simulator plugin does not have a command watchdog of its own. The bridge
does. Keep sending commands while the car should move.

## Telemetry

`TELEMETRY` is sent at 20 Hz by default. It contains measured values, not only
the last command.

| Flag bit | Name | Meaning |
|---|---|---|
| 0 | `SPEED_VALID` | The speed is fresh measured data |
| 1 | `ANGLE_VALID` | The angle is fresh measured data |
| 2 | `CONTROL_ACTIVE` | A client is connected and a command arrived within 300 ms |
| 3 | `WATCHDOG_ACTIVE` | The command timeout expired and the bridge stopped the car |

If measured data is older than 200 ms, the bridge sends the last applied
command instead and clears the matching valid bit. A client should check the
flags before it treats a value as measured feedback.

The measured steering angle follows the command with a small delay. In the
tested simulator, a +10 degree command produced about +10.0 degrees of
measured steering after the steering column settled.

## Video

`VIDEO` is sent at 15 Hz by default. Each frame is JPEG, 640x480, quality 80.

| Camera ID | Topic | View |
|---|---|---|
| 0 | `/automobile/image_raw` | Front |
| 1 | `/automobile/camera_left/image_raw` | Left |
| 2 | `/automobile/camera_rear/image_raw` | Rear |
| 3 | `/automobile/camera_right/image_raw` | Right |

A `VIDEO` message can contain up to four frame records. The bridge omits a
camera when it has no new frame, so `FRAME_COUNT` can be smaller than four.
Keep the last frame for each camera.

Video is best-effort. Under backpressure the bridge drops the oldest video
message and sends `CAMERA_FRAME_DROPPED` at most once per second. Telemetry and
status messages are not dropped for video backpressure.

## Status Codes

| Code | Name | Level |
|---|---|---|
| `0x0001` | `CLIENT_CONNECTED` | Info |
| `0x0002` | `COMMAND_CLAMPED` | Warning |
| `0x0003` | `COMMAND_INVALID` | Warning |
| `0x0004` | `WATCHDOG_STOP` | Warning |
| `0x0005` | `VERSION_MISMATCH` | Error |
| `0x0006` | `CAMERA_FRAME_DROPPED` | Warning |
| `0x0007` | `INTERNAL_ERROR` | Error |
| `0x0008` | `SECOND_CLIENT_REJECTED` | Warning |

The bridge sends `CLIENT_CONNECTED` after a new client connects. On a protocol
version mismatch it sends `VERSION_MISMATCH` and closes the connection.

## Write Your Own Client

Start from `remote_client.py`, or implement the format in `SPECS.md`. The
minimum loop is:

1. Open a TCP connection to the bridge.
2. Start a reader thread or use `select` so telemetry and video do not block
   command sending.
3. Send a `DRIVE` message every 50 ms while the car should move.
4. Read `TELEMETRY`, `VIDEO`, and `STATUS` messages.
5. Send `DRIVE` with speed 0 before you close the connection.

A minimal DRIVE encoder in Python:

```python
import struct
import time

MAGIC = b"BFMC"
VERSION = 1
TYPE_DRIVE = 0x10


def drive_message(seq, speed, angle):
    payload = struct.pack("!ff", float(speed), float(angle))
    body = struct.pack(
        "!IQ", seq & 0xFFFFFFFF, time.time_ns() // 1000
    ) + payload
    return struct.pack(
        "!4sBBI", MAGIC, VERSION, TYPE_DRIVE, len(body)
    ) + body
```

A receiver must read exactly 10 header bytes, check the magic and version,
check `Length`, then read exactly `Length` body bytes. TCP can split or merge
messages. Do not assume one `recv` returns one message.

The bridge accepts one client. A second connection receives
`SECOND_CLIENT_REJECTED` and is closed. The simulator-to-client sequence number
starts at 0 for each new connection.

## Remote Access and Security

The bridge has no authentication and no encryption. Do not expose it directly
to an untrusted network.

### Recommended: SSH Tunnel

Run the simulator and bridge with host networking, keep the default
`bind_address` of `127.0.0.1`, and forward the port over SSH:

```bash
ssh -L 22222:127.0.0.1:22222 user@simulator-host
```

Then run the client on the local machine:

```bash
python3 remote_client.py --host 127.0.0.1 --port 22222 \
  --speed 0.1 --angle 0 --duration 5
```

### Docker Port Mapping

If the container uses `--net=host`, the bridge's `127.0.0.1` is the host
loopback. The SSH tunnel above is enough.

If the container uses bridge networking, bind the bridge to `0.0.0.0` inside
the container and publish the port only on the host loopback:

```bash
docker run ... -p 127.0.0.1:22222:22222 ...
roslaunch remote_bridge remote_bridge.launch bind_address:=0.0.0.0
```

Do not use `-p 22222:22222` on a machine reachable from an untrusted network.

## Troubleshooting

### `Connection refused`

- The bridge is not running. Check `rosnode list | grep remote_bridge`.
- The port is different. Check the launch arguments.
- The bridge bound to `127.0.0.1` but the client connects to another interface.
- A Docker port mapping is missing. Check `docker port <container>`.

### Client connects but receives no telemetry

- Gazebo is not running, or the car model is not spawned.
- The model name is not `automobile`. Set `~model_name`.
- `/gazebo/model_states` is empty. Check `rostopic hz /gazebo/model_states`.
- The bridge is waiting for the first model state. Wait a few seconds.

### No video or missing cameras

- Check each camera topic:

  ```bash
  rostopic hz /automobile/image_raw
  rostopic hz /automobile/camera_left/image_raw
  rostopic hz /automobile/camera_rear/image_raw
  rostopic hz /automobile/camera_right/image_raw
  ```

- Wait for the camera sensors to start after spawning. The first frames can
  take several seconds.
- Confirm that Gazebo has a working OpenGL context. On Docker, use
  `--gpus all` and `NVIDIA_DRIVER_CAPABILITIES=all`.
- Check `~/.ros/log` and the Gazebo terminal for camera plugin errors.

### The car does not move

- Check `/automobile/feedback` for `@1:ack;;` or `@MESS:err;;`.
- Send commands at 20 Hz. The bridge stops the car after 300 ms without a
  command.
- Check the speed and angle limits. Values outside the protocol range are
  clamped.
- Confirm that the car plugin is loaded:

  ```bash
  rosservice call /gazebo/get_model_properties "{model_name: automobile}"
  ```

- Confirm the car is not blocked by a wall or another object.

### The car keeps moving after the client stops

- The bridge watchdog should send a stop within 300 ms.
- Check the bridge log for `WATCHDOG_STOP`.
- Send an explicit stop with speed 0 and angle 0.
- Remember that action 3 is a software stop, not a parking brake. The car can
  coast or slide.

### Steering turns the wrong way

Positive `angle` is right, negative is left. If your controller uses the
opposite convention, negate the value before you send it.

### A second client is rejected

The bridge accepts one client at a time. Close the first client before you
connect another.

## Limits and Safety

- Protocol limits are -0.5 to +0.5 m/s and -30 to +30 degrees.
- The example controller uses a maximum of 0.3 m/s and 21 degrees. Start at
  0.1 m/s and small steering angles.
- Validate the wider protocol limits on the vehicle before you use them.
- The bridge has no obstacle avoidance and no collision protection.
- The stop command is a software stop. It does not hold the car on a slope.
- Test in a safe area and keep a way to stop the simulator.

## Reference

- [`SPECS.md`](SPECS.md) - complete wire protocol, message layouts, camera
  intrinsics, extrinsics, and reference host code.
- `src/remote_bridge/scripts/remote_bridge.py` - bridge implementation.
- `src/remote_bridge/scripts/remote_client.py` - example client.
