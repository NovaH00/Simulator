# Remote Control Protocol Specification

Version: 1.0

This document defines the binary protocol that a remote host uses to control the
vehicle and receive camera images from the simulator.

## 1. Architecture

```text
Remote host application
        |
        | TCP, port 22222, binary protocol
        v
Bridge node inside the simulator container
        |
        | ROS topics
        v
Gazebo car plugin and four camera sensors
```

The bridge is the TCP **server**. The remote host is the TCP **client**.

The bridge:

- Listens on TCP port 22222.
- Publishes JSON commands to `/automobile/command`.
- Subscribes to the four camera image topics.
- Reads vehicle speed and steering angle from Gazebo state.
- Applies the safety watchdog and the command limits.

The host does not publish ROS messages directly. It sends the binary packets
defined in this document.

## 2. Transport

| Property | Value |
|---|---|
| Protocol | TCP |
| Port | 22222 |
| Server | Simulator bridge |
| Client | Remote host |
| Clients per port | 1 |
| Byte order | Network byte order (big-endian) |
| Float format | IEEE 754 binary32 |
| Maximum `LENGTH` | 16 MiB |
| Command rate | 20 Hz recommended, 50 Hz maximum |
| Command timeout | 300 ms |
| Telemetry rate | 20 Hz |
| Video rate | 15 Hz default, 30 Hz maximum |

TCP is a byte stream. Both sides must read the exact number of bytes given by
the message length. A single `recv()` call may return fewer bytes than
requested. A single `send()` call may accept fewer bytes than requested. Loop
until the whole message is sent or received.

## 3. Data Types

| Name | Size | Encoding |
|---|---:|---|
| `u8` | 1 byte | Unsigned integer |
| `u16` | 2 bytes | Unsigned integer, big-endian |
| `u32` | 4 bytes | Unsigned integer, big-endian |
| `u64` | 8 bytes | Unsigned integer, big-endian |
| `f32` | 4 bytes | IEEE 754 binary32, big-endian |
| `magic` | 4 bytes | ASCII `BFMC` |
| `timestamp` | 8 bytes | Microseconds since the Unix epoch, `u64` |

Timestamps in simulator-to-host messages use the simulator host's wall clock.
Timestamps in host-to-simulator messages use the remote host's clock. The
`TIMESTAMP` and `FRAME_TIMESTAMP` fields always use microseconds.

## 4. Message Framing

Every message starts with the same 10-byte header:

```text
MAGIC       4 bytes   ASCII "BFMC"
VERSION     1 byte    Protocol version, currently 1
TYPE        1 byte    Message type
LENGTH      4 bytes   u32, number of bytes after the LENGTH field
```

`LENGTH` includes the common body and the message payload. The total message
size is `10 + LENGTH`.

The common body follows the header:

```text
SEQ         4 bytes   u32, per-direction sequence number
TIMESTAMP   8 bytes   u64, microseconds since the Unix epoch, send time
```

`SEQ` starts at 0 after each connection and increments by 1 for each message.
It wraps at 2^32. `SEQ` increments for every message the sender creates,
including a video message later dropped from the queue. A gap in received `SEQ`
means the sender dropped a message.

A receiver must:

1. Read exactly 10 bytes.
2. Check `MAGIC` and `VERSION`.
3. Check `LENGTH`.
4. Read `LENGTH` bytes.
5. Parse `SEQ`, `TIMESTAMP`, and the type-specific payload.

If `MAGIC` is wrong, close the connection. If `VERSION` is not 1, close the
connection. When the bridge detects a version mismatch, it sends `STATUS` with
code `VERSION_MISMATCH` before it closes. If `LENGTH` is smaller than 12 or
larger than 16 MiB, close the connection without reading the body.

Each message type defines a valid `LENGTH` or a rule to compute it. The bridge
ignores a `DRIVE` message whose `LENGTH` is wrong and sends `COMMAND_INVALID`.
The host closes the connection when a simulator-to-host message has an invalid
`LENGTH` or is otherwise malformed.

### Message types

| Direction | TYPE | Name | Purpose |
|---|---:|---|---|
| Host to simulator | `0x10` | `DRIVE` | Speed and steering command |
| Simulator to host | `0x01` | `TELEMETRY` | Speed, steering, and status flags |
| Simulator to host | `0x02` | `VIDEO` | Telemetry and camera frames |
| Simulator to host | `0x03` | `STATUS` | Informational, warning, or error message |

Types `0x11` to `0x1F` are reserved for future host-to-simulator messages.
Types `0x04` to `0x0F` are reserved for future simulator-to-host messages.

## 5. Host to Simulator: DRIVE

`TYPE = 0x10`

Payload after `SEQ` and `TIMESTAMP`:

```text
SPEED       4 bytes   f32, metres per second
ANGLE       4 bytes   f32, degrees
```

`LENGTH` is 20: 4 bytes for `SEQ`, 8 bytes for `TIMESTAMP`, 4 bytes for
`SPEED`, and 4 bytes for `ANGLE`. A `DRIVE` message with any other `LENGTH` is
invalid. The bridge sends `COMMAND_INVALID` and ignores it.

| Field | Unit | Range | Meaning |
|---|---|---:|---|
| `SPEED` | m/s | -0.5 to +0.5 | Positive is forward, negative is reverse |
| `ANGLE` | degrees | -30 to +30 | Positive is right, negative is left |

The host should send `DRIVE` at 20 Hz. The host may send the same values
repeatedly. The repeated packets act as a heartbeat. Every valid `DRIVE`
packet, including a duplicate or clamped packet, resets the command timeout.

The example controller uses 0.3 m/s and 21 degrees. The protocol limits above
are wider. Validate the wider limits on the vehicle before you use them.

The simulator clamps finite values to the ranges above. The simulator rejects
NaN and infinity, ignores the packet, and sends a `STATUS` warning with code
`COMMAND_INVALID`.

If the host sends faster than 50 Hz, the bridge may coalesce packets and apply
only the latest values.

## 6. Simulator to Host: TELEMETRY

`TYPE = 0x01`

Payload after `SEQ` and `TIMESTAMP`:

```text
SPEED       4 bytes   f32, metres per second
ANGLE       4 bytes   f32, degrees
FLAGS       1 byte    u8, status bits
```

`LENGTH` is 21: 4 bytes for `SEQ`, 8 bytes for `TIMESTAMP`, 4 bytes for
`SPEED`, 4 bytes for `ANGLE`, and 1 byte for `FLAGS`.

| Field | Meaning |
|---|---|
| `SPEED` | Measured longitudinal speed. Positive is forward. |
| `ANGLE` | Measured average front steering angle. Positive is right. |
| `FLAGS` | Bit field, defined below. |

### FLAGS bits

| Bit | Name | Meaning |
|---:|---|---|
| 0 | `SPEED_VALID` | `SPEED` is a measured value |
| 1 | `ANGLE_VALID` | `ANGLE` is a measured value |
| 2 | `CONTROL_ACTIVE` | A client is connected and its last command is within the 300 ms timeout |
| 3 | `WATCHDOG_ACTIVE` | The command timeout has expired; clears when a valid `DRIVE` packet arrives |
| 4–7 | Reserved | Must be 0 |

If a measured value is unavailable, the bridge sends the last applied command
and clears the corresponding valid bit. This fallback must be visible to the
host.

Measured values older than 200 ms are stale. Clear the valid bit when a value
is stale.

Recommended measurement sources:

- Speed: `/gazebo/model_states`, with the world twist transformed into the
  vehicle body frame.
- Steering: the front steer link poses from `/gazebo/link_states`, or joint
  positions if a joint state publisher is added.

Telemetry is sent at 20 Hz. Telemetry messages are never dropped because of
video backpressure.

## 7. Simulator to Host: VIDEO

`TYPE = 0x02`

Payload after `SEQ` and `TIMESTAMP`:

```text
SPEED         4 bytes   f32, metres per second
ANGLE         4 bytes   f32, degrees
FLAGS         1 byte    u8
FRAME_COUNT   1 byte    u8, 0 to 4
FRAMES        variable  zero or more frame records
```

`FLAGS` uses the same bit definitions as `TELEMETRY`.

Each frame record has this format:

```text
CAMERA_ID           1 byte    u8
ENCODING            1 byte    u8
WIDTH               2 bytes   u16, pixels
HEIGHT              2 bytes   u16, pixels
FRAME_TIMESTAMP     8 bytes   u64, microseconds since the Unix epoch, receive time
FRAME_SIZE          4 bytes   u32, bytes in FRAME
FRAME               variable  image data
```

| Field | Meaning |
|---|---|
| `CAMERA_ID` | 0 front, 1 left, 2 rear, 3 right |
| `ENCODING` | 0 JPEG, 1 raw BGR8 |
| `WIDTH`, `HEIGHT` | Image size in pixels |
| `FRAME_TIMESTAMP` | Time the bridge received the frame, in microseconds since the Unix epoch |
| `FRAME_SIZE` | Number of bytes in `FRAME` |

Each frame record adds 18 bytes of metadata plus `FRAME_SIZE` bytes of image
data. With no frames, `LENGTH` is 22.

### Frame limits

| Limit | Value |
|---|---:|
| Maximum frame width | 4096 pixels |
| Maximum frame height | 4096 pixels |
| Maximum frame size | 3 MiB |
| Maximum frame count | 4 |

For raw BGR8, `FRAME_SIZE` must equal `WIDTH * HEIGHT * 3`. Rows are
top-to-bottom with no padding.

JPEG frames should use quality 80 and 640x480 resolution. The receiver must not
assume a fixed JPEG size.

The bridge sends the latest frame for each camera at 15 Hz by default. Frames
are not hardware-synchronised. Two frames in one message may differ in age by
up to one camera period, approximately 33 ms.

If a camera has no new frame, the bridge omits that camera's frame record and
reduces `FRAME_COUNT`. The host keeps the last frame it received for that
camera. If no camera has a new frame, the bridge may skip the `VIDEO` message.

The bridge must not block command processing or telemetry while sending video.
Use a bounded video queue and drop the oldest video message when the client
cannot keep up. A whole `VIDEO` message counts as one queue item. Send
`CAMERA_FRAME_DROPPED` at most once per second.

## 8. Simulator to Host: STATUS

`TYPE = 0x03`

Payload after `SEQ` and `TIMESTAMP`:

```text
LEVEL         1 byte    u8
CODE          2 bytes   u16
TEXT_LENGTH   2 bytes   u16
TEXT          variable  UTF-8 text, maximum 256 bytes
```

`LENGTH` is `17 + TEXT_LENGTH`.

| `LEVEL` | Meaning |
|---:|---|
| 0 | Information |
| 1 | Warning |
| 2 | Error |

| `CODE` | Name | Meaning |
|---:|---|---|
| `0x0001` | `CLIENT_CONNECTED` | A client connected |
| `0x0002` | `COMMAND_CLAMPED` | A command value was clamped |
| `0x0003` | `COMMAND_INVALID` | A command was malformed or non-finite |
| `0x0004` | `WATCHDOG_STOP` | The command timeout expired |
| `0x0005` | `VERSION_MISMATCH` | The protocol version is not supported |
| `0x0006` | `CAMERA_FRAME_DROPPED` | A camera frame was dropped |
| `0x0007` | `INTERNAL_ERROR` | An internal bridge error occurred |
| `0x0008` | `SECOND_CLIENT_REJECTED` | A second client tried to connect |

`TEXT_LENGTH` must not exceed 256. The text is for diagnostics only. The host
must use `CODE` for program logic.

## 9. Bridge Behaviour

### 9.1 Command translation

The bridge translates each valid `DRIVE` packet into the existing JSON command
topic `/automobile/command`.

First compare the packet with the last applied values. If neither `SPEED` nor
`ANGLE` changed, do nothing except reset the command timeout. Repeated
heartbeat packets with the same values do not produce repeated ROS messages.

If a value changed and `SPEED == 0`, publish:

```json
{"action":"3","steerAngle":<ANGLE>}
```

If a value changed and `SPEED != 0`:

1. If `ANGLE` changed, publish:

   ```json
   {"action":"2","steerAngle":<ANGLE>}
   ```

2. If `SPEED` changed, publish:

   ```json
   {"action":"1","speed":<SPEED>}
   ```

Send the steering command before the speed command. This prevents a short
transient where the vehicle drives with the old steering angle.

### 9.2 Command timeout

If no valid `DRIVE` packet arrives for 300 ms:

1. Publish `{"action":"3","steerAngle":0.0}` once.
2. Clear `CONTROL_ACTIVE` and set `WATCHDOG_ACTIVE` in the telemetry flags.
3. Send a `STATUS` warning with code `WATCHDOG_STOP`.
4. Keep the vehicle stopped until a new valid `DRIVE` packet arrives. When that
   packet arrives, clear `WATCHDOG_ACTIVE` and resume normal control.

### 9.3 Disconnect and startup

On client disconnect, apply the stop action from section 9.2. Do not send the
`STATUS` warning because the client is gone.

On startup, the bridge applies a stop command and sets the vehicle speed to 0
and the steering angle to 0.

After a new connection, the bridge resets `SEQ` to 0 in the simulator-to-host
direction, clears its command state, applies a stop command, and sends `STATUS`
with code `CLIENT_CONNECTED`.

Only one client may be connected. Reject a second client with
`SECOND_CLIENT_REJECTED` and close the new connection.

### 9.4 Clamping and validation

For every `DRIVE` packet:

1. Reject the packet if `SPEED` or `ANGLE` is NaN or infinity. Send
   `COMMAND_INVALID`.
2. Clamp `SPEED` to [-0.5, +0.5] m/s.
3. Clamp `ANGLE` to [-30, +30] degrees.
4. Send a rate-limited `COMMAND_CLAMPED` warning if a value was clamped.
5. Apply the clamped values.

Rate-limit warnings to at most one per second.

### 9.5 Concurrency

Use one reader for host commands and one writer for the socket. Do not write
from multiple threads to the same socket.

Use a bounded queue for video messages. Never drop `TELEMETRY` or `STATUS`
messages because of video backpressure.

## 10. Camera Configuration

The simulator has four fixed cameras. These values are part of this protocol
version.

| ID | Name | ROS topic | Resolution | Sensor rate |
|---:|---|---|---|---:|
| 0 | Front | `/automobile/image_raw` | 640x480 | 30 Hz |
| 1 | Left | `/automobile/camera_left/image_raw` | 640x480 | 30 Hz |
| 2 | Rear | `/automobile/camera_rear/image_raw` | 640x480 | 30 Hz |
| 3 | Right | `/automobile/camera_right/image_raw` | 640x480 | 30 Hz |

The bridge sends video at 15 Hz by default. The sensor rate is the native
Gazebo camera rate.

Camera link names are `camera::link_camera`, `camera_left::link_camera`,
`camera_rear::link_camera`, and `camera_right::link_camera`.

### 10.1 Intrinsics

| Parameter | Value |
|---|---:|
| Horizontal field of view | 1.085594795 rad (62.2 degrees) |
| Focal length, `fx` and `fy` | 530.47 pixels |
| Principal point, `cx` | 320.0 pixels |
| Principal point, `cy` | 240.0 pixels |
| Distortion | 0 (ideal pinhole camera) |

If the bridge changes the image resolution, scale `fx`, `fy`, `cx`, and `cy` by
the same factor. The field of view does not change.

### 10.2 Extrinsics

The poses are relative to the `automobile` model frame. Rotation is
roll-pitch-yaw in radians. These values come from
`src/models_pkg/rcCar_assembly/model.sdf`.

| ID | Camera | Position (m) | RPY (rad) |
|---:|---|---|---|
| 0 | Front | `(0, 0, 0.2)` | `(0, 0.2617, 0)` |
| 1 | Left | `(0, 0.105, 0.14)` | `(0, 0.15, 1.5707963)` |
| 2 | Rear | `(-0.27, 0, 0.14)` | `(0, 0.15, 3.1415927)` |
| 3 | Right | `(0, -0.105, 0.14)` | `(0, 0.15, -1.5707963)` |

A positive pitch tilts the camera downward. The side and rear cameras have an
8.6-degree downward tilt. The front camera has a 15-degree downward tilt.

If the camera models or mount poses change, update this section and increment
the protocol version.

## 11. Safety

The protocol has no authentication and no encryption.

- Bind the TCP server to `127.0.0.1` by default.
- For remote access, use an SSH tunnel or a VPN.
- Do not expose port 22222 directly to the internet.

Local Docker example:

```bash
docker run ... -p 127.0.0.1:22222:22222 ...
```

Remote SSH tunnel example:

```bash
ssh -L 22222:127.0.0.1:22222 user@simulator-host
```

The remote client then connects to `127.0.0.1:22222`.

## 12. Reference Host Code

### 12.1 Pack a DRIVE message

```python
import struct
import time

MAGIC = b"BFMC"
VERSION = 1
TYPE_DRIVE = 0x10


def drive_message(seq: int, speed: float, angle: float) -> bytes:
    payload = struct.pack("!ff", speed, angle)
    body = struct.pack("!IQ", seq & 0xFFFFFFFF, time.time_ns() // 1000) + payload
    header = struct.pack("!4sBBI", MAGIC, VERSION, TYPE_DRIVE, len(body))
    return header + body
```

### 12.2 Read a message

```python
import struct
from typing import Tuple


def recv_exact(sock, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            raise ConnectionError("connection closed")
        data.extend(chunk)
    return bytes(data)


def read_message(sock) -> Tuple[int, int, int, int, bytes]:
    header = recv_exact(sock, 10)
    magic, version, msg_type, length = struct.unpack("!4sBBI", header)

    if magic != b"BFMC":
        raise ValueError("bad magic")
    if version != 1:
        raise ValueError(f"unsupported version: {version}")
    if length < 12 or length > 16 * 1024 * 1024:
        raise ValueError("invalid message length")

    body = recv_exact(sock, length)
    seq, timestamp = struct.unpack("!IQ", body[:12])
    return msg_type, seq, timestamp, length, body[12:]
```

## 13. Version History

| Version | Change |
|---|---|
| 1.0 | Initial binary protocol with framing, telemetry, video, status, and safety rules |
