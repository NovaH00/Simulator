#!/usr/bin/env python3
"""TCP bridge between a remote client and the BFMC Gazebo vehicle.

The bridge implements the protocol in SPECS.md. It accepts one TCP client,
translates DRIVE messages into /automobile/command JSON commands, and sends
TELEMETRY, VIDEO, and STATUS messages back to the client.
"""

import json
import math
import queue
import socket
import struct
import sys
import threading
import time
from typing import Dict, Optional, Tuple

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from gazebo_msgs.msg import LinkStates, ModelStates
from sensor_msgs.msg import Image
from std_msgs.msg import String

MAGIC = b"BFMC"
VERSION = 1
MAX_LENGTH = 16 * 1024 * 1024

TYPE_DRIVE = 0x10
TYPE_TELEMETRY = 0x01
TYPE_VIDEO = 0x02
TYPE_STATUS = 0x03

LEVEL_INFO = 0
LEVEL_WARNING = 1
LEVEL_ERROR = 2

STATUS_CLIENT_CONNECTED = 0x0001
STATUS_COMMAND_CLAMPED = 0x0002
STATUS_COMMAND_INVALID = 0x0003
STATUS_WATCHDOG_STOP = 0x0004
STATUS_VERSION_MISMATCH = 0x0005
STATUS_CAMERA_FRAME_DROPPED = 0x0006
STATUS_INTERNAL_ERROR = 0x0007
STATUS_SECOND_CLIENT_REJECTED = 0x0008

MAX_SPEED = 0.5
MAX_ANGLE = 30.0

FRAME_WIDTH = 640
FRAME_HEIGHT = 480
MAX_FRAME_SIZE = 3 * 1024 * 1024
MAX_FRAME_COUNT = 4

CAMERAS = [
    (0, "front", "/automobile/image_raw"),
    (1, "left", "/automobile/camera_left/image_raw"),
    (2, "rear", "/automobile/camera_rear/image_raw"),
    (3, "right", "/automobile/camera_right/image_raw"),
]


class ProtocolVersionError(Exception):
    """The peer sent a protocol version that this bridge does not support."""

    def __init__(self, version: int):
        super().__init__("unsupported protocol version {}".format(version))
        self.version = version


def now_us() -> int:
    """Return the current wall-clock time in microseconds since the Unix epoch."""
    return time.time_ns() // 1000


def pack_message(
    msg_type: int,
    seq: int,
    payload: bytes,
    timestamp_us: Optional[int] = None
) -> bytes:
    """Build one complete protocol message."""
    if timestamp_us is None:
        timestamp_us = now_us()
    body = struct.pack("!IQ", seq & 0xFFFFFFFF, timestamp_us) + payload
    header = struct.pack("!4sBBI", MAGIC, VERSION, msg_type, len(body))
    return header + body


def recv_exact(sock: socket.socket, size: int) -> bytes:
    """Read exactly size bytes from a blocking socket."""
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            raise ConnectionError("connection closed")
        data.extend(chunk)
    return bytes(data)


def read_message(sock: socket.socket) -> Tuple[int, int, int, bytes]:
    """Read one protocol message and return type, seq, timestamp, and payload."""
    header = recv_exact(sock, 10)
    magic, version, msg_type, length = struct.unpack("!4sBBI", header)
    if magic != MAGIC:
        raise ValueError("bad magic")
    if version != VERSION:
        raise ProtocolVersionError(version)
    if length < 12 or length > MAX_LENGTH:
        raise ValueError("invalid message length")
    body = recv_exact(sock, length)
    seq, timestamp_us = struct.unpack("!IQ", body[:12])
    return msg_type, seq, timestamp_us, body[12:]


def utf8_prefix(text: str, limit: int) -> bytes:
    """Encode text as UTF-8 and truncate on a valid character boundary."""
    data = text.encode("utf-8")
    if len(data) <= limit:
        return data
    data = data[:limit]
    while data:
        try:
            data.decode("utf-8")
            return data
        except UnicodeDecodeError:
            data = data[:-1]
    return b""


def quat_to_matrix(q) -> np.ndarray:
    """Convert a geometry_msgs quaternion to a 3x3 rotation matrix."""
    x = float(q.x)
    y = float(q.y)
    z = float(q.z)
    w = float(q.w)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        return np.eye(3)
    x /= norm
    y /= norm
    z /= norm
    w /= norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)


class RemoteBridge:
    """ROS side of the remote-control bridge."""

    def __init__(self):
        self.port = int(rospy.get_param("~port", 22222))
        self.bind_address = str(rospy.get_param("~bind_address", "127.0.0.1"))
        self.video_rate = max(
            0.1, min(30.0, float(rospy.get_param("~video_rate", 15.0)))
        )
        self.telemetry_rate = max(
            1.0, min(50.0, float(rospy.get_param("~telemetry_rate", 20.0)))
        )
        self.jpeg_quality = max(
            1, min(100, int(rospy.get_param("~jpeg_quality", 80)))
        )
        self.command_timeout = max(
            0.05, float(rospy.get_param("~command_timeout", 0.3))
        )
        self.stale_timeout = max(
            0.05, float(rospy.get_param("~stale_timeout", 0.2))
        )
        self.model_name = str(rospy.get_param("~model_name", "automobile"))

        self.state_lock = threading.Lock()
        self.camera_lock = threading.Lock()
        self.session_lock = threading.Lock()

        self.last_drive_time = time.monotonic()
        self.watchdog_fired = False
        self.last_applied_speed = 0.0
        self.last_applied_angle = 0.0
        self.last_command_speed = 0.0
        self.last_command_angle = 0.0

        self.measured_speed = 0.0
        self.measured_speed_time = 0.0
        self.measured_angle = 0.0
        self.measured_angle_time = 0.0
        self.model_rotation = np.eye(3)
        self.model_rotation_time = 0.0

        self.camera_frames = {
            camera_id: None for camera_id, _, _ in CAMERAS
        }
        self.camera_seq = {
            camera_id: 0 for camera_id, _, _ in CAMERAS
        }
        self.camera_time_us = {
            camera_id: 0 for camera_id, _, _ in CAMERAS
        }
        self.cv_bridge = CvBridge()

        self.session = None
        self.listener = None
        self.server_thread = None
        self.shutting_down = False

        self.command_pub = rospy.Publisher(
            "/automobile/command", String, queue_size=1
        )

        self.image_subs = []
        for camera_id, _, topic in CAMERAS:
            self.image_subs.append(rospy.Subscriber(
                topic,
                Image,
                lambda msg, cid=camera_id: self._image_callback(cid, msg),
                queue_size=1,
                buff_size=2 ** 24,
            ))

        self.model_sub = rospy.Subscriber(
            "/gazebo/model_states",
            ModelStates,
            self._model_callback,
            queue_size=1,
        )
        self.link_sub = rospy.Subscriber(
            "/gazebo/link_states",
            LinkStates,
            self._link_callback,
            queue_size=1,
        )

    def start(self) -> None:
        """Publish the initial stop command and start the TCP server."""
        self.last_drive_time = time.monotonic()
        self.watchdog_fired = False
        self.publish_stop(0.0)

        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            listener.bind((self.bind_address, self.port))
            listener.listen(1)
            listener.settimeout(0.5)
        except OSError:
            listener.close()
            raise

        self.listener = listener
        self.server_thread = threading.Thread(
            target=self._accept_loop,
            name="remote-bridge-accept",
            daemon=True,
        )
        self.server_thread.start()
        rospy.loginfo(
            "Remote bridge listening on %s:%d",
            self.bind_address,
            self.port,
        )

    def _accept_loop(self) -> None:
        while not self.shutting_down and not rospy.is_shutdown():
            listener = self.listener
            if listener is None:
                return
            try:
                conn, addr = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                return

            with self.session_lock:
                active = self.session is not None and not self.session.closed.is_set()

            if active:
                self._reject_client(conn, addr)
                continue

            rospy.loginfo(
                "Remote client connected from %s:%d", addr[0], addr[1]
            )
            session = ClientSession(self, conn, addr)
            with self.session_lock:
                self.session = session
            try:
                session.start()
            except Exception as exc:
                rospy.logerr("Failed to start client session: %s", exc)
                session.close(notify=False)
                with self.session_lock:
                    if self.session is session:
                        self.session = None

    def _reject_client(self, conn: socket.socket, addr) -> None:
        text = utf8_prefix("another client is connected", 256)
        payload = struct.pack(
            "!BHH", LEVEL_WARNING, STATUS_SECOND_CLIENT_REJECTED, len(text)
        ) + text
        try:
            conn.settimeout(1.0)
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.sendall(pack_message(TYPE_STATUS, 0, payload))
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass
        rospy.logwarn(
            "Rejected second client from %s:%d", addr[0], addr[1]
        )

    def _model_callback(self, msg: ModelStates) -> None:
        index = None
        for i, name in enumerate(msg.name):
            if name == self.model_name or name.endswith("::" + self.model_name):
                index = i
                break
        if index is None:
            return

        pose = msg.pose[index]
        twist = msg.twist[index]
        rotation = quat_to_matrix(pose.orientation)
        world_velocity = np.array([
            float(twist.linear.x),
            float(twist.linear.y),
            float(twist.linear.z),
        ], dtype=float)
        body_velocity = rotation.T.dot(world_velocity)

        with self.state_lock:
            self.model_rotation = rotation
            self.model_rotation_time = time.monotonic()
            self.measured_speed = float(body_velocity[0])
            self.measured_speed_time = time.monotonic()

    def _link_callback(self, msg: LinkStates) -> None:
        left_index = None
        right_index = None

        for i, name in enumerate(msg.name):
            if (
                name.endswith("::steer_left::link_steer")
                or name == "steer_left::link_steer"
            ):
                left_index = i
            elif (
                name.endswith("::steer_right::link_steer")
                or name == "steer_right::link_steer"
            ):
                right_index = i

        if left_index is None and right_index is None:
            return

        with self.state_lock:
            if time.monotonic() - self.model_rotation_time > 1.0:
                return
            model_rotation = self.model_rotation.copy()

        angles = []
        for index in (left_index, right_index):
            if index is None:
                continue
            steer_rotation = quat_to_matrix(msg.pose[index].orientation)
            relative = model_rotation.T.dot(steer_rotation)
            forward = relative.dot(np.array([1.0, 0.0, 0.0], dtype=float))
            angles.append(-math.degrees(math.atan2(
                float(forward[1]), float(forward[0])
            )))

        if not angles:
            return

        with self.state_lock:
            self.measured_angle = sum(angles) / float(len(angles))
            self.measured_angle_time = time.monotonic()

    def _image_callback(self, camera_id: int, msg: Image) -> None:
        try:
            frame = self.cv_bridge.imgmsg_to_cv2(
                msg, desired_encoding="bgr8"
            )
        except Exception as exc:
            rospy.logwarn_throttle(
                5.0,
                "Image conversion failed on camera %d: %s",
                camera_id,
                exc,
            )
            return

        with self.camera_lock:
            self.camera_frames[camera_id] = frame
            self.camera_seq[camera_id] += 1
            self.camera_time_us[camera_id] = now_us()

    def get_telemetry(self) -> Tuple[float, float, int]:
        """Return speed, steering angle, and flags for outbound messages."""
        now = time.monotonic()
        with self.state_lock:
            speed_valid = (
                now - self.measured_speed_time
            ) <= self.stale_timeout
            angle_valid = (
                now - self.measured_angle_time
            ) <= self.stale_timeout
            speed = (
                self.measured_speed if speed_valid else self.last_applied_speed
            )
            angle = (
                self.measured_angle if angle_valid else self.last_applied_angle
            )
            control_active = (
                now - self.last_drive_time
            ) <= self.command_timeout

        flags = 0
        if speed_valid:
            flags |= 1 << 0
        if angle_valid:
            flags |= 1 << 1
        if control_active:
            flags |= 1 << 2
        if not control_active:
            flags |= 1 << 3
        return float(speed), float(angle), flags

    def _publish_command(self, command: dict) -> None:
        self.command_pub.publish(
            json.dumps(command, separators=(",", ":"))
        )

    def apply_drive(self, speed: float, angle: float) -> None:
        """Apply a validated DRIVE command to the vehicle."""
        now = time.monotonic()
        with self.state_lock:
            self.last_drive_time = now
            self.watchdog_fired = False
            old_speed = self.last_applied_speed
            old_angle = self.last_applied_angle
            self.last_command_speed = speed
            self.last_command_angle = angle

        if speed == old_speed and angle == old_angle:
            return

        if speed == 0.0:
            self._publish_command({
                "action": "3",
                "steerAngle": float(angle),
            })
        else:
            if angle != old_angle:
                self._publish_command({
                    "action": "2",
                    "steerAngle": float(angle),
                })
            if speed != old_speed:
                self._publish_command({
                    "action": "1",
                    "speed": float(speed),
                })

        with self.state_lock:
            self.last_applied_speed = speed
            self.last_applied_angle = angle

    def publish_stop(self, angle: float = 0.0) -> None:
        """Command action 3 with the supplied steering angle."""
        angle = float(angle)
        self._publish_command({
            "action": "3",
            "steerAngle": angle,
        })
        with self.state_lock:
            self.last_applied_speed = 0.0
            self.last_applied_angle = angle
            self.last_command_speed = 0.0
            self.last_command_angle = angle

    def check_watchdog(self, session: "ClientSession") -> None:
        """Stop the vehicle once if the command timeout has expired."""
        now = time.monotonic()
        with self.state_lock:
            expired = (
                now - self.last_drive_time
            ) > self.command_timeout
            fire = expired and not self.watchdog_fired
            if fire:
                self.watchdog_fired = True

        if fire:
            self.publish_stop(0.0)
            session.send_status(
                LEVEL_WARNING,
                STATUS_WATCHDOG_STOP,
                "command timeout",
            )

    def on_client_connected(self, session: "ClientSession") -> None:
        """Reset command state and announce the new client."""
        with self.state_lock:
            self.last_drive_time = time.monotonic()
            self.watchdog_fired = False
            self.last_applied_speed = 0.0
            self.last_applied_angle = 0.0
            self.last_command_speed = 0.0
            self.last_command_angle = 0.0

        self.publish_stop(0.0)
        session.send_status(
            LEVEL_INFO,
            STATUS_CLIENT_CONNECTED,
            "client connected",
        )

    def on_client_disconnected(self, session: "ClientSession") -> None:
        """Stop the vehicle after a normal client disconnect."""
        if not self.shutting_down:
            self.publish_stop(0.0)

        with self.session_lock:
            if self.session is session:
                self.session = None

        if not self.shutting_down:
            rospy.loginfo("Remote client disconnected")

    def shutdown(self) -> None:
        """Stop the vehicle and close the listening and client sockets."""
        if self.shutting_down:
            return
        self.shutting_down = True

        self.publish_stop(0.0)

        listener = self.listener
        self.listener = None
        if listener is not None:
            try:
                listener.close()
            except OSError:
                pass

        with self.session_lock:
            session = self.session
            self.session = None
        if session is not None:
            session.close(notify=False)

    def build_telemetry_message(self, session: "ClientSession") -> bytes:
        speed, angle, flags = self.get_telemetry()
        payload = struct.pack("!ffB", speed, angle, flags)
        return pack_message(
            TYPE_TELEMETRY,
            session.next_seq(),
            payload,
        )

    def build_video_message(
        self, session: "ClientSession"
    ) -> Optional[bytes]:
        speed, angle, flags = self.get_telemetry()

        with self.camera_lock:
            snapshot = {
                camera_id: (
                    self.camera_frames[camera_id],
                    self.camera_seq[camera_id],
                    self.camera_time_us[camera_id],
                )
                for camera_id, _, _ in CAMERAS
            }

        records = []
        for camera_id, name, _ in CAMERAS:
            frame, frame_seq, frame_time_us = snapshot[camera_id]
            if frame is None:
                continue
            if frame_seq <= session.last_sent_frame_seq[camera_id]:
                continue

            session.last_sent_frame_seq[camera_id] = frame_seq

            try:
                if (
                    frame.shape[1] != FRAME_WIDTH
                    or frame.shape[0] != FRAME_HEIGHT
                ):
                    frame = cv2.resize(
                        frame,
                        (FRAME_WIDTH, FRAME_HEIGHT),
                        interpolation=cv2.INTER_AREA,
                    )
                ok, encoded = cv2.imencode(
                    ".jpg",
                    frame,
                    [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality],
                )
                if not ok:
                    session.send_status_limited(
                        LEVEL_WARNING,
                        STATUS_CAMERA_FRAME_DROPPED,
                        "JPEG encode failed for {}".format(name),
                    )
                    continue
                data = encoded.tobytes()
                if len(data) > MAX_FRAME_SIZE:
                    session.send_status_limited(
                        LEVEL_WARNING,
                        STATUS_CAMERA_FRAME_DROPPED,
                        "frame too large for {}".format(name),
                    )
                    continue
                height, width = frame.shape[:2]
                if width > 4096 or height > 4096:
                    session.send_status_limited(
                        LEVEL_WARNING,
                        STATUS_CAMERA_FRAME_DROPPED,
                        "frame dimensions too large for {}".format(name),
                    )
                    continue
                records.append(struct.pack(
                    "!BBHHQI",
                    camera_id,
                    0,
                    width,
                    height,
                    frame_time_us,
                    len(data),
                ) + data)
            except Exception as exc:
                session.send_status_limited(
                    LEVEL_WARNING,
                    STATUS_CAMERA_FRAME_DROPPED,
                    "frame error for {}: {}".format(name, exc),
                )

        if not records:
            return None

        payload = struct.pack(
            "!ffBB", speed, angle, flags, len(records)
        ) + b"".join(records)
        return pack_message(
            TYPE_VIDEO,
            session.next_seq(),
            payload,
        )


class ClientSession:
    """One TCP client connection and its protocol threads."""

    def __init__(self, bridge: RemoteBridge, sock: socket.socket, addr):
        self.bridge = bridge
        self.sock = sock
        self.addr = addr
        self.closed = threading.Event()
        self._close_lock = threading.Lock()

        self._control_queue = queue.Queue()
        self._video_queue = queue.Queue(maxsize=2)
        self._wake = threading.Event()

        self._seq_lock = threading.Lock()
        self.tx_seq = 0

        self._status_lock = threading.Lock()
        self._last_status_time: Dict[int, float] = {}

        self.last_sent_frame_seq = {
            camera_id: 0 for camera_id, _, _ in CAMERAS
        }

        self._threads = []

        try:
            self.sock.setsockopt(
                socket.IPPROTO_TCP, socket.TCP_NODELAY, 1
            )
            self.sock.settimeout(None)
        except OSError:
            pass

    def start(self) -> None:
        self._start_thread(self._writer_loop, "writer")
        self.bridge.on_client_connected(self)
        self._start_thread(self._telemetry_loop, "telemetry")
        self._start_thread(self._video_loop, "video")
        self._start_thread(self._reader_loop, "reader")

    def _start_thread(self, target, name: str) -> None:
        thread = threading.Thread(
            target=target,
            name="remote-bridge-" + name,
            daemon=True,
        )
        thread.start()
        self._threads.append(thread)

    def next_seq(self) -> int:
        with self._seq_lock:
            seq = self.tx_seq
            self.tx_seq = (self.tx_seq + 1) & 0xFFFFFFFF
            return seq

    def send_status(self, level: int, code: int, text: str) -> None:
        if self.closed.is_set():
            return
        data = utf8_prefix(text, 256)
        payload = struct.pack(
            "!BHH", level, code, len(data)
        ) + data
        self._control_queue.put(pack_message(
            TYPE_STATUS,
            self.next_seq(),
            payload,
        ))
        self._wake.set()

    def send_status_limited(
        self, level: int, code: int, text: str
    ) -> None:
        now = time.monotonic()
        with self._status_lock:
            last = self._last_status_time.get(code, 0.0)
            if now - last < 1.0:
                return
            self._last_status_time[code] = now
        self.send_status(level, code, text)

    def _writer_loop(self) -> None:
        while not self.closed.is_set():
            message = None
            try:
                message = self._control_queue.get_nowait()
            except queue.Empty:
                try:
                    message = self._video_queue.get_nowait()
                except queue.Empty:
                    self._wake.wait(0.05)
                    self._wake.clear()
                    continue

            if message is None:
                continue
            try:
                self.sock.sendall(message)
            except OSError:
                self.close()
                return

    def _telemetry_loop(self) -> None:
        period = 1.0 / self.bridge.telemetry_rate
        next_time = time.monotonic()
        while not self.closed.is_set():
            self.bridge.check_watchdog(self)
            try:
                message = self.bridge.build_telemetry_message(self)
            except Exception as exc:
                rospy.logerr("Telemetry build failed: %s", exc)
                self.send_status(
                    LEVEL_ERROR,
                    STATUS_INTERNAL_ERROR,
                    "telemetry build failed",
                )
                time.sleep(0.1)
                self.close()
                return

            self._control_queue.put(message)
            self._wake.set()

            next_time += period
            delay = next_time - time.monotonic()
            if delay > 0.0:
                self.closed.wait(delay)
            else:
                next_time = time.monotonic()

    def _video_loop(self) -> None:
        period = 1.0 / self.bridge.video_rate
        next_time = time.monotonic()
        while not self.closed.is_set():
            try:
                message = self.bridge.build_video_message(self)
            except Exception as exc:
                rospy.logerr("Video build failed: %s", exc)
                self.send_status(
                    LEVEL_ERROR,
                    STATUS_INTERNAL_ERROR,
                    "video build failed",
                )
                time.sleep(0.1)
                self.close()
                return

            if message is not None:
                self._put_video(message)

            next_time += period
            delay = next_time - time.monotonic()
            if delay > 0.0:
                self.closed.wait(delay)
            else:
                next_time = time.monotonic()

    def _put_video(self, message: bytes) -> None:
        dropped = False
        while not self.closed.is_set():
            try:
                self._video_queue.put_nowait(message)
                self._wake.set()
                if dropped:
                    self.send_status_limited(
                        LEVEL_WARNING,
                        STATUS_CAMERA_FRAME_DROPPED,
                        "video queue full",
                    )
                return
            except queue.Full:
                try:
                    self._video_queue.get_nowait()
                    dropped = True
                except queue.Empty:
                    pass

    def _reader_loop(self) -> None:
        while not self.closed.is_set():
            try:
                msg_type, _, _, payload = read_message(self.sock)
            except ProtocolVersionError as exc:
                self.send_status(
                    LEVEL_ERROR,
                    STATUS_VERSION_MISMATCH,
                    "unsupported protocol version {}".format(exc.version),
                )
                time.sleep(0.1)
                self.close()
                return
            except ValueError as exc:
                self.send_status(
                    LEVEL_WARNING,
                    STATUS_COMMAND_INVALID,
                    str(exc),
                )
                time.sleep(0.1)
                self.close()
                return
            except (ConnectionError, OSError):
                self.close()
                return

            if msg_type != TYPE_DRIVE:
                self.send_status_limited(
                    LEVEL_WARNING,
                    STATUS_COMMAND_INVALID,
                    "unsupported message type",
                )
                continue
            if len(payload) != 8:
                self.send_status_limited(
                    LEVEL_WARNING,
                    STATUS_COMMAND_INVALID,
                    "invalid DRIVE length",
                )
                continue

            speed, angle = struct.unpack("!ff", payload)
            if not (math.isfinite(speed) and math.isfinite(angle)):
                self.send_status_limited(
                    LEVEL_WARNING,
                    STATUS_COMMAND_INVALID,
                    "non-finite DRIVE value",
                )
                continue

            clamped_speed = max(-MAX_SPEED, min(MAX_SPEED, speed))
            clamped_angle = max(-MAX_ANGLE, min(MAX_ANGLE, angle))
            if clamped_speed != speed or clamped_angle != angle:
                self.send_status_limited(
                    LEVEL_WARNING,
                    STATUS_COMMAND_CLAMPED,
                    "DRIVE value clamped to protocol limits",
                )

            self.bridge.apply_drive(clamped_speed, clamped_angle)

    def close(self, notify: bool = True) -> None:
        with self._close_lock:
            if self.closed.is_set():
                return
            self.closed.set()

        self._wake.set()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass

        if notify:
            self.bridge.on_client_disconnected(self)


def _command_line_param(name: str, default: str) -> str:
    """Return a private ROS command-line parameter or the default."""
    prefix = f"_{name}:="
    for arg in rospy.myargv()[1:]:
        if arg.startswith(prefix):
            return arg[len(prefix):]
    return default


def _bridge_endpoint() -> Tuple[str, int]:
    """Return the configured bind address and port."""
    bind_address = _command_line_param(
        "bind_address",
        str(rospy.get_param("/remote_bridge/bind_address", "127.0.0.1")),
    )
    port = int(_command_line_param(
        "port",
        str(rospy.get_param("/remote_bridge/port", 22222)),
    ))
    return bind_address, port


def _port_is_in_use(bind_address: str, port: int) -> bool:
    """Return True when another process already listens on the endpoint."""
    probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        probe.bind((bind_address, port))
    except OSError:
        return True
    finally:
        probe.close()
    return False


def main() -> None:
    bind_address, port = _bridge_endpoint()
    if _port_is_in_use(bind_address, port):
        print(
            "Remote bridge is already listening on "
            f"{bind_address}:{port}. Not starting a second instance.",
            file=sys.stderr,
        )
        return

    rospy.init_node("remote_bridge")
    bridge = RemoteBridge()
    rospy.on_shutdown(bridge.shutdown)
    try:
        bridge.start()
    except OSError as exc:
        rospy.logfatal(
            "Cannot start remote bridge on %s:%d: %s",
            bridge.bind_address,
            bridge.port,
            exc,
        )
        return
    rospy.spin()
    bridge.shutdown()


if __name__ == "__main__":
    main()
