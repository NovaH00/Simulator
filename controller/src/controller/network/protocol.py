import struct
import time
from dataclasses import dataclass
from enum import Enum

import cv2
import numpy as np

from controller.utils.image import NumpyImage
from controller.utils.number import to_u32, to_u64

from .transport import Socket

MAGIC = b"BFMC"
VERSION = 1
MAX_LENGTH = 16 * 1024 * 1024
MAX_FRAME_SIZE = 3 * 1024 * 1024
MAX_VIDEO_FRAMES = 4
MAX_STATUS_TEXT = 256
MAX_IMAGE_DIMENSION = 4096


def encode_flags(
    speed_valid: bool,
    angle_valid: bool,
    control_active: bool,
    watchdog_active: bool,
) -> int:
    """Encode telemetry flags into the wire bitmask."""
    return (
        (0x01 if speed_valid else 0)
        | (0x02 if angle_valid else 0)
        | (0x04 if control_active else 0)
        | (0x08 if watchdog_active else 0)
    )


def decode_flags(flags: int) -> tuple[bool, bool, bool, bool]:
    """Decode the wire bitmask into telemetry flags."""
    return (
        bool(flags & 0x01),
        bool(flags & 0x02),
        bool(flags & 0x04),
        bool(flags & 0x08),
    )


class ProtocolError(ValueError):
    """Raised when received data is not a valid protocol message."""


class ProtocolVersionError(ProtocolError):
    """Raised when the protocol version is not supported."""

    def __init__(self, version: int) -> None:
        self.version = version
        super().__init__(
            f"unsupported protocol version {version}, expected {VERSION}"
        )


class MessageType(Enum):
    DRIVE     = 0x10
    TELEMETRY = 0x01
    VIDEO     = 0x02
    STATUS    = 0x03

class CameraID(Enum):
    FRONT = 0
    LEFT  = 1
    REAR  = 2
    RIGHT = 3

class FrameEncoding(Enum):
    JPEG = 0
    BGR8 = 1

# | HEADER | COMMON_BODY | MESSAGE_PAYLOAD |

@dataclass
class Header:
    magic: bytes
    version: int
    message_type: MessageType
    message_length: int

    def to_bytes(self) -> bytes:
        if not 12 <= self.message_length <= MAX_LENGTH:
            raise ValueError(
                f"LENGTH must be between 12 and {MAX_LENGTH}, "
                f"got {self.message_length}"
            )

        return struct.pack(
            "!4sBBI",
            self.magic,                 # MAGIC      4 bytes
            self.version,               # VERSION    1 byte
            self.message_type.value,    # TYPE       1 byte
            to_u32(self.message_length) # LENGTH     4 bytes
        )

    @staticmethod
    def from_bytes(data: bytes) -> Header:
        if len(data) != 10:
            raise ProtocolError("HEADER must be exactly 10 bytes")

        magic, version, type_, length = struct.unpack_from("!4sBBI", data, 0)

        if not 12 <= length <= MAX_LENGTH:
            raise ProtocolError(
                f"LENGTH must be between 12 and {MAX_LENGTH}, got {length}"
            )

        try:
            message_type = MessageType(type_)
        except ValueError as exc:
            raise ProtocolError(
                f"unknown message type 0x{type_:02x}"
            ) from exc

        return Header(
            magic,
            version,
            message_type,
            length
        )

@dataclass
class CommonBody:
    sequence_number: int
    timestamp_us: int

    def to_bytes(self) -> bytes:
        return struct.pack(
            "!IQ",
            to_u32(self.sequence_number),
            to_u64(self.timestamp_us)
        )

    @staticmethod
    def from_bytes(data: bytes) -> CommonBody:
        if len(data) != 12:
            raise ProtocolError("COMMON_BODY must be exactly 12 bytes")

        seq, ts = struct.unpack_from("!IQ", data, 0)

        return CommonBody(seq, ts)


@dataclass
class DriveMessage:
    speed: float
    angle: float

    def to_bytes(self) -> bytes:
        return struct.pack(
            "!ff",
            self.speed,
            self.angle
        )

    @staticmethod
    def from_bytes(data: bytes) -> DriveMessage:
        if len(data) != 8:
            raise ProtocolError("DRIVE payload must be exactly 8 bytes")

        speed, angle = struct.unpack_from("!ff", data, 0)

        return DriveMessage(speed, angle)


@dataclass
class TelemetryMessage:
    """Vehicle telemetry reported by the remote bridge.

    Attributes:
        speed: Vehicle speed in meters per second. Positive values mean
            forward and negative values mean reverse. This is a measured value
            when ``speed_valid`` is true. Otherwise it is the last applied
            speed command.
        angle: Steering angle in degrees. Positive values mean right and
            negative values mean left. This is a measured value when
            ``angle_valid`` is true. Otherwise it is the last applied steering
            command.
        speed_valid: True when ``speed`` is a recent simulator measurement.
            False when the bridge fell back to the last applied speed command.
        angle_valid: True when ``angle`` is a recent simulator measurement.
            False when the bridge fell back to the last applied steering
            command.
        control_active: True when a client is connected and its last valid
            DRIVE message arrived within the command timeout. This does not
            mean the vehicle is moving.
        watchdog_active: True when the command timeout expired and the bridge
            applied a stop. It clears when the next valid DRIVE message
            arrives.
    """

    speed: float
    angle: float
    speed_valid: bool
    angle_valid: bool
    control_active: bool
    watchdog_active: bool

    def to_bytes(self) -> bytes:
        flags = encode_flags(
            self.speed_valid,
            self.angle_valid,
            self.control_active,
            self.watchdog_active,
        )

        return struct.pack(
            "!ffB",
            self.speed,
            self.angle,
            flags
        )

    @staticmethod
    def from_bytes(data: bytes) -> TelemetryMessage:
        if len(data) != 9:
            raise ProtocolError("TELEMETRY payload must be exactly 9 bytes")

        speed, angle, flags = struct.unpack_from("!ffB", data, 0)
        speed_valid, angle_valid, control_active, watchdog_active = (
            decode_flags(flags)
        )

        return TelemetryMessage(
            speed,
            angle,
            speed_valid,
            angle_valid,
            control_active,
            watchdog_active
        )

@dataclass
class VideoFrame:
    camera_id: CameraID
    encoding: FrameEncoding
    width: int
    height: int
    frame_timestamp_us: int
    frame: bytes

    def __post_init__(self) -> None:
        if self.frame_size > MAX_FRAME_SIZE:
            raise ValueError(
                f"frame_size must be <= {MAX_FRAME_SIZE}, "
                f"got {self.frame_size}"
            )

        if not 0 < self.width <= MAX_IMAGE_DIMENSION:
            raise ValueError(
                f"width must be between 1 and {MAX_IMAGE_DIMENSION}, "
                f"got {self.width}"
            )

        if not 0 < self.height <= MAX_IMAGE_DIMENSION:
            raise ValueError(
                f"height must be between 1 and {MAX_IMAGE_DIMENSION}, "
                f"got {self.height}"
            )

    @property
    def frame_size(self) -> int:
        """Return the number of bytes in the frame."""
        return len(self.frame)

    def to_numpy(self) -> NumpyImage:
        """Return the frame as a BGR8 numpy array."""
        if self.encoding is FrameEncoding.JPEG:
            data = np.frombuffer(self.frame, dtype=np.uint8)
            image = cv2.imdecode(data, cv2.IMREAD_COLOR)

            if image is None:
                raise ValueError("could not decode JPEG frame")

            return image

        if self.encoding is FrameEncoding.BGR8:
            expected = self.width * self.height * 3

            if len(self.frame) != expected:
                raise ValueError(
                    f"BGR8 frame size must be {expected} bytes, "
                    f"got {len(self.frame)}"
                )

            data = np.frombuffer(self.frame, dtype=np.uint8)
            return data.reshape((self.height, self.width, 3))

        raise ValueError(
            f"unsupported frame encoding: {self.encoding}"
        )


@dataclass
class VideoMessage:
    speed: float
    angle: float
    speed_valid: bool
    angle_valid: bool
    control_active: bool
    watchdog_active: bool
    frames: list[VideoFrame]

    def __post_init__(self) -> None:
        if self.frame_count > MAX_VIDEO_FRAMES:
            raise ValueError(
                f"frame_count must be <= {MAX_VIDEO_FRAMES}, "
                f"got {self.frame_count}"
            )

    @property
    def frame_count(self) -> int:
        """Return the number of frames in the message."""
        return len(self.frames)

    def get_front(self) -> VideoFrame | None:
        """Return the front camera frame, or None if it is missing."""
        return self._get_frame(CameraID.FRONT)

    def get_right(self) -> VideoFrame | None:
        """Return the right camera frame, or None if it is missing."""
        return self._get_frame(CameraID.RIGHT)

    def get_left(self) -> VideoFrame | None:
        """Return the left camera frame, or None if it is missing."""
        return self._get_frame(CameraID.LEFT)

    def get_back(self) -> VideoFrame | None:
        """Return the back camera frame, or None if it is missing."""
        return self._get_frame(CameraID.REAR)

    def _get_frame(self, camera_id: CameraID) -> VideoFrame | None:
        for frame in self.frames:
            if frame.camera_id is camera_id:
                return frame

        return None

    def to_bytes(self) -> bytes:
        flags = encode_flags(
            self.speed_valid,
            self.angle_valid,
            self.control_active,
            self.watchdog_active,
        )

        payload = struct.pack(
            "!ffBB",
            self.speed,
            self.angle,
            flags,
            len(self.frames)
        )

        for f in self.frames:
            frame_data = struct.pack(
                "!BBHHQI",
                f.camera_id.value,
                f.encoding.value,
                f.width,
                f.height,
                f.frame_timestamp_us,
                len(f.frame)
            )

            payload += frame_data + f.frame

        return payload

    @staticmethod
    def from_bytes(data: bytes) -> VideoMessage:
        if len(data) < 10:
            raise ProtocolError("VIDEO payload requires at least 10 bytes")

        speed, angle, flags, frame_count = struct.unpack_from(
            "!ffBB", data, 0
        )

        if frame_count > MAX_VIDEO_FRAMES:
            raise ProtocolError(
                f"frame_count must be <= {MAX_VIDEO_FRAMES}, "
                f"got {frame_count}"
            )

        speed_valid, angle_valid, control_active, watchdog_active = (
            decode_flags(flags)
        )

        offset = 10
        frames = []

        for _ in range(frame_count):
            if offset + 18 > len(data):
                raise ProtocolError("truncated VIDEO frame header")

            (
                camera_id,
                encoding,
                width,
                height,
                frame_timestamp_us,
                frame_size,
            ) = struct.unpack_from("!BBHHQI", data, offset)
            offset += 18

            if frame_size > MAX_FRAME_SIZE:
                raise ProtocolError(
                    f"frame_size must be <= {MAX_FRAME_SIZE}, "
                    f"got {frame_size}"
                )

            if offset + frame_size > len(data):
                raise ProtocolError("truncated VIDEO frame data")

            frame = data[offset:offset + frame_size]
            offset += frame_size

            try:
                video_frame = VideoFrame(
                    CameraID(camera_id),
                    FrameEncoding(encoding),
                    width,
                    height,
                    frame_timestamp_us,
                    frame
                )
            except ValueError as exc:
                raise ProtocolError(str(exc)) from exc

            frames.append(video_frame)

        if offset != len(data):
            raise ProtocolError(
                f"VIDEO payload has {len(data) - offset} trailing bytes"
            )

        return VideoMessage(
            speed,
            angle,
            speed_valid,
            angle_valid,
            control_active,
            watchdog_active,
            frames
        )


class StatusLevel(Enum):
    INFO  = 0
    WARN  = 1
    ERROR = 2

class StatusCode(Enum):
    CLIENT_CONNECTED       = 0x0001
    COMMAND_CLAMPED        = 0x0002
    COMMAND_INVALID        = 0x0003
    WATCHDOG_STOP          = 0x0004
    VERSION_MISMATCH       = 0x0005
    CAMERA_FRAME_DROPPED   = 0x0006
    INTERNAL_ERROR         = 0x0007
    SECOND_CLIENT_REJECTED = 0x0008

@dataclass
class StatusMessage:
    level: StatusLevel
    code: StatusCode
    text: str

    @property
    def text_length(self) -> int:
        """Return the length of the UTF-8 encoded text in bytes."""
        return len(self.text.encode("utf-8"))

    def to_bytes(self) -> bytes:
        text = self.text.encode("utf-8")

        if len(text) > MAX_STATUS_TEXT:
            raise ValueError(
                f"STATUS text must be <= {MAX_STATUS_TEXT} bytes, "
                f"got {len(text)}"
            )

        return struct.pack(
            "!BHH",
            self.level.value,
            self.code.value,
            len(text)
        ) + text

    @staticmethod
    def from_bytes(data: bytes) -> StatusMessage:
        if len(data) < 5:
            raise ProtocolError("STATUS payload requires at least 5 bytes")

        level, code, length = struct.unpack_from("!BHH", data, 0)

        if length > MAX_STATUS_TEXT:
            raise ProtocolError(
                f"STATUS text must be <= {MAX_STATUS_TEXT} bytes, "
                f"got {length}"
            )

        if len(data) != 5 + length:
            raise ProtocolError(
                f"STATUS payload length {len(data)} does not match "
                f"text length {length}"
            )

        text = data[5:5 + length]

        try:
            decoded = text.decode("utf-8")
        except UnicodeDecodeError as exc:
            raise ProtocolError("STATUS text is not valid UTF-8") from exc

        try:
            status_level = StatusLevel(level)
            status_code = StatusCode(code)
        except ValueError as exc:
            raise ProtocolError(f"unknown STATUS field: {exc}") from exc

        return StatusMessage(
            status_level,
            status_code,
            decoded
        )

MessagePayload = DriveMessage | TelemetryMessage | VideoMessage | StatusMessage


@dataclass
class Message:
    """One complete protocol message."""

    header: Header
    common_body: CommonBody
    payload: MessagePayload

    @property
    def message_type(self) -> MessageType:
        """Return the message type from the header."""
        return self.header.message_type

    @property
    def sequence_number(self) -> int:
        """Return the sender sequence number."""
        return self.common_body.sequence_number

    @property
    def timestamp_us(self) -> int:
        """Return the sender timestamp in microseconds."""
        return self.common_body.timestamp_us

class Protocol:
    """Build and parse BFMC protocol messages."""

    def __init__(self) -> None:
        self._seq_number = 0

    def reset(self) -> None:
        """Reset the outgoing sequence number for a new connection."""
        self._seq_number = 0

    def _next_sequence_number(self) -> int:
        sequence_number = self._seq_number
        self._seq_number = (self._seq_number + 1) & 0xFFFFFFFF
        return sequence_number

    def encode(
        self,
        message: MessagePayload,
        timestamp_us: int | None = None,
    ) -> bytes:
        """Encode one payload message into a complete protocol message."""
        message_type = self._message_type_for(message)

        if timestamp_us is None:
            timestamp_us = time.time_ns() // 1000

        payload = message.to_bytes()
        common_body = CommonBody(
            self._next_sequence_number(),
            timestamp_us
        ).to_bytes()

        header = Header(
            MAGIC,
            VERSION,
            message_type,
            len(common_body) + len(payload)
        )

        return header.to_bytes() + common_body + payload

    def encode_drive(self, speed: float, angle: float) -> bytes:
        """Encode a DRIVE command."""
        return self.encode(DriveMessage(speed, angle))

    @staticmethod
    def _message_type_for(message: MessagePayload) -> MessageType:
        if isinstance(message, DriveMessage):
            return MessageType.DRIVE

        if isinstance(message, TelemetryMessage):
            return MessageType.TELEMETRY

        if isinstance(message, VideoMessage):
            return MessageType.VIDEO

        if isinstance(message, StatusMessage):
            return MessageType.STATUS

        raise TypeError("message must be a supported message payload")

    @staticmethod
    def _validate_header(header: Header) -> None:
        if header.magic != MAGIC:
            raise ProtocolError(
                f"bad magic {header.magic!r}, expected {MAGIC!r}"
            )

        if header.version != VERSION:
            raise ProtocolVersionError(header.version)

    @staticmethod
    def _parse_payload(
        message_type: MessageType,
        payload: bytes,
    ) -> MessagePayload:
        if message_type is MessageType.DRIVE:
            return DriveMessage.from_bytes(payload)

        if message_type is MessageType.TELEMETRY:
            return TelemetryMessage.from_bytes(payload)

        if message_type is MessageType.VIDEO:
            return VideoMessage.from_bytes(payload)

        if message_type is MessageType.STATUS:
            return StatusMessage.from_bytes(payload)

        raise ProtocolError(f"unsupported message type {message_type}")

    @staticmethod
    def _from_parts(header: Header, body: bytes) -> Message:
        if len(body) != header.message_length:
            raise ProtocolError(
                f"body length {len(body)} does not match header length "
                f"{header.message_length}"
            )

        try:
            common_body = CommonBody.from_bytes(body[:12])
            payload = Protocol._parse_payload(header.message_type, body[12:])
        except ProtocolError:
            raise
        except ValueError as exc:
            raise ProtocolError(str(exc)) from exc

        return Message(header, common_body, payload)

    @staticmethod
    def parse_message(data: bytes) -> Message:
        """Parse one complete message from bytes."""
        if len(data) < 10:
            raise ProtocolError("message must contain a 10-byte header")

        header = Header.from_bytes(data[:10])
        Protocol._validate_header(header)

        expected_length = 10 + header.message_length
        if len(data) != expected_length:
            raise ProtocolError(
                f"message length {len(data)} does not match expected "
                f"length {expected_length}"
            )

        return Protocol._from_parts(header, data[10:])

    @staticmethod
    def read_message(sock: Socket) -> Message:
        """Read and parse one message from a socket."""
        header = Header.from_bytes(sock.recv_exact(10))
        Protocol._validate_header(header)

        body = sock.recv_exact(header.message_length)
        return Protocol._from_parts(header, body)
