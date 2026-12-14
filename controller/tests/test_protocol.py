import unittest

from controller.network import (
    CameraID,
    DriveMessage,
    FrameEncoding,
    MessageType,
    Protocol,
    ProtocolError,
    ProtocolVersionError,
    StatusCode,
    StatusLevel,
    StatusMessage,
    TelemetryMessage,
    VideoFrame,
    VideoMessage,
)


class FakeSocket:
    def __init__(self, data: bytes) -> None:
        self._data = data

    def recv_exact(self, size: int) -> bytes:
        if size > len(self._data):
            raise ConnectionError("connection closed")

        data = self._data[:size]
        self._data = self._data[size:]
        return data


class ProtocolTests(unittest.TestCase):
    def setUp(self) -> None:
        self.protocol = Protocol()

    def assert_close(self, first: float, second: float) -> None:
        self.assertAlmostEqual(first, second, places=5)

    def test_drive_round_trip(self) -> None:
        wire = self.protocol.encode_drive(0.25, 10.0)
        message = Protocol.parse_message(wire)

        self.assertEqual(message.message_type, MessageType.DRIVE)
        self.assertEqual(message.sequence_number, 0)
        self.assertGreater(message.timestamp_us, 0)
        self.assertIsInstance(message.payload, DriveMessage)
        self.assert_close(message.payload.speed, 0.25)
        self.assert_close(message.payload.angle, 10.0)

    def test_telemetry_round_trip(self) -> None:
        telemetry = TelemetryMessage(0.1, -5.0, True, True, True, False)
        message = Protocol.parse_message(self.protocol.encode(telemetry))

        self.assertEqual(message.message_type, MessageType.TELEMETRY)
        self.assertEqual(message.sequence_number, 0)
        self.assertIsInstance(message.payload, TelemetryMessage)
        self.assert_close(message.payload.speed, telemetry.speed)
        self.assert_close(message.payload.angle, telemetry.angle)
        self.assertEqual(
            (
                message.payload.speed_valid,
                message.payload.angle_valid,
                message.payload.control_active,
                message.payload.watchdog_active,
            ),
            (True, True, True, False),
        )

    def test_video_round_trip(self) -> None:
        frames = [
            VideoFrame(
                CameraID.FRONT,
                FrameEncoding.JPEG,
                640,
                480,
                123456789,
                b"jpegdata",
            ),
            VideoFrame(
                CameraID.LEFT,
                FrameEncoding.BGR8,
                2,
                2,
                123456790,
                b"\x00\x01\x02" * 4,
            ),
        ]

        video = VideoMessage(
            0.2,
            10.0,
            True,
            True,
            True,
            False,
            frames,
        )

        self.assertEqual(frames[0].frame_size, 8)
        self.assertEqual(frames[1].frame_size, 12)
        self.assertEqual(video.frame_count, 2)

        message = Protocol.parse_message(self.protocol.encode(video))

        self.assertEqual(message.message_type, MessageType.VIDEO)
        self.assertEqual(message.sequence_number, 0)
        self.assertIsInstance(message.payload, VideoMessage)
        self.assertEqual(message.payload.frame_count, 2)
        self.assertEqual(message.payload.frames[0].frame_size, 8)
        self.assert_close(message.payload.speed, video.speed)

    def test_video_frame_getters(self) -> None:
        front = VideoFrame(
            CameraID.FRONT, FrameEncoding.JPEG, 1, 1, 1, b"front"
        )
        right = VideoFrame(
            CameraID.RIGHT, FrameEncoding.JPEG, 1, 1, 2, b"right"
        )
        left = VideoFrame(
            CameraID.LEFT, FrameEncoding.JPEG, 1, 1, 3, b"left"
        )
        back = VideoFrame(
            CameraID.REAR, FrameEncoding.JPEG, 1, 1, 4, b"back"
        )

        video = VideoMessage(
            0.0,
            0.0,
            True,
            True,
            True,
            False,
            [front, right, left, back],
        )

        self.assertIs(video.get_front(), front)
        self.assertIs(video.get_right(), right)
        self.assertIs(video.get_left(), left)
        self.assertIs(video.get_back(), back)

        empty = VideoMessage(0.0, 0.0, True, True, True, False, [])
        self.assertIsNone(empty.get_front())
        self.assertIsNone(empty.get_right())
        self.assertIsNone(empty.get_left())
        self.assertIsNone(empty.get_back())

    def test_status_round_trip(self) -> None:
        status = StatusMessage(
            StatusLevel.WARN,
            StatusCode.WATCHDOG_STOP,
            "timeout - stopped",
        )

        self.assertEqual(status.text_length, len(status.text.encode("utf-8")))

        message = Protocol.parse_message(self.protocol.encode(status))

        self.assertEqual(message.message_type, MessageType.STATUS)
        self.assertEqual(message.sequence_number, 0)
        self.assertIsInstance(message.payload, StatusMessage)
        self.assertEqual(message.payload, status)
        self.assertEqual(message.payload.text_length, status.text_length)

    def test_explicit_timestamp(self) -> None:
        message = Protocol.parse_message(
            self.protocol.encode(DriveMessage(1.0, 2.0), timestamp_us=42)
        )

        self.assertEqual(message.sequence_number, 0)
        self.assertEqual(message.timestamp_us, 42)

    def test_sequence_wrap_and_reset(self) -> None:
        self.protocol._seq_number = 0xFFFFFFFF

        first = Protocol.parse_message(self.protocol.encode_drive(0.0, 0.0))
        second = Protocol.parse_message(self.protocol.encode_drive(0.0, 0.0))

        self.assertEqual(first.sequence_number, 0xFFFFFFFF)
        self.assertEqual(second.sequence_number, 0)

        self.protocol.reset()

        reset = Protocol.parse_message(self.protocol.encode_drive(0.0, 0.0))
        self.assertEqual(reset.sequence_number, 0)

    def test_read_message(self) -> None:
        telemetry = TelemetryMessage(0.1, -5.0, True, True, True, False)
        wire = self.protocol.encode(telemetry)

        message = Protocol.read_message(FakeSocket(wire))

        self.assertIsInstance(message.payload, TelemetryMessage)
        self.assert_close(message.payload.speed, telemetry.speed)

    def test_bad_magic(self) -> None:
        wire = bytearray(self.protocol.encode_drive(0.0, 0.0))
        wire[0:4] = b"NOPE"

        with self.assertRaises(ProtocolError):
            Protocol.parse_message(bytes(wire))

    def test_bad_version(self) -> None:
        wire = bytearray(self.protocol.encode_drive(0.0, 0.0))
        wire[4] = 2

        with self.assertRaises(ProtocolVersionError) as context:
            Protocol.parse_message(bytes(wire))

        self.assertEqual(context.exception.version, 2)
        self.assertIsInstance(context.exception, ProtocolError)

    def test_bad_length(self) -> None:
        wire = bytearray(self.protocol.encode_drive(0.0, 0.0))
        wire[6:10] = (11).to_bytes(4, "big")

        with self.assertRaises(ProtocolError):
            Protocol.parse_message(bytes(wire))

    def test_truncated_message(self) -> None:
        wire = self.protocol.encode_drive(0.0, 0.0)

        with self.assertRaises(ProtocolError):
            Protocol.parse_message(wire[:-1])

    def test_extra_bytes(self) -> None:
        wire = self.protocol.encode_drive(0.0, 0.0)

        with self.assertRaises(ProtocolError):
            Protocol.parse_message(wire + b"x")

    def test_unknown_message_type(self) -> None:
        wire = bytearray(self.protocol.encode_drive(0.0, 0.0))
        wire[5] = 0x7F

        with self.assertRaises(ProtocolError):
            Protocol.parse_message(bytes(wire))

    def test_bad_telemetry_payload_length(self) -> None:
        with self.assertRaises(ProtocolError):
            TelemetryMessage.from_bytes(b"\x00" * 8)

    def test_bad_status_code(self) -> None:
        status = StatusMessage(
            StatusLevel.INFO,
            StatusCode.CLIENT_CONNECTED,
            "ok",
        )
        wire = bytearray(self.protocol.encode(status))
        wire[23:25] = (0xFFFF).to_bytes(2, "big")

        with self.assertRaises(ProtocolError):
            Protocol.parse_message(bytes(wire))

    def test_wrong_local_message_type(self) -> None:
        with self.assertRaises(TypeError):
            self.protocol.encode("not a message")  # type: ignore[arg-type]


if __name__ == "__main__":
    unittest.main()
