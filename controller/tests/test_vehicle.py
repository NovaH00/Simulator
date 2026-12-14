import queue
import threading
import time
import unittest

from controller.autonomy import Vehicle
from controller.network import (
    CameraID,
    DriveMessage,
    FrameEncoding,
    Message,
    MessageType,
    StatusCode,
    StatusLevel,
    StatusMessage,
    TelemetryMessage,
    VideoFrame,
    VideoMessage,
)
from controller.network.protocol import CommonBody, Header


def _message(payload) -> Message:
    if isinstance(payload, TelemetryMessage):
        message_type = MessageType.TELEMETRY
    elif isinstance(payload, VideoMessage):
        message_type = MessageType.VIDEO
    elif isinstance(payload, StatusMessage):
        message_type = MessageType.STATUS
    else:
        message_type = MessageType.DRIVE

    return Message(
        Header(b"BFMC", 1, message_type, 0),
        CommonBody(0, 0),
        payload,
    )


class FakeClient:
    def __init__(self) -> None:
        self.connected = False
        self.closed = False
        self.sent: list[DriveMessage] = []
        self.sent_event = threading.Event()
        self._messages: queue.Queue[Message] = queue.Queue()
        self._closed = threading.Event()

    def connect(self) -> None:
        self.connected = True
        self.closed = False
        self._closed.clear()

    def close(self) -> None:
        self.connected = False
        self.closed = True
        self._closed.set()

    def send(self, message: DriveMessage) -> None:
        if not self.connected:
            raise RuntimeError("client is not connected")

        self.sent.append(message)
        self.sent_event.set()

    def receive(self) -> Message:
        while not self._closed.is_set():
            try:
                return self._messages.get(timeout=0.05)
            except queue.Empty:
                continue

        raise RuntimeError("client is not connected")

    def push(self, payload) -> None:
        self._messages.put(_message(payload))


def _wait_for(predicate, timeout: float = 1.0) -> bool:
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)

    return False


class VehicleTest(unittest.TestCase):
    def make_vehicle(self, client: FakeClient, rate_hz: float = 50.0) -> Vehicle:
        return Vehicle(
            rate_hz=rate_hz,
            client_factory=lambda _host, _port: client,
        )

    def test_start_sends_initial_stop_and_latest_command(self) -> None:
        client = FakeClient()
        vehicle = self.make_vehicle(client)
        self.addCleanup(vehicle.close)

        vehicle.connect()
        vehicle.start()

        self.assertTrue(client.sent_event.wait(1.0))
        self.assertEqual(client.sent[0], DriveMessage(0.0, 0.0))

        client.sent_event.clear()
        vehicle.drive(1.0, -45.0)

        self.assertTrue(client.sent_event.wait(1.0))
        self.assertTrue(
            any(
                message.speed == 0.5 and message.angle == -30.0
                for message in client.sent
            )
        )

    def test_drive_rejects_non_finite_values(self) -> None:
        client = FakeClient()
        vehicle = self.make_vehicle(client)
        self.addCleanup(vehicle.close)
        vehicle.connect()

        with self.assertRaises(ValueError):
            vehicle.drive(float("nan"), 0.0)

        with self.assertRaises(ValueError):
            vehicle.drive(0.0, float("inf"))

    def test_drive_before_connect_raises(self) -> None:
        client = FakeClient()
        vehicle = self.make_vehicle(client)

        with self.assertRaises(RuntimeError):
            vehicle.drive(0.1, 0.0)

    def test_telemetry_is_cached(self) -> None:
        client = FakeClient()
        vehicle = self.make_vehicle(client)
        self.addCleanup(vehicle.close)
        vehicle.connect()
        vehicle.start()

        telemetry = TelemetryMessage(0.1, 10.0, True, True, True, False)
        client.push(telemetry)

        self.assertTrue(_wait_for(lambda: vehicle.telemetry is not None))
        self.assertEqual(vehicle.telemetry, telemetry)

    def test_video_and_status_are_queued(self) -> None:
        client = FakeClient()
        vehicle = self.make_vehicle(client)
        self.addCleanup(vehicle.close)
        vehicle.connect()
        vehicle.start()

        frame = VideoFrame(
            CameraID.FRONT,
            FrameEncoding.BGR8,
            1,
            1,
            0,
            b"\x00\x00\x00",
        )
        video = VideoMessage(0.1, 0.0, True, True, True, False, [frame])
        status = StatusMessage(
            StatusLevel.INFO,
            StatusCode.CLIENT_CONNECTED,
            "ok",
        )

        client.push(video)
        client.push(status)

        received_video = None

        def got_video() -> bool:
            nonlocal received_video
            received_video = vehicle.get_video()
            return received_video is not None

        received_status = None

        def got_status() -> bool:
            nonlocal received_status
            received_status = vehicle.get_status()
            return received_status is not None

        self.assertTrue(_wait_for(got_video))
        self.assertTrue(_wait_for(got_status))
        self.assertEqual(received_video, video)
        self.assertEqual(received_status, status)

    def test_close_sends_final_stop_and_closes(self) -> None:
        client = FakeClient()
        vehicle = self.make_vehicle(client)
        vehicle.connect()
        vehicle.start()
        vehicle.drive(0.1, 5.0)

        self.assertTrue(
            _wait_for(
                lambda: any(
                    message.speed == 0.1 for message in client.sent
                )
            )
        )

        vehicle.close()
        vehicle.close()

        self.assertTrue(client.closed)
        self.assertFalse(vehicle.connected)
        self.assertFalse(vehicle.running)
        self.assertEqual(client.sent[-1], DriveMessage(0.0, 0.0))

    def test_context_manager_connects_and_closes(self) -> None:
        client = FakeClient()
        vehicle = self.make_vehicle(client)

        with vehicle:
            self.assertTrue(vehicle.connected)
            self.assertTrue(vehicle.running)

        self.assertFalse(vehicle.connected)
        self.assertFalse(vehicle.running)

    def test_start_twice_raises(self) -> None:
        client = FakeClient()
        vehicle = self.make_vehicle(client)
        self.addCleanup(vehicle.close)
        vehicle.connect()
        vehicle.start()

        with self.assertRaises(RuntimeError):
            vehicle.start()


if __name__ == "__main__":
    unittest.main()
