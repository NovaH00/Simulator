import unittest

from controller.network import (
    Client,
    DriveMessage,
    Protocol,
    ProtocolError,
    TelemetryMessage,
)


class FakeSocket:
    def __init__(self, incoming: bytes = b"") -> None:
        self._incoming = bytearray(incoming)
        self.sent: list[bytes] = []
        self.closed = False
        self.fail_send = False

    def send_all(self, data: bytes) -> None:
        if self.fail_send:
            raise ConnectionError("send failed")
        self.sent.append(data)

    def recv_exact(self, size: int) -> bytes:
        if size > len(self._incoming):
            raise ConnectionError("connection closed")

        data = bytes(self._incoming[:size])
        del self._incoming[:size]
        return data

    def close(self) -> None:
        self.closed = True


class FakeFactory:
    def __init__(self, *sockets: FakeSocket) -> None:
        self._sockets = list(sockets)
        self.calls: list[tuple[str, int]] = []

    def __call__(self, host: str, port: int) -> FakeSocket:
        self.calls.append((host, port))
        return self._sockets.pop(0)


class ClientTests(unittest.TestCase):
    def test_connect_and_close(self) -> None:
        socket = FakeSocket()
        factory = FakeFactory(socket)
        client = Client("example", 1234, socket_factory=factory)

        self.assertFalse(client.connected)

        client.connect()

        self.assertTrue(client.connected)
        self.assertEqual(factory.calls, [("example", 1234)])

        with self.assertRaises(RuntimeError):
            client.connect()

        client.close()

        self.assertTrue(socket.closed)
        self.assertFalse(client.connected)

        client.close()

    def test_context_manager(self) -> None:
        socket = FakeSocket()
        client = Client(socket_factory=FakeFactory(socket))

        with client as active:
            self.assertIs(active, client)
            self.assertTrue(client.connected)

        self.assertTrue(socket.closed)
        self.assertFalse(client.connected)

    def test_send_drive_message(self) -> None:
        socket = FakeSocket()
        client = Client(socket_factory=FakeFactory(socket))
        client.connect()

        client.send(DriveMessage(0.2, 10.0))

        self.assertEqual(len(socket.sent), 1)
        message = Protocol.parse_message(socket.sent[0])
        self.assertAlmostEqual(message.payload.speed, 0.2, places=5)
        self.assertAlmostEqual(message.payload.angle, 10.0, places=5)

    def test_send_typed_message(self) -> None:
        socket = FakeSocket()
        client = Client(socket_factory=FakeFactory(socket))
        client.connect()

        telemetry = TelemetryMessage(0.1, -5.0, True, True, True, False)
        client.send(telemetry)

        message = Protocol.parse_message(socket.sent[0])
        self.assertIsInstance(message.payload, TelemetryMessage)

    def test_receive(self) -> None:
        telemetry = TelemetryMessage(0.1, -5.0, True, True, True, False)
        wire = Protocol().encode(telemetry)
        socket = FakeSocket(wire)
        client = Client(socket_factory=FakeFactory(socket))
        client.connect()

        message = client.receive()

        self.assertIsInstance(message.payload, TelemetryMessage)
        self.assertAlmostEqual(message.payload.speed, telemetry.speed, places=5)

    def test_receive_protocol_error_closes(self) -> None:
        wire = bytearray(Protocol().encode_drive(0.0, 0.0))
        wire[0:4] = b"NOPE"

        socket = FakeSocket(bytes(wire))
        client = Client(socket_factory=FakeFactory(socket))
        client.connect()

        with self.assertRaises(ProtocolError):
            client.receive()

        self.assertTrue(socket.closed)
        self.assertFalse(client.connected)

    def test_receive_connection_error_closes(self) -> None:
        socket = FakeSocket(b"")
        client = Client(socket_factory=FakeFactory(socket))
        client.connect()

        with self.assertRaises(ConnectionError):
            client.receive()

        self.assertTrue(socket.closed)
        self.assertFalse(client.connected)

    def test_send_connection_error_closes(self) -> None:
        socket = FakeSocket()
        socket.fail_send = True
        client = Client(socket_factory=FakeFactory(socket))
        client.connect()

        with self.assertRaises(ConnectionError):
            client.send(DriveMessage(0.1, 0.0))

        self.assertTrue(socket.closed)
        self.assertFalse(client.connected)

    def test_reconnect_resets_sequence(self) -> None:
        first = FakeSocket()
        second = FakeSocket()
        client = Client(socket_factory=FakeFactory(first, second))

        client.connect()
        client.send(DriveMessage(0.0, 0.0))
        client.reconnect()
        client.send(DriveMessage(0.0, 0.0))

        first_message = Protocol.parse_message(first.sent[0])
        second_message = Protocol.parse_message(second.sent[0])

        self.assertEqual(first_message.sequence_number, 0)
        self.assertEqual(second_message.sequence_number, 0)

    def test_send_without_connect(self) -> None:
        client = Client(socket_factory=FakeFactory())

        with self.assertRaises(RuntimeError):
            client.send(DriveMessage(0.0, 0.0))

        with self.assertRaises(RuntimeError):
            client.receive()


if __name__ == "__main__":
    unittest.main()
