from collections.abc import Callable
from types import TracebackType
from typing import Self

from .protocol import (
    DriveMessage,
    Message,
    MessagePayload,
    Protocol,
    ProtocolError,
)
from .transport import Socket

SocketFactory = Callable[[str, int], Socket]


class Client:
    """Remote control client for the BFMC simulator bridge."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 22222,
        *,
        socket_factory: SocketFactory = Socket,
    ) -> None:
        self._host = host
        self._port = port
        self._socket_factory = socket_factory
        self._socket: Socket | None = None
        self._protocol = Protocol()

    @property
    def host(self) -> str:
        """Return the bridge host."""
        return self._host

    @property
    def port(self) -> int:
        """Return the bridge port."""
        return self._port

    @property
    def connected(self) -> bool:
        """Return True when the client has an open socket."""
        return self._socket is not None

    def connect(self) -> None:
        """Open a connection to the bridge."""
        if self._socket is not None:
            raise RuntimeError("client is already connected")

        self._socket = self._socket_factory(self._host, self._port)
        self._protocol.reset()

    def reconnect(self) -> None:
        """Close the current connection and open a new one."""
        self.close()
        self.connect()

    def close(self) -> None:
        """Close the connection. This method is safe to call twice."""
        socket = self._socket
        self._socket = None

        if socket is not None:
            socket.close()

    def send(self, message: MessagePayload) -> None:
        """Encode and send one protocol message."""
        socket = self._require_socket()
        data = self._protocol.encode(message)

        try:
            socket.send_all(data)
        except ConnectionError:
            self.close()
            raise

    def send_drive(self, speed: float, angle: float) -> None:
        """Send one DRIVE command."""
        self.send(DriveMessage(speed, angle))

    def receive(self) -> Message:
        """Read and parse one protocol message."""
        socket = self._require_socket()

        try:
            return self._protocol.read_message(socket)
        except ProtocolError:
            self.close()
            raise
        except ConnectionError:
            self.close()
            raise

    def _require_socket(self) -> Socket:
        if self._socket is None:
            raise RuntimeError("client is not connected")
        return self._socket

    def __enter__(self) -> Self:
        self.connect()
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc: BaseException | None,
        _traceback: TracebackType | None,
    ) -> None:
        self.close()
