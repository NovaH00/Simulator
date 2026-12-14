import math
import queue
import threading
import time
from collections.abc import Callable
from types import TracebackType
from typing import Self

from controller.network import (
    Client,
    DriveMessage,
    ProtocolError,
    StatusMessage,
    TelemetryMessage,
    VideoMessage,
)

type ClientFactory = Callable[[str, int], Client]

MAX_SPEED = 0.5
MAX_ANGLE = 30.0
MIN_RATE_HZ = 4.0
MAX_RATE_HZ = 50.0
DEFAULT_RATE_HZ = 20.0


def _put_latest[T](target: queue.Queue[T], item: T) -> None:
    """Store one item, dropping the oldest item when the queue is full."""
    try:
        target.put_nowait(item)
    except queue.Full:
        try:
            target.get_nowait()
        except queue.Empty:
            pass

        try:
            target.put_nowait(item)
        except queue.Full:
            pass


def _drain[T](target: queue.Queue[T]) -> None:
    """Remove all items from a queue."""
    while True:
        try:
            target.get_nowait()
        except queue.Empty:
            return


class Vehicle:
    """High-level connection to the simulated vehicle.

    The vehicle owns the connection, the command heartbeat, and the incoming
    telemetry, video, and status streams. ``drive`` only stores the latest
    command. A background thread sends it at a fixed rate, so slow perception
    code cannot starve the bridge command watchdog.

    Values passed to ``drive`` are clamped to the protocol limits. Non-finite
    values are rejected.

    Args:
        host: Bridge host name or address.
        port: Bridge TCP port.
        rate_hz: Command send rate in hertz. The safe range is 4 to 50.
        client_factory: Factory used to create the network client. Inject a
            fake client in tests.

    Example:
        >>> with Vehicle() as vehicle:
        ...     vehicle.drive(0.1, 0.0)
        ...     message = vehicle.get_video()
    """

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 22222,
        *,
        rate_hz: float = DEFAULT_RATE_HZ,
        client_factory: ClientFactory = Client,
    ) -> None:
        if not MIN_RATE_HZ <= rate_hz <= MAX_RATE_HZ:
            raise ValueError(
                f"rate_hz must be between {MIN_RATE_HZ} and "
                f"{MAX_RATE_HZ}, got {rate_hz}"
            )

        self._host = host
        self._port = port
        self._rate_hz = float(rate_hz)
        self._client_factory = client_factory

        self._client: Client | None = None
        self._command = DriveMessage(0.0, 0.0)
        self._command_lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._lifecycle_lock = threading.Lock()

        self._telemetry: TelemetryMessage | None = None
        self._last_error: Exception | None = None
        self._video_queue: queue.Queue[VideoMessage] = queue.Queue(maxsize=1)
        self._status_queue: queue.Queue[StatusMessage] = queue.Queue(
            maxsize=100
        )

        self._stop_event = threading.Event()
        self._stop_event.set()
        self._sender_thread: threading.Thread | None = None
        self._receiver_thread: threading.Thread | None = None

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
        """Return True while the network client has an open socket."""
        client = self._client
        return client is not None and client.connected

    @property
    def running(self) -> bool:
        """Return True while the command sender thread is running."""
        sender = self._sender_thread
        return sender is not None and sender.is_alive()

    @property
    def telemetry(self) -> TelemetryMessage | None:
        """Return the latest telemetry message, or None."""
        with self._state_lock:
            return self._telemetry

    @property
    def last_error(self) -> Exception | None:
        """Return the last background error, or None."""
        with self._state_lock:
            return self._last_error

    def connect(self) -> None:
        """Open the bridge connection without starting the send threads."""
        with self._lifecycle_lock:
            if self._client is not None:
                raise RuntimeError("vehicle is already connected")

            client = self._client_factory(self._host, self._port)

            try:
                client.connect()
            except Exception:
                try:
                    client.close()
                except OSError:
                    pass
                raise

            self._client = client
            self._stop_event.clear()

            with self._command_lock:
                self._command = DriveMessage(0.0, 0.0)

            with self._state_lock:
                self._telemetry = None
                self._last_error = None

            _drain(self._video_queue)
            _drain(self._status_queue)

    def start(self) -> None:
        """Start the command sender and incoming message threads."""
        with self._lifecycle_lock:
            if not self.connected:
                raise RuntimeError("vehicle is not connected")

            if (
                self._sender_thread is not None
                and self._sender_thread.is_alive()
            ):
                    raise RuntimeError("vehicle is already running")

            if (
                self._receiver_thread is not None
                and self._receiver_thread.is_alive()
            ):
                    raise RuntimeError("vehicle is already running")

            self._stop_event.clear()

            self._sender_thread = threading.Thread(
                target=self._send_loop,
                name="vehicle-sender",
                daemon=True,
            )
            self._receiver_thread = threading.Thread(
                target=self._receive_loop,
                name="vehicle-receiver",
                daemon=True,
            )

            self._sender_thread.start()
            self._receiver_thread.start()

    def drive(self, speed: float, angle: float) -> None:
        """Set the latest speed and steering command.

        Args:
            speed: Speed in metres per second. Positive is forward.
            angle: Steering angle in degrees. Positive is right.

        Raises:
            ValueError: If either value is not finite.
            RuntimeError: If the vehicle is not connected or is closed.
        """
        if not math.isfinite(speed):
            raise ValueError("speed must be finite")

        if not math.isfinite(angle):
            raise ValueError("angle must be finite")

        if not self.connected:
            raise RuntimeError("vehicle is not connected")

        speed = max(-MAX_SPEED, min(MAX_SPEED, float(speed)))
        angle = max(-MAX_ANGLE, min(MAX_ANGLE, float(angle)))

        with self._command_lock:
            if self._stop_event.is_set():
                raise RuntimeError("vehicle is closed")

            self._command = DriveMessage(speed, angle)

    def stop(self) -> None:
        """Set the latest command to zero speed and zero steering."""
        self.drive(0.0, 0.0)

    def get_video(self) -> VideoMessage | None:
        """Return the latest unread video message, or None."""
        try:
            return self._video_queue.get_nowait()
        except queue.Empty:
            return None

    def get_status(self) -> StatusMessage | None:
        """Return the oldest unread status message, or None."""
        try:
            return self._status_queue.get_nowait()
        except queue.Empty:
            return None

    def close(self) -> None:
        """Stop the threads, send a final stop, and close the connection."""
        with self._lifecycle_lock:
            client = self._client

            if client is None:
                return

            self._client = None
            self._stop_event.set()

            with self._command_lock:
                self._command = DriveMessage(0.0, 0.0)

            sender = self._sender_thread
            receiver = self._receiver_thread
            self._sender_thread = None
            self._receiver_thread = None

            if sender is not None and sender is not threading.current_thread():
                sender.join(timeout=2.0)

            sender_stopped = sender is None or not sender.is_alive()

            if sender_stopped and client.connected:
                try:
                    with self._send_lock:
                        client.send(DriveMessage(0.0, 0.0))
                except (OSError, ProtocolError, RuntimeError):
                    pass

            try:
                client.close()
            except OSError:
                pass

            if (
                receiver is not None
                and receiver is not threading.current_thread()
            ):
                    receiver.join(timeout=2.0)

    def _send_loop(self) -> None:
        """Send the latest command at a fixed rate."""
        period = 1.0 / self._rate_hz
        next_send = time.monotonic()

        while not self._stop_event.is_set():
            with self._command_lock:
                command = self._command

            if not self._send(command):
                return

            next_send += period
            delay = next_send - time.monotonic()

            if delay > 0:
                self._stop_event.wait(delay)
            else:
                next_send = time.monotonic()

        self._send(DriveMessage(0.0, 0.0))

    def _send(self, message: DriveMessage) -> bool:
        """Send one command. Return False when the connection is unusable."""
        client = self._client

        if client is None or not client.connected:
            return False

        try:
            with self._send_lock:
                client.send(message)
        except (OSError, ProtocolError, RuntimeError) as exc:
            if not self._stop_event.is_set():
                self._record_error(exc)
            return False

        return True

    def _receive_loop(self) -> None:
        """Read incoming messages and update the vehicle state."""
        client = self._client

        if client is None:
            return

        while not self._stop_event.is_set():
            try:
                message = client.receive()
            except TimeoutError:
                continue
            except RuntimeError:
                return
            except (OSError, ProtocolError) as exc:
                if not self._stop_event.is_set():
                    self._record_error(exc)
                return

            payload = message.payload

            if isinstance(payload, TelemetryMessage):
                with self._state_lock:
                    self._telemetry = payload
            elif isinstance(payload, VideoMessage):
                _put_latest(self._video_queue, payload)
            elif isinstance(payload, StatusMessage):
                _put_latest(self._status_queue, payload)

    def _record_error(self, error: Exception) -> None:
        """Store an error and stop the background threads."""
        with self._state_lock:
            self._last_error = error

        self._stop_event.set()

    def __enter__(self) -> Self:
        """Connect, start the threads, and return the vehicle."""
        self.connect()

        try:
            self.start()
        except Exception:
            self.close()
            raise

        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc: BaseException | None,
        _traceback: TracebackType | None,
    ) -> None:
        """Close the vehicle."""
        self.close()
