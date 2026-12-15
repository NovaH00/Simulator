import threading
import time

import cv2
import numpy as np
from pynput import keyboard
from pynput.keyboard import Key, KeyCode

from controller.autonomy import Vehicle
from controller.autonomy.perception import cast_rays, line_angle
from controller.network import CameraID, VideoFrame, VideoMessage
from controller.utils.visualization.ray_casting import show_rays

SPEED = 0.2
STEER_ANGLE = 20.0
MAX_LANE_STEER_ANGLE = 30.0
LOOP_RATE_HZ = 20.0
TELEMETRY_PRINT_PERIOD = 1.0
FRONT_CAMERA_WINDOW = "front camera"

# Camera grid display (moved from the former controller.video module).
TILE_WIDTH = 320
TILE_HEIGHT = 240
WINDOW_NAME = "BFMC cameras"
CAMERA_ORDER = (
    CameraID.FRONT,
    CameraID.LEFT,
    CameraID.REAR,
    CameraID.RIGHT,
)
LABELS = {
    CameraID.FRONT: "FRONT",
    CameraID.LEFT: "LEFT",
    CameraID.REAR: "REAR",
    CameraID.RIGHT: "RIGHT",
}


def decode_frame(frame: VideoFrame) -> np.ndarray | None:
    """Decode one protocol frame into a BGR image."""
    try:
        return frame.to_numpy()
    except ValueError:
        return None


def _waiting_tile(label: str) -> np.ndarray:
    tile = np.zeros((TILE_HEIGHT, TILE_WIDTH, 3), dtype=np.uint8)
    text = f"{label}: waiting"
    cv2.putText(
        tile,
        text,
        (10, TILE_HEIGHT // 2),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 0),
        1,
        cv2.LINE_AA,
    )
    return tile


def _label_tile(tile: np.ndarray, label: str) -> np.ndarray:
    cv2.rectangle(
        tile,
        (0, 0),
        (TILE_WIDTH - 1, 22),
        (0, 0, 0),
        -1,
    )
    cv2.putText(
        tile,
        label,
        (8, 16),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (0, 255, 0),
        1,
        cv2.LINE_AA,
    )
    return tile


def _make_tile(label: str, frame: np.ndarray | None) -> np.ndarray:
    if frame is None:
        return _label_tile(_waiting_tile(label), label)

    tile = cv2.resize(
        frame,
        (TILE_WIDTH, TILE_HEIGHT),
        interpolation=cv2.INTER_AREA,
    )
    return _label_tile(tile, label)


def build_grid(frames: dict[CameraID, np.ndarray]) -> np.ndarray:
    """Build a 2x2 grid from the latest camera frames."""
    tiles = [
        _make_tile(LABELS[camera_id], frames.get(camera_id))
        for camera_id in CAMERA_ORDER
    ]
    top = np.hstack((tiles[0], tiles[1]))
    bottom = np.hstack((tiles[2], tiles[3]))
    return np.vstack((top, bottom))


class VideoGrid:
    """Keep the latest camera frames and show them in a 2x2 window."""

    def __init__(self, window_name: str = WINDOW_NAME) -> None:
        self.window_name = window_name
        self._frames: dict[CameraID, np.ndarray] = {}
        self._lock = threading.Lock()
        self._available = True

    def update(self, message: VideoMessage) -> None:
        """Decode frames from one VIDEO message and keep the latest images."""
        decoded: dict[CameraID, np.ndarray] = {}

        for frame in message.frames:
            image = decode_frame(frame)
            if image is not None:
                decoded[frame.camera_id] = image

        if not decoded:
            return

        with self._lock:
            self._frames.update(decoded)

    def snapshot(self) -> dict[CameraID, np.ndarray]:
        """Return a copy of the latest frames."""
        with self._lock:
            return dict(self._frames)

    def show(self) -> bool:
        """Draw the grid. Return False after a display error."""
        if not self._available:
            return False

        try:
            grid = build_grid(self.snapshot())
            cv2.imshow(self.window_name, grid)
            cv2.waitKey(1)
        except cv2.error as exc:
            print(f"Video display disabled: {exc}")
            self._available = False
            self.close()
            return False

        return True

    def close(self) -> None:
        """Close the OpenCV window."""
        self._available = False

        try:
            cv2.destroyWindow(self.window_name)
        except cv2.error:
            pass


def _key_name(key: KeyCode | Key) -> str | None:
    """Return a normalized key name for driving."""
    if key == Key.esc:
        return "esc"
    if key == Key.space:
        return "space"
    if key == Key.up:
        return "w"
    if key == Key.down:
        return "s"
    if key == Key.left:
        return "a"
    if key == Key.right:
        return "d"

    char = getattr(key, "char", None)
    if char is None:
        return None

    return char.lower()


def _drive_command(
    pressed: set[str],
    lock: threading.Lock,
) -> tuple[float, float]:
    """Return the current speed and steering angle."""
    with lock:
        forward = "w" in pressed
        backward = "s" in pressed
        left = "a" in pressed
        right = "d" in pressed
        stop = "space" in pressed

    if stop:
        return 0.0, 0.0

    if forward and not backward:
        speed = SPEED
    elif backward and not forward:
        speed = -SPEED
    else:
        speed = 0.0

    if left and not right:
        angle = -STEER_ANGLE
    elif right and not left:
        angle = STEER_ANGLE
    else:
        angle = 0.0

    return speed, angle


def main() -> None:
    """Drive the vehicle with the keyboard and show the front camera."""
    stop_event = threading.Event()
    lane_mode_event = threading.Event()
    pressed: set[str] = set()
    lock = threading.Lock()

    def on_press(key: KeyCode | Key) -> bool | None:
        name = _key_name(key)

        if name == "esc":
            stop_event.set()
            return False

        if name == "t":
            with lock:
                was_pressed = "t" in pressed

            if not was_pressed:
                if lane_mode_event.is_set():
                    lane_mode_event.clear()
                else:
                    lane_mode_event.set()

        if name is not None:
            with lock:
                pressed.add(name)

        return None

    def on_release(key: KeyCode | Key) -> None:
        name = _key_name(key)

        if name is not None:
            with lock:
                pressed.discard(name)

    vehicle = Vehicle()

    try:
        vehicle.connect()
    except OSError as exc:
        print(f"Could not connect to the bridge: {exc}")
        return

    listener = keyboard.Listener(
        on_press=on_press,
        on_release=on_release,
    )

    try:
        listener.start()
        listener.wait()
    except Exception as exc:
        print(f"Could not start the keyboard listener: {exc}")

        try:
            listener.stop()
        except Exception:
            pass

        vehicle.close()
        return

    try:
        vehicle.start()
    except RuntimeError as exc:
        print(f"Could not start the vehicle: {exc}")

        try:
            listener.stop()
        except Exception:
            pass

        vehicle.close()
        return

    last_telemetry_print = 0.0
    last_ray_angle: float | None = None
    last_lane_following = False

    try:
        print("W/S or Up/Down: forward/reverse")
        print("A/D or Left/Right: steer")
        print("Space: stop")
        print("T: toggle lane following")
        print("Esc: quit")

        next_tick = time.monotonic()

        while not stop_event.is_set():
            speed, angle = _drive_command(pressed, lock)

            video = vehicle.get_video()
            if video is not None:
                front = video.get_front()
                image = (
                    decode_frame(front) if front is not None else None
                )

                if image is not None:
                    height, width = image.shape[:2]
                    starting_point = (width // 2, height - 1)
                    end_points = cast_rays(
                        image, starting_point, num_rays=201
                    )
                    ray_angle = line_angle(
                        end_points,
                        starting_point,
                    )
                    last_ray_angle = ray_angle
                    overlay = show_rays(
                        image,
                        starting_point,
                        end_points,
                        ray_angle,
                    )
                    cv2.imshow(FRONT_CAMERA_WINDOW, overlay)

            cv2.waitKey(1)

            lane_following = lane_mode_event.is_set()
            if lane_following != last_lane_following:
                last_lane_following = lane_following
                state = "on" if lane_following else "off"
                print(f"Lane following {state}")

            if lane_following:
                with lock:
                    stop_requested = "space" in pressed

                if stop_requested or last_ray_angle is None:
                    speed, angle = 0.0, 0.0
                else:
                    speed = SPEED
                    angle = max(
                        -MAX_LANE_STEER_ANGLE,
                        min(MAX_LANE_STEER_ANGLE, last_ray_angle),
                    )

            try:
                vehicle.drive(speed, angle)
            except RuntimeError as exc:
                if not stop_event.is_set():
                    print(f"Drive stopped: {exc}")
                break

            while True:
                status = vehicle.get_status()
                if status is None:
                    break
                print(f"STATUS {status.level.name}: {status.text}")

            now = time.monotonic()
            if now - last_telemetry_print >= TELEMETRY_PRINT_PERIOD:
                telemetry = vehicle.telemetry
                if telemetry is not None:
                    print(
                        f"TELEMETRY speed={telemetry.speed:.3f} "
                        f"angle={telemetry.angle:.2f}"
                    )
                last_telemetry_print = now

            error = vehicle.last_error
            if error is not None:
                print(f"Connection closed: {error}")
                break

            next_tick += 1.0 / LOOP_RATE_HZ
            delay = next_tick - time.monotonic()

            if delay > 0:
                stop_event.wait(delay)
            else:
                next_tick = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()

        try:
            listener.stop()
            listener.join(timeout=1.0)
        except Exception as exc:
            print(f"Keyboard listener shutdown failed: {exc}")

        try:
            cv2.destroyWindow(FRONT_CAMERA_WINDOW)
        except cv2.error:
            pass

        vehicle.close()


if __name__ == "__main__":
    main()
