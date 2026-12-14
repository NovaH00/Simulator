import threading
import time

from pynput import keyboard
from pynput.keyboard import Key, KeyCode

from controller.autonomy import Vehicle
from controller.video import VideoGrid

SPEED = 0.2
STEER_ANGLE = 20.0
LOOP_RATE_HZ = 20.0
TELEMETRY_PRINT_PERIOD = 1.0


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
    """Drive the vehicle with the keyboard and show the camera grid."""
    stop_event = threading.Event()
    pressed: set[str] = set()
    lock = threading.Lock()

    def on_press(key: KeyCode | Key) -> bool | None:
        name = _key_name(key)

        if name == "esc":
            stop_event.set()
            return False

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

    display = VideoGrid()
    last_telemetry_print = 0.0

    try:
        print("W/S or Up/Down: forward/reverse")
        print("A/D or Left/Right: steer")
        print("Space: stop")
        print("Esc: quit")

        next_tick = time.monotonic()

        while not stop_event.is_set():
            speed, angle = _drive_command(pressed, lock)

            try:
                vehicle.drive(speed, angle)
            except RuntimeError as exc:
                if not stop_event.is_set():
                    print(f"Drive stopped: {exc}")
                break

            video = vehicle.get_video()
            if video is not None:
                display.update(video)

                front = video.get_front()
                if front is not None:
                    f = front.to_numpy()
                    print(f.shape)

            display.show()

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

        display.close()
        vehicle.close()


if __name__ == "__main__":
    main()
