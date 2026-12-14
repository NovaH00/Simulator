"""OpenCV display for VIDEO messages."""

import threading

import cv2
import numpy as np

from controller.network import (
    CameraID,
    VideoFrame,
    VideoMessage,
)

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
