import unittest

import cv2
import numpy as np

from controller.network import (
    CameraID,
    FrameEncoding,
    VideoFrame,
    VideoMessage,
)
from controller.video import (
    CAMERA_ORDER,
    TILE_HEIGHT,
    TILE_WIDTH,
    VideoGrid,
    build_grid,
    decode_frame,
)


def _raw_frame(
    camera_id: CameraID,
    image: np.ndarray,
) -> VideoFrame:
    height, width = image.shape[:2]
    return VideoFrame(
        camera_id=camera_id,
        encoding=FrameEncoding.BGR8,
        width=width,
        height=height,
        frame_timestamp_us=0,
        frame=image.tobytes(),
    )


def _video_message(*frames: VideoFrame) -> VideoMessage:
    return VideoMessage(
        speed=0.0,
        angle=0.0,
        speed_valid=True,
        angle_valid=True,
        control_active=True,
        watchdog_active=False,
        frames=list(frames),
    )


class VideoTests(unittest.TestCase):
    def test_decode_raw_bgr8(self) -> None:
        image = np.zeros((2, 3, 3), dtype=np.uint8)
        image[0, 0] = (1, 2, 3)

        decoded = decode_frame(_raw_frame(CameraID.FRONT, image))

        self.assertIsNotNone(decoded)
        self.assertEqual(decoded.shape, (2, 3, 3))
        np.testing.assert_array_equal(decoded, image)

    def test_frame_to_numpy_raw_bgr8(self) -> None:
        image = np.zeros((2, 3, 3), dtype=np.uint8)
        image[1, 2] = (4, 5, 6)

        decoded = _raw_frame(CameraID.REAR, image).to_numpy()

        self.assertEqual(decoded.shape, (2, 3, 3))
        np.testing.assert_array_equal(decoded, image)

    def test_frame_to_numpy_rejects_wrong_raw_size(self) -> None:
        frame = VideoFrame(
            camera_id=CameraID.FRONT,
            encoding=FrameEncoding.BGR8,
            width=3,
            height=2,
            frame_timestamp_us=0,
            frame=b"\x00",
        )

        with self.assertRaises(ValueError):
            frame.to_numpy()

    def test_decode_jpeg(self) -> None:
        image = np.zeros((2, 3, 3), dtype=np.uint8)
        image[1, 2] = (10, 20, 30)
        ok, encoded = cv2.imencode(".jpg", image)
        self.assertTrue(ok)

        frame = VideoFrame(
            camera_id=CameraID.LEFT,
            encoding=FrameEncoding.JPEG,
            width=3,
            height=2,
            frame_timestamp_us=0,
            frame=encoded.tobytes(),
        )

        decoded = decode_frame(frame)

        self.assertIsNotNone(decoded)
        self.assertEqual(decoded.shape, (2, 3, 3))

    def test_decode_rejects_wrong_raw_size(self) -> None:
        frame = VideoFrame(
            camera_id=CameraID.FRONT,
            encoding=FrameEncoding.BGR8,
            width=3,
            height=2,
            frame_timestamp_us=0,
            frame=b"\x00",
        )

        self.assertIsNone(decode_frame(frame))

    def test_build_grid_shape(self) -> None:
        frames = {
            camera_id: np.zeros((240, 320, 3), dtype=np.uint8)
            for camera_id in CAMERA_ORDER
        }

        grid = build_grid(frames)

        self.assertEqual(grid.shape, (480, 640, 3))

    def test_build_grid_shows_waiting_tiles(self) -> None:
        frames = {
            CameraID.FRONT: np.zeros((240, 320, 3), dtype=np.uint8),
        }

        grid = build_grid(frames)

        self.assertEqual(grid.shape, (480, 640, 3))
        self.assertEqual(
            grid.shape,
            (TILE_HEIGHT * 2, TILE_WIDTH * 2, 3),
        )

    def test_update_keeps_last_frame_per_camera(self) -> None:
        grid = VideoGrid()
        front = np.full((240, 320, 3), 10, dtype=np.uint8)
        left = np.full((240, 320, 3), 20, dtype=np.uint8)

        grid.update(_video_message(_raw_frame(CameraID.FRONT, front)))
        grid.update(_video_message(_raw_frame(CameraID.LEFT, left)))

        frames = grid.snapshot()

        self.assertEqual(set(frames), {CameraID.FRONT, CameraID.LEFT})
        np.testing.assert_array_equal(frames[CameraID.FRONT], front)
        np.testing.assert_array_equal(frames[CameraID.LEFT], left)


if __name__ == "__main__":
    unittest.main()
