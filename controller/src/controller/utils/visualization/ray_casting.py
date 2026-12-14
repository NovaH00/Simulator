"""OpenCV overlay for ray-cast results."""

import math

import cv2
import numpy as np

from controller.utils.image import NumpyImage
from controller.utils.types import Point

_HIT_COLOR = (0, 0, 255)
_OPEN_COLOR = (0, 255, 0)
_MAIN_RAY_COLOR = (0, 255, 255)
_ORIGIN_COLOR = (255, 0, 0)
_LABEL_TEXT_COLOR = (255, 255, 255)
_LABEL_BACKGROUND_COLOR = (0, 0, 0)

# Endpoints are integer pixels, so clamped rays can land a couple of
# pixels short of the longest endpoint. Within this tolerance a ray
# counts as having reached the maximum length.
_ROUNDING_TOLERANCE_PX = 2.0


def _overlay(frame: NumpyImage) -> np.ndarray:
    """Return a writable 3-channel copy of ``frame`` to draw on."""
    if frame.ndim == 2:
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

    if frame.ndim == 3:
        return frame.copy()

    raise ValueError(
        "frame must be a 2D grayscale or 3D BGR image, "
        f"got ndim={frame.ndim}"
    )


def show_rays(
    frame: NumpyImage,
    starting_point: Point,
    casted_ray_end_points: list[Point],
    main_ray_angle: float,
) -> np.ndarray:
    """Return ``frame`` with cast rays and the main ray overlaid.

    The caller is responsible for showing the returned frame.

    Every ray is drawn from ``starting_point`` to its end point:
    red when it stopped short of the longest end point (it hit
    something), green when it reached the maximum length, with a
    matching dot at each in-frame end point. The main ray is the
    yellow arrow in the weighted-average direction,
    ``max_length`` long, where ``max_length`` is the distance of the
    farthest end point. A label shows ``main_ray_angle``.

    Args:
        frame: BGR or grayscale image. Not modified.
        starting_point: Point the rays were cast from.
        casted_ray_end_points: End points, as returned by
            ``controller.autonomy.perception.cast_rays``.
        main_ray_angle: Steering angle in degrees, positive to the
            right, as returned by ``line_angle``.

    Returns:
        A new BGR frame with the rays, main ray, and angle label
        drawn on it. ``frame`` itself is not modified.
    """
    overlay = _overlay(frame)
    height, width = overlay.shape[:2]

    distances = [
        math.hypot(
            end_point[0] - starting_point[0],
            end_point[1] - starting_point[1],
        )
        for end_point in casted_ray_end_points
    ]
    max_distance = max(distances) if distances else 0.0

    for end_point, distance in zip(
        casted_ray_end_points,
        distances,
        strict=True,
    ):
        color = (
            _HIT_COLOR
            if max_distance - _ROUNDING_TOLERANCE_PX > distance
            else _OPEN_COLOR
        )
        cv2.line(overlay, starting_point, end_point, color, 1, cv2.LINE_AA)
        if end_point[0] in range(width) and end_point[1] in range(height):
            cv2.circle(overlay, end_point, 3, color, -1, cv2.LINE_AA)

    cv2.circle(
        overlay,
        starting_point,
        5,
        _ORIGIN_COLOR,
        -1,
        cv2.LINE_AA,
    )

    if max_distance > 0.0:
        weighted_angle = math.pi / 2.0 - math.radians(main_ray_angle)
        arrow_end = (
            round(
                starting_point[0]
                + max_distance * math.cos(weighted_angle)
            ),
            round(
                starting_point[1]
                - max_distance * math.sin(weighted_angle)
            ),
        )
        cv2.arrowedLine(
            overlay,
            starting_point,
            arrow_end,
            _MAIN_RAY_COLOR,
            2,
            cv2.LINE_AA,
        )

    label = f"angle: {main_ray_angle:.2f} deg"
    (text_width, text_height), baseline = cv2.getTextSize(
        label,
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        2,
    )
    cv2.rectangle(
        overlay,
        (8, 8),
        (18 + text_width, 18 + text_height + baseline),
        _LABEL_BACKGROUND_COLOR,
        -1,
    )
    cv2.putText(
        overlay,
        label,
        (13, 13 + text_height),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        _LABEL_TEXT_COLOR,
        2,
        cv2.LINE_AA,
    )

    return overlay
