"""Ray-cast lane-line steering estimation.

Implements the technique described in ``controller/RAYCAST.md`` as two
steps: ``cast_rays`` fans N rays from a starting point and returns
where each ray ends, then ``line_angle`` normalizes the ray lengths
and steers toward the weighted-average ray direction (the open,
longer rays dominate).
"""

import math

import cv2
import numpy as np

from controller.utils.image import NumpyImage
from controller.utils.types import Point

# 37 rays => a 5 degree fan step with one ray pointing straight ahead.
NUM_RAYS = 37

# Grayscale value (0-255) above which a pixel counts as a white line.
WHITE_THRESHOLD = 200

def _to_grayscale(frame: NumpyImage) -> np.ndarray:
    """Return ``frame`` as a single-channel grayscale image."""
    if frame.ndim == 2:
        gray = frame
    elif frame.ndim == 3:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    else:
        raise ValueError(
            "frame must be a 2D grayscale or 3D BGR image, "
            f"got ndim={frame.ndim}"
        )

    # Float images in [0, 1] use the same threshold scale as uint8.
    if (
        np.issubdtype(gray.dtype, np.floating)
        and gray.size
        and not float(gray.max()) > 1.0
    ):
        gray = gray * 255.0

    return gray


def _cast_ray_endpoint(
    gray: np.ndarray,
    origin_x: int,
    origin_y: int,
    angle: float,
    max_distance: float,
    white_threshold: float,
) -> Point:
    """Return the end point of one ray cast at ``angle``.

    Image coordinates: ``angle`` 0 points right (+x), pi/2 points up
    (-y, straight ahead), pi points left (-x). The end point is the
    first white pixel hit. Any longer length is clamped to
    ``max_distance``: whether the white pixel lies beyond it or the
    ray leaves the frame first, the end point is the point at
    exactly ``max_distance`` along the same angle (possibly outside
    the frame), so its distance from the origin is the ray length.
    """
    height, width = gray.shape
    dx = math.cos(angle)
    dy = -math.sin(angle)

    hit_step: int | None = None
    steps = int(max_distance)
    for step in range(1, steps + 1):
        x = round(origin_x + dx * step)
        y = round(origin_y + dy * step)
        if x not in range(width) or y not in range(height):
            break
        if gray[y, x] > white_threshold:
            hit_step = step
            break

    length = max_distance
    if hit_step is not None:
        length = min(float(hit_step), max_distance)

    return (
        round(origin_x + dx * length),
        round(origin_y + dy * length),
    )


def cast_rays(
    frame: NumpyImage,
    starting_point: Point | None = None,
    *,
    num_rays: int = NUM_RAYS,
    max_distance: float | None = None,
    white_threshold: float = WHITE_THRESHOLD,
) -> list[Point]:
    """Cast a fan of rays over ``frame`` and return their end points.

    Rays are cast in order at angles spanning 0 (right) through pi/2
    (straight ahead) to pi (left), each stopping at the first white
    pixel or at ``max_distance``. End points are absolute image
    coordinates ``(x, y)``; a ray that hits nothing, hits beyond
    ``max_distance``, or leaves the frame first ends clamped at
    exactly ``max_distance`` from the starting point, possibly
    outside the frame.

    Args:
        frame: BGR or grayscale image.
        starting_point: Integer ``(x, y)`` pixel coordinates the rays
            fan out from. Defaults to the bottom-center of the frame.
            Round fractional points yourself before passing them in.
        num_rays: Number of rays in the fan. Must be at least 2.
        max_distance: Maximum ray length in pixels. Defaults to the
            smaller frame dimension.
        white_threshold: Grayscale value above which a pixel is white.

    Returns:
        One end point per ray, in angle order. Empty for an empty frame.
    """
    if 2 > num_rays:
        raise ValueError(f"num_rays must be at least 2, got {num_rays}")

    if frame is None or frame.size == 0:
        return []

    gray = _to_grayscale(frame)
    height, width = gray.shape

    if starting_point is None:
        starting_point = (width // 2, height - 1)

    if max_distance is None:
        max_distance = float(min(height, width))

    if not max_distance > 0.0:
        raise ValueError(
            f"max_distance must be positive, got {max_distance}"
        )

    origin_x, origin_y = starting_point
    angles = np.linspace(0.0, math.pi, num_rays)

    return [
        _cast_ray_endpoint(
            gray,
            origin_x,
            origin_y,
            float(angle),
            float(max_distance),
            white_threshold,
        )
        for angle in angles
    ]


def _infer_starting_point(end_points: list[Point]) -> Point | None:
    """Recover the shared ray origin from fan ``end_points``.

    The first ray points right (angle 0), so its end point lies on the
    horizontal line through the origin. Back-extrapolating the middle
    ray (the one closest to straight up) to that line gives the
    origin x coordinate. Returns None when the fan is too narrow to
    determine an origin (fewer than 3 rays).
    """
    count = len(end_points)

    if 3 > count:
        return None

    origin_y = end_points[0][1]
    middle = count // 2
    angle = math.pi * middle / (count - 1)
    sin = math.sin(angle)

    if 0.5 > sin:
        return None

    middle_x, middle_y = end_points[middle]
    distance = (origin_y - middle_y) / sin
    origin_x = middle_x - distance * math.cos(angle)

    return (round(origin_x), origin_y)


def line_angle(
    end_points: list[Point],
    starting_point: Point | None = None,
) -> float:
    """Compute the weighted steering angle from ray ``end_points``.

    End points are taken to be in the order produced by
    ``cast_rays``: angles spanning 0 (right) through pi/2 (straight
    ahead) to pi (left). Each end point's distance from the starting
    point is normalized by the min/max spread of all distances, and
    the ray angles are averaged with those normalized lengths as
    weights, so directions with more open road dominate.

    Args:
        end_points: One ``(x, y)`` end point per ray.
        starting_point: The point the rays were cast from. When None,
            it is recovered from the end points themselves (see
            ``_infer_starting_point``); pass it explicitly for end
            points not produced by ``cast_rays``.

    Returns:
        Steering angle in degrees, positive to the right and negative
        to the left, matching ``Vehicle.drive``. Returns 0.0 when
        there are fewer than 2 end points or every ray travelled the
        same distance (no directional information, e.g. no line or an
        all-white frame).
    """
    if 2 > len(end_points):
        return 0.0

    origin = starting_point
    if origin is None:
        origin = _infer_starting_point(end_points)

    if origin is None:
        return 0.0

    origin_x, origin_y = origin
    angles = np.linspace(0.0, math.pi, len(end_points))
    distances = np.array(
        [
            math.hypot(x - origin_x, y - origin_y)
            for x, y in end_points
        ],
        dtype=float,
    )

    d_min = float(distances.min())
    d_max = float(distances.max())

    # End points are integer pixels, so distances carry roughly a
    # pixel of rounding noise. A spread below that carries no
    # directional information (no line, or every ray stopped at once).
    if not d_max - d_min > 2.0:
        return 0.0

    weights = (distances - d_min) / (d_max - d_min)
    total = float(weights.sum())

    if total == 0.0:
        return 0.0

    weighted_angle = float(np.dot(angles, weights) / total)

    # Ray angles grow counter-clockwise from the rightward axis, so
    # the offset from straight-ahead (pi/2) flips sign to make
    # positive mean right, as Vehicle.drive expects.
    return math.degrees(math.pi / 2.0 - weighted_angle)
