import math
import unittest

import numpy as np

from controller.autonomy.perception import NUM_RAYS, cast_rays, line_angle

SIZE = 101
CENTER = 50
BOTTOM = SIZE - 1


def _frame_with_vertical_line(
    first_column: int,
    last_column: int,
    *,
    grayscale: bool = False,
) -> np.ndarray:
    if grayscale:
        image = np.zeros((SIZE, SIZE), dtype=np.uint8)
        image[:, first_column : last_column + 1] = 255
        return image

    image = np.zeros((SIZE, SIZE, 3), dtype=np.uint8)
    image[:, first_column : last_column + 1] = 255
    return image


def _angle(image: np.ndarray) -> float:
    return line_angle(cast_rays(image))


class CastRaysTests(unittest.TestCase):
    def test_default_start_is_bottom_center(self) -> None:
        image = np.zeros((SIZE, SIZE, 3), dtype=np.uint8)

        end_points = cast_rays(image)

        self.assertEqual(len(end_points), NUM_RAYS)
        # Right ray: 101 px (the default max distance) from (50, 100).
        self.assertEqual(end_points[0], (CENTER + SIZE, BOTTOM))
        # Middle ray points straight up.
        self.assertEqual(
            end_points[NUM_RAYS // 2],
            (CENTER, BOTTOM - SIZE),
        )
        # Left ray.
        self.assertEqual(end_points[-1], (CENTER - SIZE, BOTTOM))

    def test_default_start_matches_explicit_bottom_center(self) -> None:
        image = _frame_with_vertical_line(CENTER - 1, CENTER + 1)

        self.assertEqual(
            cast_rays(image),
            cast_rays(
                image,
                starting_point=(CENTER, BOTTOM),
            ),
        )

    def test_custom_starting_point(self) -> None:
        image = np.zeros((SIZE, SIZE, 3), dtype=np.uint8)

        end_points = cast_rays(image, starting_point=(10, BOTTOM))

        self.assertEqual(end_points[0], (10 + SIZE, BOTTOM))
        self.assertEqual(
            end_points[NUM_RAYS // 2],
            (10, BOTTOM - SIZE),
        )

    def test_max_distance_clamps_rays(self) -> None:
        image = np.zeros((SIZE, SIZE, 3), dtype=np.uint8)

        end_points = cast_rays(
            image,
            starting_point=(CENTER, BOTTOM),
            max_distance=10.0,
        )

        self.assertEqual(end_points[0], (CENTER + 10, BOTTOM))
        self.assertEqual(
            end_points[NUM_RAYS // 2],
            (CENTER, BOTTOM - 10),
        )
        for x, y in end_points:
            distance = math.hypot(x - CENTER, y - BOTTOM)
            self.assertTrue(11.0 > distance)

    def test_hit_beyond_max_distance_is_clamped_to_it(self) -> None:
        # The line is 19 px to the right, beyond the 10 px maximum:
        # the right ray ends at the max-length point on the same
        # angle (10 px right), not at the line.
        image = _frame_with_vertical_line(CENTER + 19, CENTER + 23)

        end_points = cast_rays(
            image,
            starting_point=(CENTER, BOTTOM),
            max_distance=10.0,
        )

        self.assertEqual(end_points[0], (CENTER + 10, BOTTOM))
        self.assertEqual(
            end_points[NUM_RAYS // 2],
            (CENTER, BOTTOM - 10),
        )

    def test_ray_exiting_frame_ends_at_max_distance(self) -> None:
        image = np.zeros((SIZE, SIZE, 3), dtype=np.uint8)

        end_points = cast_rays(
            image,
            starting_point=(95, BOTTOM),
            max_distance=50.0,
        )

        # Exits the frame at x=100, still ends 50 px along the angle.
        self.assertEqual(end_points[0], (95 + 50, BOTTOM))

    def test_ray_stops_at_white_pixel(self) -> None:
        image = _frame_with_vertical_line(CENTER - 1, CENTER + 1)

        end_points = cast_rays(image)

        # The middle ray starts on the line and stops 1 px ahead.
        self.assertEqual(
            end_points[NUM_RAYS // 2],
            (CENTER, BOTTOM - 1),
        )

    def test_empty_frame_returns_empty_list(self) -> None:
        image = np.zeros((0, 0, 3), dtype=np.uint8)

        self.assertEqual(cast_rays(image), [])

    def test_invalid_num_rays_raises(self) -> None:
        image = np.zeros((SIZE, SIZE, 3), dtype=np.uint8)

        with self.assertRaises(ValueError):
            cast_rays(image, num_rays=1)


class LineAngleTests(unittest.TestCase):
    def test_no_line_returns_zero(self) -> None:
        image = np.zeros((SIZE, SIZE, 3), dtype=np.uint8)

        self.assertEqual(_angle(image), 0.0)

    def test_all_white_returns_zero(self) -> None:
        image = np.full((SIZE, SIZE, 3), 255, dtype=np.uint8)

        self.assertEqual(_angle(image), 0.0)

    def test_empty_frame_returns_zero(self) -> None:
        image = np.zeros((0, 0, 3), dtype=np.uint8)

        self.assertEqual(_angle(image), 0.0)

    def test_too_few_end_points_returns_zero(self) -> None:
        self.assertEqual(line_angle([]), 0.0)
        self.assertEqual(line_angle([(CENTER + SIZE, BOTTOM)]), 0.0)

    def test_centered_line_returns_zero(self) -> None:
        image = _frame_with_vertical_line(CENTER - 1, CENTER + 1)

        self.assertAlmostEqual(_angle(image), 0.0, places=4)

    def test_line_on_right_steers_left(self) -> None:
        # Rays toward the right hit the line early, so the longer
        # (heavier) rays point left and the steering angle is negative.
        image = _frame_with_vertical_line(CENTER + 19, CENTER + 23)

        self.assertTrue(0.0 > _angle(image))

    def test_line_on_left_steers_right(self) -> None:
        image = _frame_with_vertical_line(CENTER - 23, CENTER - 19)

        self.assertTrue(_angle(image) > 0.0)

    def test_grayscale_frame(self) -> None:
        image = _frame_with_vertical_line(
            CENTER - 23,
            CENTER - 19,
            grayscale=True,
        )

        self.assertTrue(_angle(image) > 0.0)

    def test_explicit_starting_point_matches_inferred(self) -> None:
        image = _frame_with_vertical_line(CENTER - 23, CENTER - 19)
        end_points = cast_rays(image)

        self.assertAlmostEqual(
            line_angle(
                end_points,
                starting_point=(CENTER, BOTTOM),
            ),
            line_angle(end_points),
            places=4,
        )


if __name__ == "__main__":
    unittest.main()
