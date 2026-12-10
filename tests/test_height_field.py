"""Checks for the height-field helpers' conventions."""

import unittest

import numpy as np

from shoulder_rest.parts.rest.height_field import HeightField, outline_distance, round_outline


class HeightFieldTests(unittest.TestCase):
    def test_outline_distance_is_positive_inside_either_winding(self) -> None:
        field = HeightField.grid((-10, -10, 10, 10), 1)
        square = [(-5 + t, -5) for t in range(10)] + [(5, -5 + t) for t in range(10)]
        square += [(5 - t, 5) for t in range(10)] + [(-5, 5 - t) for t in range(10)]
        x, y = field.points()
        expected = 5 - np.maximum(np.abs(x), np.abs(y))
        inside = expected >= 0
        for outline in (square, square[::-1]):
            distance = outline_distance(field, outline)
            np.testing.assert_allclose(distance[inside], expected[inside], atol=1e-9)
            self.assertTrue((distance[~inside] < 0).all())

    def test_round_outline_raises_only_near_the_outline(self) -> None:
        field = HeightField.grid((-10, -10, 10, 10), 0.5)
        x, y = field.points()
        distance = 5 - np.maximum(np.abs(x), np.abs(y))
        rounded = round_outline(field.with_z(np.full(x.shape, -10.0)), distance, 2)
        self.assertTrue((rounded.z[distance >= 2] == -10).all())
        edge = rounded.z[(np.abs(distance) < 1e-9) & (np.abs(y) < 3)]
        self.assertTrue((edge > -9).all() and (edge < -8).all())


if __name__ == "__main__":
    unittest.main()
