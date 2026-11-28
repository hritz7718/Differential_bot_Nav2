import math
import unittest

import numpy as np

from world_model import ObjectMemory, format_summary, summarize, survey_viewpoints


class MemoryTest(unittest.TestCase):
    def test_object_needs_repeated_sightings(self):
        memory = ObjectMemory(min_sightings=2)
        memory.update('cup', 1.0, 1.0, 0.9, 0.0)
        self.assertEqual(memory.known('cup'), [])
        memory.update('cup', 1.1, 1.0, 0.8, 0.3)
        self.assertEqual(len(memory.known('cup')), 1)

    def test_nearby_same_label_merges_and_far_one_is_separate(self):
        memory = ObjectMemory(merge_radius_m=0.6, min_sightings=1)
        memory.update('chair', 0.0, 0.0, 0.9, 0.0)
        memory.update('chair', 0.3, 0.0, 0.9, 0.1)
        memory.update('chair', 3.0, 0.0, 0.9, 0.2)
        memory.update('table', 0.0, 0.0, 0.9, 0.2)
        self.assertEqual(len(memory.known('chair')), 2)
        self.assertEqual(len(memory.known('table')), 1)

    def test_nearest_and_expiry(self):
        memory = ObjectMemory(ttl_s=10.0, min_sightings=1)
        memory.update('cup', 5.0, 0.0, 0.9, 0.0)
        memory.update('cup', 1.0, 0.0, 0.9, 0.0)
        near = memory.nearest('cup', (0.0, 0.0))
        self.assertAlmostEqual(near['x'], 1.0)
        memory.prune(100.0)
        self.assertEqual(memory.known(), [])

    def test_summary_text(self):
        memory = ObjectMemory(min_sightings=1)
        memory.update('chair', 2.0, 0.0, 0.9, 10.0)
        memory.update('chair', 6.0, 0.0, 0.9, 10.0)
        text = format_summary(summarize(memory.known(), (0.0, 0.0), 10.5))
        self.assertIn('chair x2', text)
        self.assertIn('2.0 m away', text)
        self.assertIn('in view now', text)


class SurveyTest(unittest.TestCase):
    def room(self):
        grid = np.full((100, 200), 100, dtype=np.int16)  # 10 m x 5 m at 0.05 m, walls all round
        grid[2:-2, 2:-2] = 0
        return grid

    def test_viewpoints_are_free_spread_out_and_bounded(self):
        points = survey_viewpoints(self.room(), 0.05, (0.0, 0.0), (1.0, 1.0), spacing_m=3.0, max_points=4)
        self.assertTrue(1 <= len(points) <= 4)
        for x, y in points:
            self.assertTrue(0.3 < x < 9.7 and 0.3 < y < 4.7)
        for i, a in enumerate(points):
            for b in points[i + 1:]:
                self.assertGreater(math.hypot(a[0] - b[0], a[1] - b[1]), 2.0)

    def test_unknown_space_is_never_chosen(self):
        grid = np.full((100, 200), -1, dtype=np.int16)
        self.assertEqual(survey_viewpoints(grid, 0.05, (0.0, 0.0), (0.0, 0.0)), [])

    def test_small_room_needs_no_survey(self):
        grid = np.full((40, 40), 100, dtype=np.int16)
        grid[2:-2, 2:-2] = 0
        self.assertEqual(survey_viewpoints(grid, 0.05, (0.0, 0.0), (1.0, 1.0), spacing_m=3.0), [])


if __name__ == '__main__':
    unittest.main()
