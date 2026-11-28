import unittest
from types import SimpleNamespace

import numpy as np

from ros_images import depth_to_meters, image_to_numpy, to_bgr


def image(array, encoding, step=None):
    array = np.ascontiguousarray(array)
    height, width = array.shape[:2]
    row = array.reshape(height, -1).view(np.uint8)
    if step and step > row.shape[1]:
        row = np.hstack([row, np.zeros((height, step - row.shape[1]), np.uint8)])
    return SimpleNamespace(height=height, width=width, encoding=encoding, is_bigendian=0,
                           step=row.shape[1], data=row.tobytes())


class ImageTest(unittest.TestCase):
    def test_bgr_roundtrip_with_row_padding(self):
        original = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
        np.testing.assert_array_equal(to_bgr(image(original, 'bgr8', step=12)), original)

    def test_rgb_is_flipped_to_bgr(self):
        rgb = np.zeros((1, 1, 3), np.uint8)
        rgb[0, 0] = (10, 20, 30)
        self.assertEqual(tuple(to_bgr(image(rgb, 'rgb8'))[0, 0]), (30, 20, 10))

    def test_depth_units(self):
        mm = np.array([[1000, 2500]], dtype=np.uint16)
        np.testing.assert_allclose(depth_to_meters(image(mm, '16UC1')), [[1.0, 2.5]])
        metres = np.array([[0.5, np.inf]], dtype=np.float32)
        self.assertEqual(depth_to_meters(image(metres, '32FC1')).shape, (1, 2))

    def test_rejects_unknown_encoding_and_short_data(self):
        with self.assertRaises(ValueError):
            image_to_numpy(SimpleNamespace(encoding='yuv422', is_bigendian=0, width=1, height=1, step=2, data=b'ab'))
        bad = image(np.zeros((2, 2, 3), np.uint8), 'bgr8')
        bad.data = bad.data[:-5]
        with self.assertRaises(ValueError):
            to_bgr(bad)


if __name__ == '__main__':
    unittest.main()
